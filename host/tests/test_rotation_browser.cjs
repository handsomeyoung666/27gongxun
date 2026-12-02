/* Browser -> real firmware parser/diagnostics/BSP -> fake UART5 motor. */
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const {spawn} = require("node:child_process");
const {createServer} = require("node:http");
const {chromium} = require(process.env.NAV_PLAYWRIGHT || "playwright");

const root = path.resolve(__dirname, "..");
const native = spawn(process.env.NAV_TEST_RUNNER || path.join(__dirname, "native-build/protocol_runner.exe"),
  [], {windowsHide: true, stdio: ["pipe", "pipe", "inherit"]});
let pending, tail = Promise.resolve();
native.stdout.setEncoding("utf8");
native.stdout.on("data", chunk => {
  if (!pending) return;
  const request = pending;
  request.text += chunk;
  clearTimeout(request.idle);
  request.idle = setTimeout(() => {
    clearTimeout(request.timeout);
    pending = null;
    request.resolve(request.text);
  }, 5);
});
function rpc(text) {
  const request = tail.then(() => new Promise((resolve, reject) => {
    const timeout = setTimeout(() => {
      clearTimeout(pending?.idle);
      pending = null;
      reject(new Error("firmware harness timeout"));
    }, 2000);
    pending = {resolve, timeout, text: ""};
    native.stdin.write(text);
  }));
  tail = request.catch(() => {});
  return request;
}

function rotationSerialRecords(text) {
  return text.split("\n").filter(line => line.startsWith('{"type":"m8010"')).map(line => JSON.parse(line));
}

const server = createServer(async (req, res) => {
  try {
    const name = req.url === "/" ? "index.html" : req.url.slice(1);
    if (name === "serial" && req.method === "POST") {
      let frame = "";
      for await (const chunk of req) frame += chunk;
      res.end(await rpc(frame));
      return;
    }
    if (!/^[a-z_]+\.(html|js|css)$/.test(name)) return res.writeHead(404).end();
    const types = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css"};
    res.setHeader("Content-Type", types[path.extname(name)]);
    res.end(fs.readFileSync(path.join(root, name)));
  } catch (error) {
    res.writeHead(500).end(error.message);
  }
});

function fakeWebSerial() {
  window.sent = [];
  let receiver, cancelled;
  window.receiveSerial = (...chunks) => {
    for (const chunk of chunks) receiver.enqueue(new TextEncoder().encode(chunk));
  };
  const port = {
    async open() {
      cancelled = false;
      this.readable = new ReadableStream({
        start(controller) { receiver = controller; },
        cancel() { cancelled = true; }
      });
      this.writable = new WritableStream({
        async write(bytes) {
          const frame = new TextDecoder().decode(bytes);
          const [id, command, ...args] = frame.slice(1).split("*")[0].split(" ");
          window.sent.push([command, ...args].join(" "));
          if (window.pauseHeartbeat && command === "PING") return;
          if (window.oldRotation && command === "RINFO") {
            receiver.enqueue(encodeFrame(Number(id), "ERR 6"));
            return;
          }
          const response = await fetch("/serial", {method: "POST", body: frame});
          const reply = await response.text();
          if (!cancelled && response.ok && reply) receiver.enqueue(new TextEncoder().encode(reply));
        }
      });
    },
    async close() {}
  };
  Object.defineProperty(navigator, "serial", {value: {requestPort: async () => port}});
}

(async () => {
  await new Promise(resolve => server.listen(0, "127.0.0.1", resolve));
  const browser = await chromium.launch({headless: true,
    executablePath: process.env.NAV_BROWSER || "C:/Program Files/Google/Chrome/Application/chrome.exe"});
  let clock;
  try {
    const page = await browser.newPage({viewport: {width: 1280, height: 760}});
    const errors = [];
    page.on("pageerror", error => errors.push(error.message));
    const rotationLogs = [];
    page.on("console", entry => {
      if (entry.text().startsWith("[M8010 R轴]")) rotationLogs.push({type: entry.type(), text: entry.text()});
    });
    await page.addInitScript(fakeWebSerial);
    await page.goto("http://127.0.0.1:" + server.address().port);
    await page.click("#tab-motors");
    assert.equal(await page.locator("#rotation-min, #rotation-max").count(), 0);
    assert(await page.locator("#rotation-go").isDisabled());
    await page.click("#connect");
    await page.waitForFunction(() => !document.getElementById("rotation-open").disabled);
    assert.equal(await page.evaluate(() => sent.some(s => /^(RINIT|RMOVE) /.test(s))), false);
    assert.deepEqual(await page.evaluate(() => ["kp", "kd", "rate"].map(name => {
      const input = document.getElementById("rotation-" + name);
      return [input.valueAsNumber, input.readOnly];
    })), [[1, true], [0.15, true], [360, true]]);
    assert(await page.locator("#rotation-apply").isHidden());

    let ticking = false;
    clock = setInterval(async () => {
      if (ticking) return;
      ticking = true;
      try { await rpc("!tick 10\n"); } finally { ticking = false; }
    }, 20);
    await page.click("#rotation-open");
    await page.waitForFunction(() => document.getElementById("rotation-counts").textContent === "-23456");
    assert.equal(await page.textContent("#rotation-angle"), "0.000");
    assert(rotationLogs.some(entry => entry.type === "log" && /原始计数=-23456 当前角=0\.000°.*Kp=1\.000 Kd=0\.150/.test(entry.text)));
    const query = await page.evaluate(() => new TextDecoder().decode(encodeFrame(999999999, "RGET")));
    const mixed = await rpc("!rlog\n!rlog\n" + query);
    const serialRecords = rotationSerialRecords(mixed);
    assert.equal(serialRecords.length, 1);
    assert.equal(serialRecords[0].phase, "ready");
    assert.equal(serialRecords[0].feedback.raw, -23456);
    assert.equal(serialRecords[0].feedback.angle_mdeg, 0);
    assert.equal(serialRecords[0].target_mdeg, null);
    assert.deepEqual(await page.evaluate(text => {
      const frames = [];
      new FrameReader((id, verb) => frames.push([id, verb])).push(new TextEncoder().encode(text));
      return frames;
    }, mixed), [[999999999, "RSTATE"]]);
    await page.evaluate(text => {
      window.receiveSerial('{"type":"m8010","ms":-1}\r\n{broken\r\n', text.slice(0, 24), text.slice(24));
    }, mixed);
    await page.waitForFunction(() => motorLog.records.filter(row => row[2] === "R轴采样").length === 1);
    assert.match(await rpc("!rstate\n"), /^!R 0 /);

    await rpc("!rtimeout 1\n");
    await page.waitForFunction(() => document.getElementById("rotation-counts").textContent === "—");
    assert(await page.locator("#rotation-go").isDisabled());
    assert.equal(await page.textContent("#rotation-state"), "等待编码器回包");
    await rpc("!rtimeout 0\n");
    await page.waitForFunction(() => !document.getElementById("rotation-go").disabled, null, {timeout: 4000});
    assert.equal(await page.textContent("#rotation-counts"), "-23456");
    assert.doesNotMatch(await page.textContent("#rotation-message"), /超时/);
    assert.match(await rpc("!rstate\n"), /^!R 0 /);

    const overrideErrors = await page.evaluate(async () => {
      const codes = [];
      for (const command of ["RGAIN 500 0", "RMOVE 1500 10000"]) {
        await link.request(command).then(() => codes.push(0), error => codes.push(error.deviceCode));
      }
      return codes;
    });
    assert.deepEqual(overrideErrors, [6, 3]);
    await page.fill("#rotation-destination", "");
    await page.click("#rotation-go");
    assert.match(await page.textContent("#rotation-message"), /目标角/);
    await page.fill("#rotation-destination", "1.5");

    await rpc("!rfollow 0\n");
    await page.click("#rotation-go");
    await page.waitForFunction(() => sent.includes("RMOVE 1500"));
    await page.waitForFunction(() => ["转动中", "等待到位"].includes(document.getElementById("rotation-state").textContent));
    assert.equal(await page.textContent("#rotation-angle"), "0.000");
    await page.waitForFunction(() => /回包模式 FOC.*下发角/.test(document.getElementById("rotation-sample").textContent));
    assert.match(await rpc("!rstate\n"), /^!R 1 -23456 -?\d+ 1280 192/);
    await rpc("!rspeed -28\n");
    await rpc("!rfollow 1\n");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已到位"));
    assert(Math.abs(Number(await page.textContent("#rotation-angle")) - 1.5) < 0.003);
    assert.match(await page.textContent("#rotation-sample"), /-6\.220 °\/s/);
    await rpc("!rspeed 0\n");
    await rpc("!rmiss\n");
    assert.match(await rpc("!rstate\n"), /^!R 1 /);
    await page.waitForFunction(() => !document.getElementById("rotation-go").disabled);
    await page.click("#rotation-go");
    await page.waitForFunction(() => sent.filter(s => s === "RMOVE 1500").length === 2);
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已到位"));
    if (process.env.NAV_TEST_SCREENSHOT) await page.screenshot({path: process.env.NAV_TEST_SCREENSHOT});

    await page.click("#rotation-stop");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已停止"));
    assert.match(await rpc("!rstate\n"), /^!R 0 /);

    await rpc("!rfollow 0\n");
    await page.fill("#rotation-destination", "-1");
    await page.click("#rotation-go");
    await page.waitForFunction(() => ["转动中", "等待到位"].includes(document.getElementById("rotation-state").textContent));
    await page.click("#stop");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已停止"));
    assert.match(await rpc("!rstate\n"), /^!R 0 /);
    await rpc("!rspeed -50\n");
    await page.click("#rotation-go");
    await page.waitForFunction(() => ["转动中", "等待到位"].includes(document.getElementById("rotation-state").textContent));
    await rpc("!radvance\n");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent === "等待到位");
    assert.match(await page.textContent("#rotation-sample"), /下发角 -1\.000° · 角度误差 2\.500°/);
    const [stillMoving] = rotationSerialRecords(await rpc("!rlog\n"));
    assert.equal(stillMoving.phase, "moving");
    assert.equal(stillMoving.reason, "none");
    assert.equal(stillMoving.target_mdeg, -1000);
    assert.equal(stillMoving.sent_mdeg, -1000);
    assert.equal(stillMoving.kp1000, 1000);
    assert.equal(stillMoving.kd1000, 150);
    assert.equal(await page.textContent("#rotation-angle"), "1.500");
    assert.match(await rpc("!rstate\n"), /^!R 1 /);
    await rpc("!rspeed 0\n");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已到位"));
    assert.match(await page.textContent("#rotation-sample"), /下发角 -1\.000° · 角度误差 2\.500°/);
    await rpc("!rcrc 1\n");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("等待停止"));
    assert(rotationLogs.some(entry => entry.type === "warning" && /无有效编码器回包.*编码器回包超时或无效/.test(entry.text)));
    const feedbackOutput = await rpc("!rlog\n");
    const [feedbackFault] = rotationSerialRecords(feedbackOutput);
    assert.equal(feedbackFault.reason, "feedback");
    assert.equal(feedbackFault.feedback, null);
    await page.evaluate(text => window.receiveSerial(text), feedbackOutput);
    await rpc("!rcrc 0\n");
    await page.waitForFunction(() => !document.getElementById("rotation-go").disabled);
    assert.match(await rpc("!rstate\n"), /^!R 0 /);
    await rpc("!rfault 2\n");
    await page.waitForFunction(() => document.getElementById("rotation-sample").textContent.includes("过流"));
    assert.match(await page.textContent("#rotation-counts"), /^-?\d+$/);
    assert(await page.locator("#rotation-go").isDisabled());
    await rpc("!rfault 0\n");
    await page.waitForFunction(() => !document.getElementById("rotation-go").disabled);
    const deviceOutput = await rpc("!rlog\n");
    const [motorFault] = rotationSerialRecords(deviceOutput);
    assert.equal(motorFault.reason, "motor_fault");
    assert.equal(motorFault.feedback.motor_err, 2);
    await page.evaluate(text => window.receiveSerial(text), deviceOutput);
    assert.match(await rpc("!rstate\n"), /^!R 0 /);
    await page.click("#rotation-go");
    await page.waitForFunction(() => ["转动中", "等待到位"].includes(document.getElementById("rotation-state").textContent));
    await page.evaluate(() => { window.pauseHeartbeat = true; });
    await rpc("!tick 400\n");
    assert.match(await rpc("!rstate\n"), /^!R 0 /);

    if (await page.evaluate(() => Boolean(link.connection))) await page.click("#connect");
    await page.waitForFunction(() => document.getElementById("log-state").textContent.includes("串口已断开"));
    const downloadReady = page.waitForEvent("download");
    await page.click("#export-log");
    const download = await downloadReady;
    assert(download.suggestedFilename().endsWith(".csv"));
    const csv = fs.readFileSync(await download.path(), "utf8");
    assert.equal(csv.split("\r\n").filter(row => row.includes('"R轴采样"')).length, 1);
    assert.equal(csv.split("\r\n").filter(row => row.includes('"R轴故障"')).length, 2);
    assert.match(csv, /"R轴采样","\{""type"":""m8010"".*""raw"":-23456/);
    assert.match(csv, /"R轴故障".*""motor_err"":2.*电机报告故障/);
    assert.match(csv, /"R轴故障".*""feedback"":null.*编码器回包异常/);

    clearInterval(clock);
    await page.close();
    const legacy = await browser.newPage();
    legacy.on("pageerror", error => errors.push(error.message));
    await legacy.addInitScript(fakeWebSerial);
    await legacy.goto("http://127.0.0.1:" + server.address().port);
    await legacy.click("#tab-motors");
    await legacy.evaluate(() => { window.oldRotation = true; });
    await legacy.click("#connect");
    await legacy.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("不支持"), null, {timeout: 6000})
      .catch(async error => {
        const diagnostic = await legacy.evaluate(() => ({
          state: document.getElementById("rotation-state").textContent,
          notice: document.getElementById("notice")?.textContent,
          sent: window.sent.slice(-12)
        }));
        throw new Error(JSON.stringify(diagnostic), {cause: error});
      });
    assert(await legacy.locator("#rotation-open").isDisabled());
    assert.deepEqual(errors, []);
    console.log("PASS R axis: real parser, UART JSON and CSV download, completion, recovery, watchdog and old firmware.");
  } finally {
    clearInterval(clock);
    await browser.close();
  }
})().catch(error => {
  console.error(error);
  process.exitCode = 1;
}).finally(() => {
  native.kill();
  server.close();
});
