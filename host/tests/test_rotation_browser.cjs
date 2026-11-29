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
    await page.addInitScript(fakeWebSerial);
    await page.goto("http://127.0.0.1:" + server.address().port);
    await page.click("#tab-motors");
    assert.equal(await page.locator("#rotation-min, #rotation-max").count(), 0);
    assert(await page.locator("#rotation-go").isDisabled());
    await page.click("#connect");
    await page.waitForFunction(() => !document.getElementById("rotation-open").disabled);
    assert.equal(await page.evaluate(() => sent.some(s => /^(RINIT|RMOVE) /.test(s))), false);

    let ticking = false;
    clock = setInterval(async () => {
      if (ticking) return;
      ticking = true;
      try { await rpc("!tick 10\n"); } finally { ticking = false; }
    }, 20);
    await page.click("#rotation-open");
    await page.waitForFunction(() => document.getElementById("rotation-counts").textContent === "-23456");
    assert.equal(await page.textContent("#rotation-angle"), "0.000");
    assert.match(await rpc("!rstate\n"), /^!R 0 /);

    await page.fill("#rotation-kp", "1");
    await page.fill("#rotation-kd", "0.15");
    await page.click("#rotation-apply");
    await page.waitForFunction(() => sent.includes("RGAIN 1000 150"));
    await page.fill("#rotation-rate", "0");
    await page.fill("#rotation-destination", "1.5");
    await page.click("#rotation-go");
    assert.match(await page.textContent("#rotation-message"), /指令速度/);
    assert.equal(await page.evaluate(() => sent.some(s => s.startsWith("RMOVE "))), false);

    await rpc("!rfollow 0\n");
    await page.fill("#rotation-rate", "10");
    await page.click("#rotation-go");
    await page.waitForFunction(() => sent.includes("RMOVE 1500 10000"));
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent === "转动中");
    assert.equal(await page.textContent("#rotation-angle"), "0.000");
    assert.match(await rpc("!rstate\n"), /^!R 1 -23456 -?\d+ 1280 192/);
    await rpc("!rfollow 1\n");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已到位"));
    assert(Math.abs(Number(await page.textContent("#rotation-angle")) - 1.5) < 0.003);
    if (process.env.NAV_TEST_SCREENSHOT) await page.screenshot({path: process.env.NAV_TEST_SCREENSHOT});

    await page.click("#rotation-stop");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已停止"));
    assert.match(await rpc("!rstate\n"), /^!R 0 /);

    await rpc("!rfollow 0\n");
    await page.fill("#rotation-destination", "-1");
    await page.click("#rotation-go");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent === "转动中");
    await page.click("#stop");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已停止"));
    assert.match(await rpc("!rstate\n"), /^!R 0 /);
    await page.click("#rotation-go");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent === "转动中");
    await rpc("!rcrc 1\n");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("等待停止"));
    await rpc("!rcrc 0\n");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent === "故障");
    assert.match(await rpc("!rstate\n"), /^!R 0 /);
    assert(await page.locator("#rotation-go").isDisabled());
    await rpc("!rfault 2\n");
    await page.waitForFunction(() => document.getElementById("rotation-sample").textContent.includes("过流"));
    assert.match(await page.textContent("#rotation-counts"), /^-?\d+$/);
    await rpc("!rfault 0\n");
    await page.click("#rotation-stop");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("已停止"));
    await page.click("#rotation-go");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent === "转动中");
    await page.evaluate(() => { window.pauseHeartbeat = true; });
    await rpc("!tick 400\n");
    assert.match(await rpc("!rstate\n"), /^!R 0 /);

    await page.reload();
    await page.click("#tab-motors");
    await page.evaluate(() => { window.oldRotation = true; });
    await page.click("#connect");
    await page.waitForFunction(() => document.getElementById("rotation-state").textContent.includes("不支持"));
    assert(await page.locator("#rotation-open").isDisabled());
    assert.deepEqual(errors, []);
    console.log("PASS R axis: signed live encoder, PD wire values, target plus speed, feedback-based completion, stop, CRC failure, watchdog and old firmware.");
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
