const assert = require("node:assert/strict");
const { spawn } = require("node:child_process");
const { createServer } = require("node:http");
const fs = require("node:fs/promises");
const os = require("node:os");
const path = require("node:path");
const { setTimeout: wait } = require("node:timers/promises");

const root = process.argv[2] || path.resolve(__dirname, "..");
const executable = process.env.CHASSIS_TEST_BROWSER || "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe";
const contentType = { ".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css" };
const server = createServer(async (req, res) => {
  const pathname = new URL(req.url, "http://127.0.0.1").pathname;
  const file = pathname === "/" ? "index.html" : pathname.slice(1);
  if (!(path.extname(file) in contentType) || !/^[a-z_.]+$/.test(file)) { res.writeHead(404).end(); return; }
  try { res.writeHead(200, { "Content-Type": contentType[path.extname(file)] }).end(await fs.readFile(path.join(root, file))); }
  catch { res.end(); }
});
const mock = function () {
  if (location.search !== "?mock") return;
  window.sent = [];
  window.breakLink = false;
  window.mockArmFailure = false;
  window.mockHeldFlags = false;
  window.mockOdomValid = true;
  window.mockShutdown = false;
  window.mockHidden = false;
  Object.defineProperty(document, "hidden", { configurable: true, get: () => window.mockHidden });
  const tuning = [300000, 500000, 300000, 2000, 3000, 120000, 360000, 360000, 20000, 2000, 15000, 5000, 3000];
  const bounds = [1000,800000,1000,2000000,1000,2000000,0,20000,0,20000,1000,240000,1000,1800000,1000,1800000,1000,100000,100,15000,100,50000,100,15000,1000,20000];
  let source, mode = 1, phase = 0, action = 0, world = 0, seq = 4294967290;
  let armMask = 0, armSlot = 255, error = 0;
  const port = {
    async open(settings) {
      window.serialSettings = settings;
      this.readable = new ReadableStream({ start(c) { source = c; } });
      this.writable = new WritableStream({ write(chunk) {
        if (window.breakLink) return;
        const [id, verb, ...args] = new TextDecoder().decode(chunk).slice(1).split("*")[0].split(" ");
        window.sent.push([verb, ...args]);
        let answer = "OK";
        if (verb === "PING") answer = ["STATE", mode, phase, action, window.mockHeldFlags && mode === 3 ? 2 : error, (seq++) >>> 0, Number(window.mockOdomValid), world, Number(window.mockShutdown), ...(world ? [0, 0, 0] : [125000, -25200, 9000]), 1000, -2000, 0].join(" ");
        else if (verb === "DIAG") {
          source.enqueue(encodeFrame(0, ["ARMINFO", mode, armMask, armSlot, error].join(" ")));
          answer = "FAULTINFO 3 0 0 0 0 0";
        }
        else if (verb === "HELLO") answer = "HELLO 1 350 100000000";
        else if (verb === "LIMITS") answer = "LIMITS " + bounds.join(" ");
        else if (verb === "TUNE") answer = "TUNE " + tuning.join(" ");
        else if (verb === "SET") {
          args.forEach((value, i) => { tuning[i] = Number(value); });
          answer = "TUNE " + tuning.join(" ");
        } else if (verb === "ARM") {
          mode = 2;
          armMask = 3;
          armSlot = 255;
          error = 0;
          setTimeout(() => {
            if (window.mockArmFailure) { mode = 4; armSlot = 2; error = 2; }
            else { mode = 3; armMask = 15; }
          }, 390);
        }
        else if (verb === "DISARM") { mode = 1; phase = 0; action = 3; }
        else if (verb === "STOP") { phase = 0; action = 3; }
        else if (verb === "JOG") { phase = 1; action = 1; return; }
        else if (verb === "GOTO" || verb === "TURN") {
          phase = verb === "TURN" ? 3 : 2;
          action = 1;
          setTimeout(() => { phase = 0; action = 2; }, 280);
        } else if (verb === "POSE") world = 1;
        const bytes = encodeFrame(Number(id), answer);
        source.enqueue(bytes.slice(0, 6));
        source.enqueue(bytes.slice(6));
      } });
    },
    async close() {}
  };
  Object.defineProperty(navigator, "serial", { value: { requestPort: async () => port } });
};

(async () => {
  await new Promise(ok => server.listen(0, "127.0.0.1", ok));
  const origin = "http://127.0.0.1:" + server.address().port;
  const profile = await fs.mkdtemp(path.join(__dirname, "edge-console-"));
  const downloads = await fs.mkdtemp(path.join(os.tmpdir(), "chassis-console-download-"));
  const browser = spawn(executable, ["--headless=new", "--remote-debugging-port=0", "--disable-gpu", "--disable-extensions",
    "--no-first-run", "--user-data-dir=" + profile, "about:blank"], { windowsHide: true, stdio: "ignore" });
  const exceptions = [];
  const downloadEvents = [];
  let ws;
  try {
    let debuggerPort;
    for (let i = 0; i < 90 && !debuggerPort; i++) {
      await wait(100);
      try { debuggerPort = Number((await fs.readFile(path.join(profile, "DevToolsActivePort"), "utf8")).split("\n")[0]); } catch {}
    }
    assert.ok(debuggerPort, "Edge debugger port");
    const tabs = await fetch("http://127.0.0.1:" + debuggerPort + "/json/list").then(r => r.json());
    ws = new WebSocket(tabs.find(tab => tab.type === "page").webSocketDebuggerUrl);
    await new Promise((resolve, reject) => { ws.onopen = resolve; ws.onerror = reject; });
    let id = 1;
    const pending = new Map();
    ws.onmessage = event => {
      const data = JSON.parse(event.data);
      if (data.method === "Runtime.exceptionThrown") exceptions.push(data.params.exceptionDetails);
      if (data.method?.includes("download")) downloadEvents.push(data);
      const callback = pending.get(data.id);
      if (!callback) return;
      pending.delete(data.id);
      if (data.error) callback.reject(data.error);
      else callback.resolve(data.result);
    };
    const call = (method, params = {}) => new Promise((resolve, reject) => {
      const requestId = id++;
      pending.set(requestId, { resolve, reject });
      ws.send(JSON.stringify({ id: requestId, method, params }));
    });
    const evaluate = async expression => {
      const reply = await call("Runtime.evaluate", { expression, returnByValue: true, awaitPromise: true });
      assert.ok(!reply.exceptionDetails, JSON.stringify(reply.exceptionDetails));
      return reply.result.value;
    };
    const until = async expression => {
      for (let i = 0; i < 60; i++) {
        if (await evaluate(expression)) return;
        await wait(25);
      }
      throw new Error("Timed out: " + expression);
    };
    const click = selector => evaluate("document.querySelector(" + JSON.stringify(selector) + ").click()");
    await call("Runtime.enable");
    await call("Page.enable");
    await call("Browser.setDownloadBehavior", { behavior: "allow", downloadPath: downloads, eventsEnabled: true });
    await call("Page.addScriptToEvaluateOnNewDocument", { source: "(" + mock.toString() + ")()" });
    await call("Emulation.setDeviceMetricsOverride", { width: 1360, height: 1010, deviceScaleFactor: 1, mobile: false });
    await call("Page.navigate", { url: origin + "/" });
    await until("document.readyState === 'complete' && !!document.getElementById('parameter-12')");
    assert.ok(await evaluate("isSecureContext && !!navigator.serial"));
    assert.ok(await evaluate("document.getElementById('arm').disabled && document.getElementById('pose-x').textContent === '—'"));
    assert.equal(await evaluate("crc16('123456789')"), 0x29b1);
    assert.ok(await evaluate("(() => { let n = 0; const p = new FrameReader(() => n++); const a = encodeFrame(1, 'OK'); p.push(a.slice(0,3)); p.push(a.slice(3)); p.push(new TextEncoder().encode('@1 OK*0000\\n')); p.push(Uint8Array.from([...a,...a])); return n === 3; })()"));
    await fs.writeFile(path.join(__dirname, "27gongxun-console-desktop.png"), Buffer.from((await call("Page.captureScreenshot")).data, "base64"));
    await call("Emulation.setDeviceMetricsOverride", { width: 390, height: 820, deviceScaleFactor: 1, mobile: false });
    assert.equal(await evaluate("document.documentElement.scrollWidth - document.documentElement.clientWidth"), 0);
    await call("Emulation.setDeviceMetricsOverride", { width: 1360, height: 1010, deviceScaleFactor: 1, mobile: false });
    await call("Page.navigate", { url: origin + "/?mock" });
    await until("document.readyState === 'complete' && !!document.getElementById('parameter-12')");
    await click("#connect");
    await until("document.getElementById('tune-write').disabled === false");
    await until("document.getElementById('fault-state').textContent === '无故障记录'");
    assert.equal(await evaluate("serialSettings.baudRate"), 115200);
    assert.equal(await evaluate("document.getElementById('pose-x').textContent"), "125.0");
    assert.equal(await evaluate("document.getElementById('parameter-0').value"), "300");
    await evaluate("document.getElementById('parameter-0').value = '9999'");
    await click("#tune-write");
    assert.ok(await evaluate("document.getElementById('parameter-0').getAttribute('aria-invalid') === 'true' && !sent.some(([verb]) => verb === 'SET')"));
    await evaluate("document.getElementById('parameter-0').value = '350'");
    await click("#tune-write");
    await until("document.getElementById('notice').textContent.includes('已应用参数')");
    assert.ok(await evaluate("sent.some(([verb, speed]) => verb === 'SET' && speed === '350000')"));
    assert.equal(await evaluate("document.getElementById('arm').textContent"), "一键使能");
    await evaluate("window.mockOdomValid = false");
    await until("document.getElementById('arm').disabled && document.getElementById('arm-feedback').textContent.includes('等待电机位置反馈')");
    await evaluate("window.mockOdomValid = true; window.mockShutdown = true");
    await until("document.getElementById('arm').disabled && document.getElementById('arm-feedback').textContent.includes('等待底盘停车或失能')");
    await evaluate("window.mockShutdown = false; window.mockArmFailure = true");
    await until("!document.getElementById('arm').disabled");
    await click("#arm");
    await until("document.getElementById('arm-feedback').textContent.includes('2 / 4')");
    assert.equal(await evaluate("document.getElementById('wheel-arm-0').textContent"), "已确认");
    assert.equal(await evaluate("document.getElementById('wheel-arm-2').textContent"), "等待确认");
    await until("document.getElementById('arm-feedback').textContent.includes('右前轮')");
    assert.equal(await evaluate("document.getElementById('wheel-arm-2').textContent"), "使能失败");
    await evaluate("window.mockArmFailure = false");
    await click("#arm");
    await until("document.getElementById('mode-state').textContent === '已就绪'");
    assert.equal(await evaluate("document.getElementById('arm-feedback').textContent"), "四轮使能已确认");
    assert.equal(await evaluate("document.getElementById('arm').textContent"), "已使能");
    await until("[0,1,2,3].every(i => document.getElementById('wheel-arm-'+i).textContent === '已确认')");
    assert.ok(await evaluate("document.getElementById('goto').disabled"));
    await click("#origin");
    await until("!document.getElementById('goto').disabled");
    assert.ok(await evaluate("document.getElementById('origin').closest('.odom') && sent.some(row => row.join(' ') === 'POSE 0 0 0')"));
    assert.ok(await evaluate("['pose-x','pose-y','pose-yaw'].every(id => document.getElementById(id).textContent === '0.0')"));
    for (const [key, vx, vy] of [["ArrowUp", "100000", "0"], ["ArrowDown", "-100000", "0"], ["ArrowLeft", "0", "100000"], ["ArrowRight", "0", "-100000"]]) {
      await evaluate("document.activeElement.blur(); window.dispatchEvent(new KeyboardEvent('keydown', { key: '" + key + "', code: '" + key + "' }))");
      await until("sent.some(row => row.join(' ') === 'JOG " + vx + " " + vy + "')");
      await evaluate("window.dispatchEvent(new KeyboardEvent('keyup', { key: '" + key + "', code: '" + key + "' }))");
      await until("document.getElementById('notice').textContent.includes('接收停车请求')");
      await until("status?.phase === 0 && stopping === 0 && !pulsing");
    }
    await click("#goto");
    await until("document.getElementById('action-state').textContent === '直线执行中'");
    assert.ok(await evaluate("document.getElementById('tune-write').disabled"));
    await until("document.getElementById('action-state').textContent === '已到位'");
    assert.ok(await evaluate("sent.some(row => row.join(' ') === 'GOTO 500000 0')"));
    assert.ok(await evaluate("!document.getElementById('turn-left').disabled"));
    await click("#turn-left");
    await until("sent.some(row => row.join(' ') === 'TURN 1')");
    await until("document.getElementById('action-state').textContent === '已到位'");
    await evaluate("window.mockHeldFlags = true");
    await until("document.getElementById('mode-state').textContent === '使能保持'");
    assert.ok(await evaluate("document.getElementById('goto').disabled && document.getElementById('arm').disabled"));
    await evaluate("window.mockHeldFlags = false");
    await until("document.getElementById('mode-state').textContent === '已就绪' && !document.getElementById('goto').disabled");
    const armCount = await evaluate("sent.filter(row => row[0] === 'ARM').length");
    const helloCount = await evaluate("sent.filter(row => row[0] === 'HELLO').length");
    const stopCount = await evaluate("sent.filter(row => row[0] === 'STOP').length");
    await evaluate("window.mockHidden = true; document.dispatchEvent(new Event('visibilitychange'))");
    await until("sent.filter(row => row[0] === 'STOP').length === " + (stopCount + 1));
    await wait(800);
    await evaluate("window.mockHidden = false; document.dispatchEvent(new Event('visibilitychange'))");
    await until("sent.filter(row => row[0] === 'HELLO').length === " + (helloCount + 1) + " && document.getElementById('mode-state').textContent === '已就绪'");
    assert.equal(await evaluate("sent.filter(row => row[0] === 'ARM').length"), armCount);
    await click("#connect");
    await until("document.getElementById('connect').textContent === '连接串口' && !document.getElementById('connect').disabled");
    await click("#connect");
    await until("document.getElementById('mode-state').textContent === '已就绪'");
    assert.equal(await evaluate("sent.filter(row => row[0] === 'ARM').length"), armCount);
    assert.ok(await evaluate("!sent.some(row => row[0] === 'DISARM') && document.getElementById('arm').disabled"));
    await evaluate("window.breakLink = true");
    await until("document.getElementById('notice').textContent.includes('超时') && document.getElementById('goto').disabled");
    assert.ok(await evaluate("!document.getElementById('export-log').disabled"));
    await evaluate("(() => { const original = URL.createObjectURL; URL.createObjectURL = blob => { window.exportedBlob = blob; return original.call(URL, blob); }; })()");
    await click("#tab-motors");
    const [x, y] = await evaluate("(() => { const b = document.getElementById('export-log'); b.scrollIntoView(); const r = b.getBoundingClientRect(); return [r.x + r.width / 2, r.y + r.height / 2]; })()");
    await call("Input.dispatchMouseEvent", { type: "mousePressed", x, y, button: "left", buttons: 1, clickCount: 1 });
    await call("Input.dispatchMouseEvent", { type: "mouseReleased", x, y, button: "left", buttons: 0, clickCount: 1 });
    await until("!!window.exportedBlob");
    let download;
    for (let i = 0; i < 100 && !download; i++) {
      await wait(50);
      download = (await fs.readdir(downloads)).find(file => file.endsWith(".csv"));
    }
    const blobHex = await evaluate("window.exportedBlob.arrayBuffer().then(buffer => Array.from(new Uint8Array(buffer), b => b.toString(16).padStart(2,'0')).join(''))");
    const csv = Buffer.from(blobHex, "hex").toString("utf8");
    if (download) {
      assert.equal(await fs.readFile(path.join(downloads, download), "utf8"), csv);
      console.log("CSV file saved to the browser download directory");
    } else {
      const begin = downloadEvents.find(event => event.method === "Browser.downloadWillBegin");
      assert.ok(begin?.params.suggestedFilename.endsWith(".csv"));
      console.log("CSV browser download started and generated bytes verified; headless disk save not completed");
    }
    assert.equal(csv.charCodeAt(0), 0xfeff);
    assert.ok(csv.includes("状态回复超时") && csv.includes("固件已接收 POSE 0 0 0"));
    assert.ok(csv.includes("使能失败 · 右前轮") && csv.includes("四轮使能已确认"));
    assert.ok(csv.includes("状态回包超时 · 停车并保持使能"));
    assert.equal(exceptions.length, 0, JSON.stringify(exceptions));
    console.log("Browser localhost, responsive layout, protocol, odometry reset, motion, tuning, enable status, CSV export after disconnect, and timeout passed");
  } finally {
    if (ws) ws.close();
    browser.kill();
    server.close();
    await wait(400);
    if (path.dirname(path.resolve(profile)) === path.resolve(__dirname) &&
        path.basename(profile).startsWith("edge-console-")) {
      await fs.rm(profile, { recursive: true, force: true, maxRetries: 3 }).catch(() => {});
    }
    if (path.dirname(path.resolve(downloads)) === path.resolve(os.tmpdir()) &&
        path.basename(downloads).startsWith("chassis-console-download-")) {
      await fs.rm(downloads, { recursive: true, force: true, maxRetries: 3 }).catch(() => {});
    }
  }
})().catch(error => { console.error(error); process.exitCode = 1; });
