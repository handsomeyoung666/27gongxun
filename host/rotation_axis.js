/* M8010 diagnostics on the existing UART4 host session. */
(() => {
  "use strict";
  const $ = id => document.getElementById("rotation-" + id);
  const panel = document.getElementById("panel-motors");
  const card = document.createElement("section");
  card.className = "card rotation-axis";
  card.setAttribute("aria-labelledby", "rotation-title");
  card.innerHTML = `
    <div class="card-head"><h2 id="rotation-title">M8010 · R 回转轴</h2><span id="rotation-state" class="badge">未连接</span></div>
    <dl class="rotation-feedback">
      <div><dt>编码器原始计数</dt><dd id="rotation-counts">—</dd></div>
      <div><dt>当前输出角 / °</dt><dd id="rotation-angle">—</dd></div>
      <div><dt>目标角 / °</dt><dd id="rotation-target">—</dd></div>
    </dl>
    <p class="hint" id="rotation-sample">等待编码器回包</p>
    <div class="rotation-controls rotation-connection">
      <label>电机 ID<input id="rotation-id" type="number" min="0" max="14" step="1" value="0"></label>
      <label>正向映射<select id="rotation-direction"><option value="1">同向</option><option value="-1">反向</option></select></label>
      <button id="rotation-open" type="button" disabled>读编码器并设零</button>
      <button id="rotation-stop" class="stop" type="button" disabled>停止 R 轴</button>
    </div>
    <div class="rotation-controls rotation-gains">
      <label>位置 Kp<input id="rotation-kp" type="number" min="0.001" max="25.599" step="0.001" value="0.001"></label>
      <label>阻尼 Kd<input id="rotation-kd" type="number" min="0" max="25.599" step="0.001" value="0.001"></label>
      <button id="rotation-apply" type="button" disabled>应用增益</button>
    </div>
    <div class="rotation-controls">
      <label>行程下限 / °<input id="rotation-min" type="number" step="0.001" max="0"></label>
      <label>行程上限 / °<input id="rotation-max" type="number" step="0.001" min="0"></label>
      <label>指令速度 / °/s<input id="rotation-rate" type="number" min="0.001" step="0.001" value="10"></label>
    </div>
    <div class="rotation-controls rotation-move">
      <label>相对零点目标角 / °<input id="rotation-destination" type="number" step="0.001"></label>
      <button id="rotation-go" type="button" disabled>转到目标角</button>
    </div>
    <p id="rotation-message" class="hint" role="status"></p>`;
  panel.prepend(card);

  const phases = ["等待读取", "已停止 · 可给目标", "转动中", "已到位 · 保持", "等待停止回包", "故障"];
  const motorErrors = ["正常", "过热", "过流", "过压", "编码器故障", "欠压", "绕组过热", "未标定"];
  let hooks, connected = false, otherMotion = false, capability = null, epoch = 0;
  let polling = false, writing = false, stopping = false, gainEdited = false, identityEdited = false;
  let state = null, message = "";

  const current = () => connected && state && performance.now() - state.time < 650 ? state : null;
  const isMoving = () => [2, 4].includes(current()?.phase);
  const degrees = value => (value / 1000).toFixed(3);

  function decode(values) {
    const [phase, error, id, direction, kp, kd, valid, counts, angle, speed, age, mode, motorError, target] = values;
    if (values.length !== 14 || values.some(n => !Number.isSafeInteger(n)) ||
        phase < 0 || phase >= phases.length || error < 0 || error > 10 ||
        id < 0 || id > 14 || ![-1, 0, 1].includes(direction) || (phase !== 0 && direction === 0) ||
        kp < 0 || kp > capability || kd < 0 || kd > capability || ![0, 1].includes(valid) ||
        counts < -2147483648 || counts > 2147483647 || age < 0 || age > 0xffffffff ||
        mode < 0 || mode > 7 || motorError < 0 || motorError >= motorErrors.length) {
      throw new Error("R 轴状态回复格式不匹配");
    }
    return {phase, error, id, direction, kp, kd, valid: Boolean(valid), counts, angle, speed,
      age, mode, motorError, target, time: performance.now()};
  }

  function render() {
    const s = current();
    const initialized = Boolean(s?.phase);
    const ready = !!(s?.valid && !s.motorError && [1, 3].includes(s.phase));
    const available = Boolean(connected && capability && !writing && !stopping);
    $("open").disabled = !available || (initialized && ![1, 5].includes(s.phase));
    $("id").disabled = $("direction").disabled = $("open").disabled;
    $("stop").disabled = !connected || !capability || stopping;
    $("apply").disabled = $("kp").disabled = $("kd").disabled = !available || !ready;
    $("go").disabled = !available || !ready || otherMotion || document.hidden;
    $("state").textContent = !connected ? "未连接" : capability === false ? "固件不支持 R 轴诊断" :
      s ? phases[s.phase] : "等待固件状态";
    $("state").dataset.tone = s?.phase === 5 || s?.motorError ? "bad" :
      s?.phase === 4 ? "warn" : ready ? "good" : "";
    $("counts").textContent = s?.valid ? String(s.counts) : "—";
    $("angle").textContent = s?.valid ? degrees(s.angle) : "—";
    $("target").textContent = s && [2, 3].includes(s.phase) ? degrees(s.target) : "—";
    $("sample").textContent = s?.valid
      ? `ID ${s.id} · 反馈 ${s.age} ms 前 · ${degrees(s.speed)} °/s · ${motorErrors[s.motorError]}`
      : "等待有效编码器回包";
    if (s && initialized && !gainEdited && !writing) {
      $("kp").value = degrees(s.kp);
      $("kd").value = degrees(s.kd);
    }
    $("message").textContent = [message, s?.error ? describeError({deviceCode: s.error}) : ""]
      .filter(Boolean).join(" · ");
  }

  function describeError(error) {
    const text = {2: "设备通信或回转超时", 3: "角度、行程或增益超出范围",
      7: "R 轴尚未初始化或会话已过期", 9: "轴或底盘正在执行动作",
      10: "R 轴回包、模式、故障码或行程异常"};
    return text[error.deviceCode] || error.message || deviceError(error.deviceCode);
  }

  async function refresh() {
    if (!hooks || !connected || document.hidden || polling || writing || stopping ||
        capability === false || (panel.hidden && !isMoving())) return;
    const token = epoch;
    polling = true;
    try {
      if (capability === null) {
        const info = await hooks.request("RINFO", "RINFO");
        if (token !== epoch) return;
        if (info.length !== 2 || info[0] !== 1 || !Number.isInteger(info[1]) || info[1] < 1 ||
            info[1] > 65535) {
          capability = false;
          throw new Error("固件 R 轴诊断版本不匹配");
        }
        capability = info[1];
        $("kp").max = $("kd").max = String(capability / 1000);
      }
      const values = await hooks.request("RGET", "RSTATE");
      if (token === epoch) {
        state = decode(values);
        if (state.phase && !writing && !identityEdited) {
          $("id").value = String(state.id);
          $("direction").value = String(state.direction);
        }
      }
    } catch (error) {
      if (token === epoch) {
        state = null;
        if (capability === null && error.deviceCode === 6) capability = false;
        message = "状态读取失败：" + describeError(error);
      }
    } finally {
      if (token === epoch) {
        polling = false;
        render();
      }
    }
  }

  function integer(id, scale, label, min, max) {
    const raw = $(id).valueAsNumber * scale;
    const value = Math.round(raw);
    if (!Number.isSafeInteger(value) || Math.abs(raw - value) > 0.00001 || value < min || value > max) {
      throw new Error(label);
    }
    return value;
  }

  async function send(command, accepted, stop = false) {
    if (!connected || !capability || (stop ? stopping : writing || stopping)) return;
    const token = epoch;
    if (stop) stopping = true;
    else writing = true;
    render();
    try {
      await hooks.request(command);
      if (token !== epoch) return;
      message = accepted;
      if (/^R(INIT|GAIN) /.test(command)) gainEdited = false;
      if (command.startsWith("RINIT ")) identityEdited = false;
      hooks.log?.(command + " 已接收");
    } catch (error) {
      if (token === epoch) message = describeError(error);
    } finally {
      if (token === epoch) {
        if (stop) stopping = false;
        else writing = false;
        void refresh();
        render();
      }
    }
  }

  function action(element, readCommand, accepted) {
    $(element).addEventListener("click", () => {
      try {
        void send(readCommand(), accepted);
      } catch (error) {
        message = error.message;
        render();
      }
    });
  }

  action("open", () => `RINIT ${integer("id", 1, "电机 ID 应为 0～14 的整数", 0, 14)} ${$("direction").value}`,
    "已接收编码器反馈，当前位置已设为参考零点。");
  action("apply", () => `RGAIN ${integer("kp", 1000, "请填写范围内的 Kp，最多三位小数", 1, capability)} ${integer("kd", 1000, "请填写范围内的 Kd，最多三位小数", 0, capability)}`,
    "增益已写入固件配置，在 FOC 指令中生效。");
  action("go", () => {
    const low = integer("min", 1000, "请填写经确认的行程下限（≤ 0°）", -999999999, 0);
    const high = integer("max", 1000, "请填写经确认的行程上限（≥ 0°）", 0, 999999999);
    if (low >= high) throw new Error("行程上限须大于下限");
    const value = integer("destination", 1000, "目标角须在已填写的行程内", low, high);
    const rate = integer("rate", 1000, "请填写大于零的指令速度，最多三位小数", 1, 999999999);
    return `RMOVE ${value} ${low} ${high} ${rate}`;
  }, "目标已接收。");
  $("stop").addEventListener("click", () => void send("RSTOP", "停止请求已接收。", true));
  for (const id of ["kp", "kd"]) $(id).addEventListener("input", () => { gainEdited = true; });
  for (const id of ["id", "direction"]) $(id).addEventListener("input", () => { identityEdited = true; });

  function reset() {
    epoch++;
    capability = null;
    state = null;
    polling = writing = stopping = gainEdited = identityEdited = false;
    message = "";
    render();
  }

  window.RotationAxis = Object.freeze({
    bind(value) { hooks = value; },
    reset,
    isMoving,
    update(value) {
      const wasConnected = connected;
      connected = value.connected;
      otherMotion = value.otherMotion;
      if (wasConnected && !connected) reset();
      render();
    }
  });
  setInterval(() => void refresh(), 150);
  render();
})();
