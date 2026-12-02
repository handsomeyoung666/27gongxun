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
    <div class="rotation-controls rotation-move">
      <label>指令速度 / °/s<input id="rotation-rate" type="number" min="0.001" step="0.001" value="10"></label>
      <label>相对零点目标角 / °<input id="rotation-destination" type="number" step="0.001"></label>
      <button id="rotation-go" type="button" disabled>转到目标角</button>
    </div>
    <p id="rotation-message" class="hint" role="status"></p>`;
  panel.prepend(card);

  const phases = ["等待读取", "已停止 · 可给目标", "转动中", "已到位 · 保持", "等待停止回包", "故障"];
  const motorErrors = ["正常", "过热", "过流", "过压", "编码器故障", "欠压", "绕组过热", "未标定"];
  const issues = ["", "编码器回包超时或无效", "电机报告故障", "电机回包模式异常", "回转超时，未确认到位"];
  let hooks, connected = false, otherMotion = false, capability = null, protocolVersion = 0, epoch = 0;
  let polling = false, writing = false, stopping = false, gainEdited = false, identityEdited = false;
  let state = null, message = "";

  const current = () => connected && state && performance.now() - state.time < 650 ? state : null;
  const isMoving = () => [2, 4].includes(current()?.phase);
  const degrees = value => (value / 1000).toFixed(3);
  const modeName = mode => mode === 1 ? "FOC" : mode === 0 ? "停止" : String(mode);
  const hasTarget = s => [2, 3].includes(s.phase) || (s.commandValid && [4, 5].includes(s.phase));

  function decode(values) {
    const [phase, error, id, direction, kp, kd, valid, counts, angle, speed, age, mode, motorError, target,
      issue = 0, commandValid = 0, command = 0] = values;
    if (values.length !== (protocolVersion === 2 ? 14 : 17) || values.some(n => !Number.isSafeInteger(n)) ||
        phase < 0 || phase >= phases.length || error < 0 || error > 10 ||
        id < 0 || id > 14 || ![-1, 0, 1].includes(direction) || (phase !== 0 && direction === 0) ||
        kp < 0 || kp > capability || kd < 0 || kd > capability || ![0, 1].includes(valid) ||
        counts < -2147483648 || counts > 2147483647 || age < 0 || age > 0xffffffff ||
        mode < 0 || mode > 7 || motorError < 0 || motorError >= motorErrors.length ||
        issue < 0 || issue > 4 || ![0, 1].includes(commandValid)) {
      throw new Error("R 轴状态回复格式不匹配");
    }
    return {phase, error, id, direction, kp, kd, valid: Boolean(valid), counts, angle, speed,
      age, mode, motorError, target, issue, commandValid, command, time: performance.now()};
  }

  function printFeedback(s) {
    const feedback = s.valid
      ? `原始计数=${s.counts} 当前角=${degrees(s.angle)}° 实测速度=${degrees(s.speed)}°/s 回包年龄=${s.age}ms 模式=${modeName(s.mode)} 电机报码=${s.motorError}(${motorErrors[s.motorError]})`
      : "无有效编码器回包";
    const fields = [
      `[M8010 R轴] ${new Date().toISOString()} ID=${s.id} ${phases[s.phase]}`,
      feedback,
      hasTarget(s) ? `目标角=${degrees(s.target)}° 下发角=${s.commandValid ? degrees(s.command) + "°" : "—"}` : "",
      `Kp=${degrees(s.kp)} Kd=${degrees(s.kd)}`,
      s.error ? `错误码=${s.error} ${issues[s.issue] || describeError({deviceCode: s.error})}` : ""
    ];
    const line = fields.filter(Boolean).join(" | ");
    if (s.phase === 5 || (s.valid && s.motorError)) console.error(line);
    else if (s.error) console.warn(line);
    else console.log(line);
  }

  function render() {
    const s = current();
    const initialized = Boolean(s?.phase);
    const ready = !!(s?.valid && !s.motorError && ((s.phase === 1 && s.mode === 0) || (s.phase === 3 && s.mode === 1)));
    const available = Boolean(connected && capability && !writing && !stopping);
    $("open").disabled = !available || (initialized && ![1, 5].includes(s.phase));
    $("id").disabled = $("direction").disabled = $("open").disabled;
    $("stop").disabled = !connected || !capability || stopping;
    const fixed = protocolVersion === 4;
    $("kp").readOnly = $("kd").readOnly = $("rate").readOnly = fixed;
    $("apply").hidden = fixed;
    $("kp").disabled = $("kd").disabled = !fixed && (!available || !ready);
    $("apply").disabled = fixed || !available || !ready;
    $("go").disabled = !available || !ready || otherMotion || document.hidden;
    const awaitingFeedback = s?.phase === 1 && !s.valid;
    const awaitingStopMode = s?.phase === 1 && s.valid && s.mode !== 0;
    const awaitingArrival = s?.phase === 2 && s.valid && s.commandValid && s.command === s.target;
    const recoveringFeedback = s?.error === 9 && s.issue === 1 && [2, 3].includes(s.phase);
    $("state").textContent = !connected ? "未连接" : capability === false ? "固件不支持 R 轴诊断" :
      recoveringFeedback ? "等待回包恢复" : awaitingFeedback ? "等待编码器回包" :
      awaitingStopMode ? "等待停止模式" :
      awaitingArrival ? "等待到位" :
      s ? phases[s.phase] : "等待固件状态";
    $("state").dataset.tone = s?.phase === 5 || s?.motorError ? "bad" :
      s?.phase === 4 || awaitingFeedback || awaitingStopMode || recoveringFeedback ? "warn" : ready ? "good" : "";
    $("counts").textContent = s?.valid ? String(s.counts) : "—";
    $("angle").textContent = s?.valid ? degrees(s.angle) : "—";
    const showTarget = s && hasTarget(s);
    $("target").textContent = showTarget ? degrees(s.target) : "—";
    const sampleText = s?.valid
      ? `ID ${s.id} · 回包模式 ${modeName(s.mode)} · ${s.age} ms 前 · ${degrees(s.speed)} °/s · ${motorErrors[s.motorError]}`
      : "等待有效编码器回包";
    const angleError = s?.valid && (awaitingArrival || s.phase === 3)
      ? ` · 角度误差 ${degrees(Math.abs(s.target - s.angle))}°` : "";
    $("sample").textContent = showTarget && s.commandValid
      ? `${sampleText} · 下发角 ${degrees(s.command)}°${angleError}` : sampleText;
    if (s && initialized && !gainEdited && !writing) {
      $("kp").value = degrees(s.kp);
      $("kd").value = degrees(s.kd);
    }
    const feedbackError = recoveringFeedback ? "位置指令暂停推进，正在等回包。" :
      awaitingFeedback && s.error === 2 ? "读取编码器超时，等待新回包。" :
      s?.error ? issues[s.issue] || describeError({deviceCode: s.error}) : "";
    $("message").textContent = [message, feedbackError]
      .filter(Boolean).join(" · ");
  }

  function describeError(error) {
    const text = {2: "设备超时", 3: "目标角、指令速度或增益参数无效",
      7: "R 轴尚未初始化或会话已过期", 9: "轴或底盘正在执行动作",
      10: "R 轴回包、模式或电机状态异常"};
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
        const [version, kpOrLimit, kd, rate] = info;
        const validGain = value => Number.isInteger(value) && value >= 0 && value <= 65535;
        const legacy = info.length === 2 && [2, 3].includes(version) && validGain(kpOrLimit) && kpOrLimit > 0;
        const fixed = info.length === 4 && version === 4 && validGain(kpOrLimit) && kpOrLimit > 0 && validGain(kd) &&
          Number.isInteger(rate) && rate > 0 && rate <= 999999999;
        if (!legacy && !fixed) {
          capability = false;
          throw new Error("固件 R 轴诊断版本不匹配");
        }
        protocolVersion = version;
        capability = fixed ? Math.max(kpOrLimit, kd) : kpOrLimit;
        $("kp").max = $("kd").max = String(capability / 1000);
        if (fixed) {
          $("kp").value = degrees(kpOrLimit);
          $("kd").value = degrees(kd);
          $("rate").value = String(rate / 1000);
        }
      }
      const values = await hooks.request("RGET", "RSTATE");
      if (token === epoch) {
        state = decode(values);
        printFeedback(state);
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
        if (capability !== false) console.warn(`[M8010 R轴] ${new Date().toISOString()} ${message}`);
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
    const value = integer("destination", 1000, "请填写有效目标角，最多三位小数", -999999999, 999999999);
    if (protocolVersion === 4) return `RMOVE ${value}`;
    const rate = integer("rate", 1000, "请填写大于零的指令速度，最多三位小数", 1, 999999999);
    return `RMOVE ${value} ${rate}`;
  }, "目标已接收。");
  $("stop").addEventListener("click", () => void send("RSTOP", "停止请求已接收。", true));
  for (const id of ["kp", "kd"]) $(id).addEventListener("input", () => { gainEdited = true; });
  for (const id of ["id", "direction"]) $(id).addEventListener("input", () => { identityEdited = true; });

  function reset() {
    epoch++;
    if (protocolVersion === 4) {
      for (const id of ["kp", "kd", "rate"]) $(id).value = $(id).defaultValue;
    }
    protocolVersion = 0;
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
