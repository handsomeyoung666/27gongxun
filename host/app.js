"use strict";

const el = id => document.getElementById(id);
const modeNames = ["启动中", "已失能", "使能中", "已就绪", "故障"];
const actionNames = ["空闲", "运行中", "已到位", "已取消", "故障"];
const phaseNames = ["", "手动", "直线", "转弯"];
const tuningFields = [
  ["linear", "直线最高速度", "mm/s"],
  ["linear", "直线加速度", "mm/s²"],
  ["linear", "直线减速度", "mm/s²"],
  ["linear", "横向 Kp", "1/s"],
  ["linear", "航向 Kp", "1/s"],
  ["turn", "最高角速度", "°/s"],
  ["turn", "起转加速度", "°/s²"],
  ["turn", "转弯减速度", "°/s²"],
  ["stop", "位置容差", "mm"],
  ["stop", "直线航向容差", "°"],
  ["stop", "停稳平移速度", "mm/s"],
  ["stop", "停稳角速度", "°/s"],
  ["stop", "停稳样本数", "组", true],
  ["turn", "转弯制动余量", "°"],
  ["turn", "转弯到位容差", "°"]
];
const turnBrakeIndex = 13;
const turnToleranceIndex = 14;
const directions = { forward: [1, 0], back: [-1, 0], left: [0, 1], right: [0, -1] };
const arrows = { ArrowUp: "forward", ArrowDown: "back", ArrowLeft: "left", ArrowRight: "right" };
const jogButtons = Array.from(document.querySelectorAll("[data-jog]"));
const motionInputs = ["target-x", "target-y", "target-yaw", "goto"];
const targetYaw = el("target-yaw");
const nextTurn = el("next-turn");
const tuneInputs = tuningFields.map(([group, labelText, unit, integer], index) => {
  const row = document.createElement("div");
  row.className = "param-row";
  const input = document.createElement("input");
  input.id = "parameter-" + index;
  input.type = "number";
  input.step = integer ? "1" : "any";
  input.placeholder = "—";
  const label = document.createElement("label");
  label.htmlFor = input.id;
  label.textContent = labelText;
  const units = document.createElement("small");
  units.textContent = unit;
  row.append(label, input, units);
  el(group + "-params").append(row);
  input.addEventListener("input", () => input.removeAttribute("aria-invalid"));
  return input;
});
const motorLog = new MotorLog();
const motorCards = wheelNames.map(name => {
  const card = document.createElement("article");
  card.className = "motor";
  const title = document.createElement("h3");
  const address = document.createElement("small");
  const current = document.createElement("p");
  const history = document.createElement("p");
  title.append(name, address);
  card.append(title, current, history);
  el("motor-grid").append(card);
  return { card, address, current, history };
});

let status = null;
let armInfo = null;
let limits = null;
let applied = null;
let handshake = false;
let coordinateLimit = null;
let timeoutMs = 0;
let lastStateMs = 0;
let motorData = null;
let lastMotorMs = 0;
let headingData = null;
let lastMotorRequest = -Infinity;
let busy = false;
let pulsing = false;
let stopping = 0;
let connecting = false;
let jog = null;
let trace = [];
let lastSequence = null;
let goal = null;
let renderQueued = false;

function badge(id, text, tone = "") {
  const node = el(id);
  node.textContent = text;
  node.dataset.tone = tone;
}

function notice(text, bad = false) {
  const node = el("notice");
  node.textContent = text;
  node.dataset.tone = bad ? "bad" : "";
}

function renderArmFeedback() {
  const node = el("arm-feedback");
  const info = armInfo?.mode === status?.mode ? armInfo : null;
  let message = "";
  let tone = "";
  if (status?.mode === 2) {
    message = info ? "逐轮确认中 · " + info.count + " / 4" : "正在等待四轮使能确认";
  } else if (status?.mode === 3) {
    message = status.error === 2 ? "保持使能 · 已停车，等待状态反馈" : "四轮使能已确认";
    tone = status.error ? "" : "good";
  } else if (info?.error && info.slot < wheelNames.length) {
    message = "使能失败 · " + wheelNames[info.slot] + "轮 · " + deviceError(info.error);
    tone = "bad";
  }
  if (node.textContent !== message) node.textContent = message;
  node.dataset.tone = tone;
}

function render() {
  const live = Boolean(handshake && status);
  const idle = live && status.phase === 0 && !status.shutdown;
  const ready = live && status.mode === 3 && status.valid && !status.shutdown && !status.error;
  const coordinateBusy = window.NavClient.isBusy() || window.StartFrameUI.isPending();
  const allowJog = ready && applied && !busy && !coordinateBusy && (idle || status.phase === 1);
  const allowNav = ready && idle && !busy && !coordinateBusy;
  el("connect").textContent = link.connection ? "断开串口" : "连接串口";
  el("connect").disabled = connecting || Boolean(link.closing);
  el("arm").disabled = !(idle && (status.mode === 1 || status.mode === 4) && status.valid && !busy);
  el("disarm").disabled = !handshake;
  el("stop").disabled = !handshake;
  el("origin").disabled = !(idle && status.mode !== 2 && !busy && !coordinateBusy);
  for (const id of motionInputs) el(id).disabled = !(allowNav && status.world && window.StartFrameUI.canTarget());
  const hasTargetYaw = targetYaw.value !== "" || targetYaw.validity.badInput;
  if (hasTargetYaw) nextTurn.value = "heading";
  else if (nextTurn.value === "heading") nextTurn.value = "0";
  nextTurn.disabled = !(allowNav && status.world && window.StartFrameUI.canTarget()) || hasTargetYaw;
  el("turn-left").disabled = el("turn-right").disabled = !allowNav;
  el("jog-speed").disabled = !allowJog || Boolean(jog);
  for (const button of jogButtons) {
    button.disabled = !allowJog;
    button.classList.toggle("active", jog?.direction === button.dataset.jog);
  }
  el("tune-read").disabled = !live || busy;
  const canWrite = idle && (status.mode === 1 || status.mode === 3) && !busy && !coordinateBusy && limits && applied;
  el("tune-write").disabled = !canWrite;
  tuneInputs.forEach((input, i) => {
    input.disabled = !canWrite || i >= limits.length;
  });
  badge("link-state", live ? "通信正常" : connecting || handshake ? "等待设备" : "未连接", live ? "good" : "");
  const waitingFlags = live && status.mode === 3 && status.error === 2;
  badge("mode-state", live ? status.shutdown ? "停车处理中" : waitingFlags ? "使能保持" : modeNames[status.mode] : "—",
    live ? status.mode === 4 ? "bad" : ready ? "good" : status.mode === 2 || waitingFlags ? "warn" : "" : "");
  badge("action-state", live ? status.action === 1 ? phaseNames[status.phase] + "执行中" : actionNames[status.action] : "—",
    live && status.action === 2 ? "good" : live && status.action === 4 ? "bad" : "");
  badge("odom-state", live ? status.valid ? "数据有效" : "等待反馈" : "无反馈", live && status.valid ? "good" : "");
  const pose = live && status.valid ? status.pose : null;
  const velocity = pose ? status.velocity : null;
  ["pose-x", "pose-y", "pose-yaw"].forEach((id, i) => el(id).textContent = pose ? pose[i].toFixed(1) : "—");
  ["vel-x", "vel-y", "vel-yaw"].forEach((id, i) => el(id).textContent = velocity ? velocity[i].toFixed(1) : "—");
  el("world-state").textContent = live && status.world ? "里程计坐标基准已设定" : "点到点前请先确认坐标基准";
  el("map-hint").textContent = !pose ? "等待有效里程计" : status.world ? "世界坐标 · mm" : "相对坐标 · mm";
  renderHeading(pose !== null);
  el("clear-trace").disabled = !trace.length;
  renderArmFeedback();
  renderMotors(live);
  queueMap();
  window.NavClient.update({connected:live && !connecting,mode:status?.mode,phase:status?.phase,valid:status?.valid,manualBusy:busy || stopping>0,shutdown:status?.shutdown || window.StartFrameUI.isPending() || window.AuxMotors.isMoving() || window.RotationAxis.isMoving()});
  window.StartFrameUI.update({...status,connected:live && !connecting,busy});
  if (coordinateBusy) el("arm").disabled=true;
  window.AuxMotors.update({connected:live&&!connecting,navBusy:window.NavClient.isBusy() || window.RotationAxis.isMoving()});
  window.RotationAxis.update({connected:live&&!connecting,otherMotion:!!status?.phase ||
    !!status?.shutdown || window.NavClient.isBusy() || window.AuxMotors.isMoving() || stopping>0});
}

function renderHeading(poseValid) {
  const info = headingData && performance.now() - headingData.receivedAt < 1000 ? headingData : null;
  const source = poseValid && info ? info.aligned ? "IMU 已对齐" : "轮式估算" : "—";
  const raw = info && info.age < 0xffffffff ? info.yaw.toFixed(1) + "°（" + info.age + " ms）" : "—";
  el("heading-source").textContent = "航向来源 " + source + " · IMU 原始角度 " + raw;
}

function renderMotors(live) {
  const available = live && motorData && performance.now() - lastMotorMs < 1000;
  for (const [i, nodes] of motorCards.entries()) {
    const wheel = available ? motorData.wheels[i] : null;
    const diagnosis = wheel ? describeMotor(wheel, motorData) : null;
    nodes.address.textContent = wheel?.address ? hexByte(wheel.address) : "—";
    nodes.current.textContent = diagnosis ? diagnosis.current.join("、") || diagnosis.health : "等待诊断";
    nodes.history.textContent = diagnosis?.history.length ? "曾出现 " + diagnosis.history.join("、") : "";
    nodes.card.dataset.tone = diagnosis?.current.length ? "bad" : "";
  }
  const count = motorLog.records.length;
  el("export-log").disabled = !count;
  el("log-state").textContent = available ? "正在记录四轮反馈，已保留 " + count + " 条采样与事件" :
    live ? "等待诊断数据，请确认已下载配套固件" :
    count ? "串口已断开，可导出已保留的 " + count + " 条采样与事件" : "连接后记录电机反馈。断开串口后仍可导出。";
}

const link = new SerialLink(onMessage, reason => {
  if (handshake) motorLog.event(reason);
  window.FaultDiagnostics.disconnect();
  window.StartFrameUI.invalidate("通信已断开，请重新确认停车位置。");
  handshake = false;
  status = limits = applied = goal = null;
  armInfo = null;
  lastStateMs = 0;
  motorData = null;
  headingData = null;
  lastSequence = null;
  jog = null;
  trace = [];
  for (const input of tuneInputs) {
    input.value = "";
    input.removeAttribute("aria-invalid");
  }
  el("tune-state").textContent = "连接后从固件读取。底盘空闲时可应用，断电恢复工程默认值。";
  notice(reason);
  render();
  // 串口释放完成后恢复连接按钮
  setTimeout(() => {
    link.closing?.finally(render);
    render();
  }, 0);
});

function parseState(values) {
  if (values.length !== 14) return null;
  const [mode, phase, action, error, seq, valid, world, shutdown] = values;
  if (!modeNames[mode] || phase < 0 || phase >= phaseNames.length || !actionNames[action] ||
      seq < 0 || seq > 0xffffffff || ![valid, world, shutdown].every(flag => flag === 0 || flag === 1)) {
    return null;
  }
  return {
    mode, phase, action, error, seq, valid: Boolean(valid), world: Boolean(world), shutdown: Boolean(shutdown),
    pose: values.slice(8, 11).map(value => value / 1000),
    velocity: values.slice(11).map(value => value / 1000)
  };
}

function onMessage(verb, values) {
  if (!handshake) return;
  if (verb === "FAULTINFO") { window.FaultDiagnostics.receive(values); return; }
  if (verb === "HEADING") {
    const [aligned, age, yaw] = values;
    if (values.length === 3 && (aligned === 0 || aligned === 1) &&
        age >= 0 && age <= 0xffffffff && Math.abs(yaw) <= 180000) {
      headingData = { aligned: Boolean(aligned), age, yaw: yaw / 1000, receivedAt: performance.now() };
      renderHeading(Boolean(status?.valid));
    }
    return;
  }
  if (verb === "ARMINFO") {
    const [mode, mask, slot, error] = values;
    if (values.length !== 4 || !modeNames[mode] || mask < 0 || mask > 15 ||
        (slot !== 255 && !wheelNames[slot]) || error < 0) return;
    const count = wheelNames.reduce((total, _, i) => total + Number(Boolean(mask & (1 << i))), 0);
    const progressChanged = !armInfo || mode !== armInfo.mode || mask !== armInfo.mask;
    const failureChanged = progressChanged || slot !== armInfo?.slot || error !== armInfo?.error;
    armInfo = { mode, mask, slot, count, error };
    if (failureChanged && error && slot < wheelNames.length) {
      motorLog.event("使能失败 · " + wheelNames[slot] + "轮 · " + deviceError(error));
    } else if (progressChanged && mode === 3 && count === wheelNames.length) {
      motorLog.event("四轮使能已确认");
    }
    renderArmFeedback();
    return;
  }
  if (verb === "MOTORS") {
    const decoded = decodeMotors(values);
    if (decoded) {
      lastMotorMs = performance.now();
      motorData = decoded;
      motorLog.sample(decoded);
      renderMotors(Boolean(status));
    }
    return;
  }
  if (verb === "ERR" && values.length === 1) {
    if (values[0] !== 9 || !jog) notice(deviceError(values[0]), true);
    if (jog && values[0] !== 9) endJog();
    return;
  }
  if (verb !== "STATE") return;
  const state = parseState(values);
  if (!state) return;
  lastStateMs = performance.now();
  if (state.error && (state.error !== status?.error || state.mode !== status?.mode)) {
    if (state.mode === 3 && state.error === 2) {
      notice("电机状态回包超时，已暂停运动并保持使能");
      motorLog.event("状态回包超时 · 停车并保持使能");
    } else {
      notice(deviceError(state.error), true);
      motorLog.event("底盘错误 " + deviceError(state.error));
    }
  } else if (state.mode === 3 && !state.error && status?.mode === 3 && status.error === 2) {
    notice("状态反馈已恢复，可以下发新指令");
  }
  if (state.valid && state.seq !== lastSequence) {
    const point = state.pose.slice(0, 2);
    const previous = trace.at(-1);
    if (!previous || Math.hypot(point[0] - previous[0], point[1] - previous[1]) >= 2) trace.push(point);
    if (trace.length > 1200) trace.shift();
    lastSequence = state.seq;
  }
  const jogCancelled = state.action === 3 && state.phase === 0 && status?.phase === 1;
  status = state;
  if (jog && (state.mode !== 3 || state.error || state.shutdown || !state.valid || state.phase > 1 || jogCancelled)) {
    endJog(false);
  }
  render();
}

async function startHostSession() {
  const hello = await link.request("HELLO", "HELLO");
  if (hello.length !== 3 || hello[0] !== 1 || hello[1] <= 0 || hello[2] <= 0) {
    throw new Error("固件协议版本不匹配");
  }
  timeoutMs = hello[1];
  coordinateLimit = hello[2];
  lastStateMs = performance.now();
  lastMotorRequest = -Infinity;
  handshake = true;
  window.StartFrameUI.invalidate("新通信会话，请重新确认停车位置。");
  window.NavClient.sessionReset();
  window.AuxMotors.reset();
  window.RotationAxis.reset();
  window.FaultDiagnostics.reset(true);
}

async function connect() {
  if (connecting) return;
  connecting = true;
  render();
  try {
    if (link.connection) {
      jog = null;
      if (handshake) {
        try {
          await link.request("STOP");
          motorLog.event("固件已接收 STOP");
        } catch (error) {
          await link.close("串口已断开 · 等待固件失联保护");
          return;
        }
      }
      await link.close();
      return;
    }
    await link.open();
    notice("串口已打开，正在确认固件协议");
    await startHostSession();
    motorLog.open();
    await link.send("PING");
    let bounds;
    try {
      bounds = await link.request("LIMITS TURN", "LIMITS");
    } catch (error) {
      if (error.deviceCode !== 6) throw error;
      bounds = await link.request("LIMITS", "LIMITS");
    }
    if (bounds.length !== tuneInputs.length * 2 && bounds.length !== turnBrakeIndex * 2) {
      throw new Error("参数范围字段数不匹配");
    }
    limits = tuneInputs.slice(0, bounds.length / 2).map((input, i) => {
      const lo = bounds[i * 2] / 1000;
      const hi = bounds[i * 2 + 1] / 1000;
      input.min = String(lo);
      input.max = String(hi);
      return [lo, hi];
    });
    for (const id of ["target-x", "target-y"]) {
      el(id).min = String(-coordinateLimit / 1000);
      el(id).max = String(coordinateLimit / 1000);
    }
    loadTuning(await link.request(tuningReadCommand(), "TUNE"));
    notice("固件协议已连接。底盘状态见控制面板。");
  } catch (error) {
    await link.close("连接失败 · " + error.message);
    if (error.name !== "NotFoundError") notice("连接失败 · " + error.message, true);
  } finally {
    connecting = false;
    render();
  }
}

async function pulse() {
  if (!handshake || !link.connection || connecting || document.hidden) return;
  if (performance.now() - lastStateMs > timeoutMs * 2) {
    await link.close("里程计状态回复超时 · 请重新连接串口");
    return;
  }
  if (pulsing || stopping) return;
  pulsing = true;
  try {
    await link.send("PING");
    if (jog) await link.send(jog.command);
    if (handshake && !stopping && performance.now() - lastMotorRequest >= 240) {
      lastMotorRequest = performance.now();
      await link.send("DIAG");
    }
  } catch (error) {
    await link.close("串口发送失败 · " + error.message);
  } finally {
    pulsing = false;
  }
}

async function command(text, success, onAccepted = () => {}) {
  if (busy || !handshake) return;
  busy = true;
  render();
  try {
    await link.request(text);
    onAccepted();
    motorLog.event("固件已接收 " + text);
    notice(success);
    return true;
  } catch (error) {
    motorLog.event("命令未确认 " + text + " · " + error.message);
    notice(error.message, true);
    return false;
  } finally {
    busy = false;
    render();
  }
}

async function stop(text = "STOP", reason = "停车或失能已取消本次任务。") {
  window.AuxMotors.hostStop();
  window.StartFrameUI.cancelPending();
  window.NavClient.cancel(reason);
  jog = null;
  render();
  if (!handshake) return;
  stopping++;
  try {
    await link.request(text);
    motorLog.event("固件已接收 " + text);
    notice(text === "DISARM" ? "固件已接收失能请求" : "固件已接收停车请求");
  } catch (error) {
    await link.close("停止请求未确认 · 等待固件失联保护");
    notice("停止请求未确认 · " + error.message + " · 等待固件失联保护", true);
  } finally {
    stopping--;
  }
}

function beginJog(direction, token) {
  if (jog || el("jog-speed").disabled) return false;
  const speed = el("jog-speed").valueAsNumber;
  if (!Number.isFinite(speed) || speed <= 0 || speed > applied[0]) {
    notice("手动速度应大于 0 且不超过直线最高速度 " + applied[0] + " mm/s", true);
    return false;
  }
  const [vx, vy] = directions[direction].map(axis => Math.round(axis * speed * 1000));
  jog = { direction, token, command: "JOG " + vx + " " + vy };
  render();
  void pulse();
  return true;
}

function endJog(sendStop = true) {
  if (!jog) return;
  jog = null;
  if (sendStop) void stop();
  else render();
}

function tuningReadCommand() {
  return limits.length === tuneInputs.length ? "TUNE TURN" : "TUNE";
}

function loadTuning(values) {
  if (values.length !== limits.length) throw new Error("参数回读字段数不匹配");
  applied = values.map((value, i) => {
    const decoded = value / 1000;
    tuneInputs[i].value = String(decoded);
    tuneInputs[i].removeAttribute("aria-invalid");
    return decoded;
  });
  el("jog-speed").max = String(applied[0]);
  if (el("jog-speed").valueAsNumber > applied[0]) el("jog-speed").value = String(applied[0]);
  el("tune-state").textContent = values.length === tuneInputs.length
    ? "已读取固件当前值。应用后本次上电有效。"
    : "已读取旧版固件参数。分别调整转弯制动余量和到位容差需更新固件。";
}

async function updateParameters(write) {
  if (busy || !handshake || !limits) return;
  const values = [];
  if (write) {
    for (const [i, input] of tuneInputs.slice(0, limits.length).entries()) {
      const value = input.valueAsNumber;
      const [lo, hi] = limits[i];
      if (!Number.isFinite(value) || value < lo || value > hi || (tuningFields[i][3] && !Number.isInteger(value))) {
        input.setAttribute("aria-invalid", "true");
        input.focus();
        notice(tuningFields[i][1] + "的范围是 " + lo + " 至 " + hi + (tuningFields[i][3] ? "，须为整数" : ""), true);
        return;
      }
      values.push(Math.round(value * 1000));
    }
    if (values.length === tuneInputs.length && values[turnBrakeIndex] <= values[turnToleranceIndex]) {
      const input = tuneInputs[turnBrakeIndex];
      input.setAttribute("aria-invalid", "true");
      input.focus();
      notice("转弯制动余量必须大于转弯到位容差", true);
      return;
    }
  }
  busy = true;
  render();
  try {
    loadTuning(await link.request(write ? "SET " + values.join(" ") : tuningReadCommand(), "TUNE"));
    notice(write ? "固件已应用参数，输入框已更新为回读值" : "已读取固件当前参数");
  } catch (error) {
    notice(error.message, true);
  } finally {
    busy = false;
    render();
  }
}

el("connect").addEventListener("click", connect);
el("arm").addEventListener("click", () => void command("ARM", "已提交一键使能请求，等待四轮确认", () => {
  armInfo = null;
}));
el("disarm").addEventListener("click", () => void stop("DISARM"));
el("stop").addEventListener("click", () => void stop());
el("origin").addEventListener("click", () => { window.StartFrameUI.invalidate("已请求普通清零，比赛起点对齐失效。"); void command("POSE 0 0 0", "固件已接收清零请求，坐标以最新里程计为准", () => {
  window.FieldView.invalidateAlignment();
  trace = [];
  goal = null;
  lastSequence = status?.seq ?? null;
}); });
targetYaw.addEventListener("input", render);
el("goto").addEventListener("click", () => {
  let xy = [el("target-x").valueAsNumber, el("target-y").valueAsNumber];
  if (xy.some(value => !Number.isFinite(value) || Math.abs(value * 1000) > coordinateLimit)) {
    notice("请输入范围内的 X 和 Y 目标坐标", true);
    return;
  }
  const hasTargetYaw = targetYaw.value !== "";
  if (targetYaw.validity.badInput || (hasTargetYaw && !targetYaw.validity.valid)) {
    notice("请输入 -360° 至 360° 的目标航向", true);
    targetYaw.focus();
    return;
  }
  let heading = hasTargetYaw ? targetYaw.valueAsNumber : null;
  try {
    const converted = window.StartFrameUI.target(xy[0], xy[1], heading);
    xy = [converted.x, converted.y]; heading = converted.yaw;
    if (xy.some(value => !Number.isFinite(value) || Math.abs(value * 1000) > coordinateLimit)) throw new Error("换算后的里程计目标超出固件范围");
  } catch (error) { notice(error.message, true); return; }
  const payload = xy.map(value => Math.round(value * 1000)).join(" ");
  let text = "GOTO " + payload;
  if (hasTargetYaw) {
    text = "GOTOYAW " + payload + " " + Math.round(heading * 1000);
  } else if (nextTurn.value === "1" || nextTurn.value === "-1") {
    text = "GOTOTURN " + payload + " " + nextTurn.value;
  }
  void command(text, "固件已接收目标，执行结果见动作状态", () => { goal = xy; });
});
el("turn-left").addEventListener("click", () => void command("TURN 1", "固件已接收原地左转请求"));
el("turn-right").addEventListener("click", () => void command("TURN -1", "固件已接收原地右转请求"));
el("tune-read").addEventListener("click", () => void updateParameters(false));
el("tune-form").addEventListener("submit", event => {
  event.preventDefault();
  if (!el("tune-write").disabled) void updateParameters(true);
});
el("clear-trace").addEventListener("click", () => { trace = []; render(); });
el("export-log").addEventListener("click", () => motorLog.download());

for (const button of jogButtons) {
  button.addEventListener("pointerdown", event => {
    if (event.button !== 0) return;
    if (beginJog(button.dataset.jog, event.pointerId)) {
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
    }
  });
  for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
    button.addEventListener(type, event => {
      if (jog?.token === event.pointerId) endJog();
    });
  }
  button.addEventListener("keydown", event => {
    if ([" ", "Enter"].includes(event.key) && !event.repeat) {
      event.preventDefault();
      beginJog(button.dataset.jog, event.code);
    }
  });
}
window.addEventListener("keydown", event => {
  if (event.repeat) return;
  if (event.key === "Escape" && handshake) {
    event.preventDefault();
    void stop();
  } else if (!event.target.closest?.("input,select,textarea,.console-tabs,.start-card,.target-coordinate,#panel-motors,#field-tools,#field-settings,#field-results,#field-map") &&
             arrows[event.key] && beginJog(arrows[event.key], event.code)) {
    event.preventDefault();
  }
});
window.addEventListener("keyup", event => {
  if (jog?.token === event.code) {
    event.preventDefault();
    endJog();
  }
});
window.addEventListener("blur", () => endJog());
document.addEventListener("visibilitychange", async () => {
  if (!handshake || !link.connection || connecting) return;
  if (document.hidden) {
    void stop();
    return;
  }
  connecting = true;
  status = null;
  render();
  try {
    await startHostSession();
    await link.send("PING");
  } catch (error) {
    await link.close("恢复串口会话失败 · " + error.message);
  } finally {
    connecting = false;
    render();
  }
});

function queueMap() {
  if (renderQueued) return;
  renderQueued = true;
  requestAnimationFrame(() => {
    renderQueued = false;
    drawMap();
  });
}

function drawMap() {
  window.FieldView.update({status, trace, goal, connected: handshake});
}

window.StartFrameUI.bind({
  refresh:render,
  zero:()=>command("POSE 0 0 0", "固件已接收归零请求，等待有效里程计确认", ()=>{
    trace=[];goal=null;lastSequence=status?.seq??null;
  })
});
window.AuxMotors.bind({request:(...args)=>link.request(...args),log:text=>motorLog.event(text)});
window.RotationAxis.bind({request:(...args)=>link.request(...args),log:text=>motorLog.event(text)});
window.FaultDiagnostics.bind({request:(...args)=>link.request(...args),saved:snapshot=>{
  motorLog.fault(snapshot);renderMotors(Boolean(status));
  if(status?.mode===4&&status.error===snapshot.error)notice('最近故障：'+window.FaultDiagnostics.sources[snapshot.source]+(snapshot.slot===255?'':' · '+wheelNames[snapshot.slot]+'轮'),true);
}});
window.NavClient.bind({request:(...args)=>link.request(...args),stop:reason=>stop("STOP",reason),log:text=>motorLog.event(text)});
document.addEventListener("nav-client-state",render);

new ResizeObserver(queueMap).observe(el("map"));
setInterval(pulse, 80);
render();
