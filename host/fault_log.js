(function (root) {
  "use strict";

  const sources = [
    "无故障", "CAN 初始化失败", "停车或失能发送失败", "CAN 接收处理失败",
    "轮位缓存读取失败", "里程计轮位计数跳变", "轮位反馈超时", "电机报告故障",
    "使能时里程计无效", "使能状态确认超时", "使能时电机报告故障",
    "使能命令发送失败", "执行请求时底盘状态无效", "运动中里程计失效",
    "整组轮速发送失败", "轮位查询发送失败", "停车零速发送失败"
  ];

  function info(values) {
    const version = values[0];
    const length = [0, 12, 13, 6][version];
    const [sequence, time, source, error] = values.slice(1, 5);
    const slot = values[version === 3 ? 5 : 7];
    if (!length || values.length !== length ||
        !values.every(value => Number.isInteger(value) && value >= 0 && value <= 0xffffffff) ||
        sequence > 999999999 || source >= sources.length ||
        (slot !== 255 && slot > 3) || (sequence && (!source || !error))) {
      throw new Error("故障摘要无效");
    }
    return { sequence, time, source, error, slot };
  }

  if (typeof module === "object" && module.exports) {
    module.exports = { sources, info };
    return;
  }

  const summary = document.getElementById("fault-summary");
  const badge = document.getElementById("fault-state");
  let onFault;
  let latest = null;

  function show(live) {
    badge.textContent = !live ? "未连接" : latest?.sequence ? "已保存 #" + latest.sequence :
      latest ? "无故障记录" : "等待故障信息";
    if (latest?.sequence) {
      const wheel = latest.slot === 255 ? "轮位未指定" : wheelNames[latest.slot] + "轮";
      summary.textContent = (live ? "" : "离线缓存 · ") + sources[latest.source] + " · " + wheel +
        " · 错误 " + latest.error + " · 固件 " + latest.time + " ms";
    } else {
      summary.textContent = latest ? "MCU 尚未记录故障。" : "连接配套固件后读取最近故障。";
    }
  }

  root.FaultDiagnostics = {
    sources,
    bind(callback) { onFault = callback; },
    disconnect() { show(false); },
    reset() {
      latest = null;
      show(true);
    },
    receive(values) {
      let next;
      try {
        next = info(values);
      } catch (error) {
        summary.textContent = error.message;
        return;
      }
      const changed = next.sequence !== latest?.sequence;
      latest = next;
      show(true);
      if (changed && next.sequence) onFault(next);
    }
  };
})(typeof window === "object" ? window : globalThis);
