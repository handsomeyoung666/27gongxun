"use strict";

const wheelNames = ["左后", "左前", "右前", "右后"];
const motorLogLimit = 7200;
const motorLogColumns = [
  "电脑时间UTC", "连接序号", "记录类型", "操作或事件",
  "故障序号", "固件计时ms", "故障来源编号", "具体故障原因", "底盘错误码", "轮位"
];
const rotationLogReasons = new Map([
  ["none", ""], ["feedback", "编码器回包异常"], ["motor_fault", "电机报告故障"],
  ["mode_mismatch", "电机回包模式异常"], ["position_timeout", "回转超时，未确认到位"]
]);

function csvField(value) {
  // Excel 会把带公式前缀的文本当作公式
  const field = typeof value === "string" && /^[=+\-@\t\r\n]/.test(value) ? "'" + value : String(value);
  return '"' + field.replaceAll('"', '""') + '"';
}

class MotorLog {
  constructor() {
    this.records = [];
    this.session = 0;
  }

  open() {
    this.session++;
    this.event("串口协议已连接");
  }

  event(detail) {
    if (!this.session) return;
    this.append([new Date().toISOString(), this.session, "事件", detail]);
  }

  fault(fault) {
    if (!this.session) return;
    this.append([
      new Date().toISOString(), this.session, "故障摘要", "",
      fault.sequence, fault.time, fault.source, FaultDiagnostics.sources[fault.source],
      fault.error, fault.slot === 255 ? "未指定" : wheelNames[fault.slot]
    ]);
  }

  rotation(line) {
    if (!this.session) return false;
    let sample;
    try { sample = JSON.parse(line); } catch { return false; }
    if (sample?.type !== "m8010" || !Number.isInteger(sample.ms) || sample.ms < 0 || sample.ms > 0xffffffff ||
        !Number.isInteger(sample.id) || sample.id < 0 || sample.id > 14 ||
        !Number.isInteger(sample.err) || sample.err < 0 ||
        !["off", "ready", "moving", "holding", "stopping", "fault"].includes(sample.phase) ||
        !rotationLogReasons.has(sample.reason)) return false;

    const fault = sample.phase === "fault" || (sample.err !== 0 && ["off", "stopping"].includes(sample.phase));
    this.append([
      new Date().toISOString(), this.session, fault ? "R轴故障" : "R轴采样", line,
      "", sample.ms, "", rotationLogReasons.get(sample.reason)
    ]);
    return true;
  }

  append(row) {
    this.records.push(row);
    if (this.records.length > motorLogLimit) this.records.shift();
  }

  csv() {
    const lines = [motorLogColumns.map(csvField).join(",")];
    for (const row of this.records) {
      lines.push(motorLogColumns.map((_, i) => csvField(row[i] ?? "")).join(","));
    }
    return "\uFEFF" + lines.join("\r\n") + "\r\n";
  }

  download() {
    if (!this.records.length) return;
    const url = URL.createObjectURL(new Blob([this.csv()], { type: "text/csv;charset=utf-8" }));
    const link = document.createElement("a");
    link.href = url;
    link.download = "27gongxun-motor-log-" + new Date().toISOString().replaceAll(":", "-") + ".csv";
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 60000);
  }
}
