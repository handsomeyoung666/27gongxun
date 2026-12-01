"use strict";

const wheelNames = ["左后", "左前", "右前", "右后"];
const motorLogLimit = 7200;
const motorLogColumns = [
  "电脑时间UTC", "连接序号", "记录类型", "操作或事件",
  "故障序号", "固件计时ms", "故障来源编号", "具体故障原因", "底盘错误码", "轮位"
];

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
