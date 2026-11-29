"use strict";

const wheelNames = ["左后", "左前", "右前", "右后"];
const noMotorReply = 0xffffffff;
const motorLogLimit = 7200;
const motorLogColumns = [
  "电脑时间UTC", "连接序号", "记录类型", "固件计时ms", "轮位", "CAN地址",
  "底盘模式", "底盘错误码", "位置回包年龄ms", "状态回包年龄ms", "状态位",
  "当前故障位", "历史状态位", "历史故障位", "历史事件位", "当前诊断", "上电以来异常", "操作或事件",
  "故障序号", "故障来源编号", "具体故障原因", "故障前模式", "故障前动作阶段", "相关轮位",
  "采样间隔ms", "允许计数增量约值", "位置基准有效", "前次原始计数", "故障原始计数", "计数增量",
  "位置回包有效", "状态回包有效", "位置反馈序号", "CAN快照有效", "CAN已启动", "CAN故障锁存",
  "CAN发送成功累计", "CAN发送失败累计", "CAN仲裁丢失累计", "CAN总线错误累计", "CAN发送超时累计",
  "CAN中止超时累计", "CAN中止错误累计", "CAN_TSR", "CAN失败TSR", "CAN邮箱", "CAN接收累计",
  "CAN接收溢出累计", "CAN_HAL错误", "CAN_ESR",
  "前次反馈时间ms", "本次反馈时间ms", "本轮反馈间隔ms", "最小累计窗口ms"
];

function decodeMotors(values) {
  const [time, mode, error, positionTimeout, flagsTimeout] = values;
  const uint = (value, max) => Number.isInteger(value) && value >= 0 && value <= max;
  if (values.length !== 5 + wheelNames.length * 8 || !uint(time, noMotorReply) ||
      !uint(mode, 4) || !uint(error, 0x7fffffff) || !positionTimeout ||
      !uint(positionTimeout, noMotorReply) || !uint(flagsTimeout, noMotorReply)) return null;
  const wheels = wheelNames.map((name, index) => {
    const [address, positionAge, flagsAge, flags, faults, latchedFlags, latchedFaults, events] =
      values.slice(5 + index * 8, 13 + index * 8);
    if (![address, flags, faults, latchedFlags, latchedFaults, events].every(value => uint(value, 255)) ||
        ![positionAge, flagsAge].every(value => uint(value, noMotorReply))) return null;
    return { name, address, positionAge, flagsAge, flags, faults, latchedFlags, latchedFaults, events };
  });
  return wheels.every(Boolean) ? { time, mode, error, positionTimeout, flagsTimeout, wheels } : null;
}

function describeMotor(wheel, frame) {
  const observed = (flags, faults) => [
    flags & 4 ? "堵转" : "", flags & 8 ? "堵转保护" : "",
    faults & 1 ? "协议故障" : "", faults & 2 ? "设备故障" : ""
  ].filter(Boolean);
  const positionFresh = wheel.positionAge < frame.positionTimeout;
  const flagsPolled = frame.flagsTimeout > 0;
  const flagsFresh = flagsPolled && wheel.flagsAge < frame.flagsTimeout;
  const current = observed(flagsFresh ? wheel.flags : 0, wheel.faults);
  if (!positionFresh) current.push(wheel.positionAge === noMotorReply ? "未收到位置回包" : "位置回包超时");
  if (flagsPolled && !flagsFresh) current.push(wheel.flagsAge === noMotorReply ? "未收到状态回包" : "状态回包超时");
  if (flagsFresh && frame.mode === 3 && !(wheel.flags & 1)) current.push("意外失能");
  const history = observed(wheel.latchedFlags, wheel.latchedFaults);
  if (wheel.events & 1) history.push("位置回包超时");
  if (wheel.events & 2) history.push(flagsPolled ? "状态回包超时" : "使能确认超时");
  if (wheel.events & 4) history.push("意外失能");
  if (wheel.events & 8) history.push("该地址的查询发送失败");
  let health = "位置反馈正常";
  if (flagsFresh) health = wheel.flags & 1 ? "反馈正常 · 已使能" : "反馈正常 · 未使能";
  return { current, history, health };
}

function hexByte(value) {
  return "0x" + value.toString(16).toUpperCase().padStart(2, "0");
}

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
    const row = Array(motorLogColumns.length).fill("");
    row[0] = new Date().toISOString();
    row[1] = this.session;
    row[2] = "事件";
    row[17] = detail;
    this.append([row]);
  }

  sample(frame) {
    const time = new Date().toISOString();
    const rows = frame.wheels.map(wheel => {
      const { current, history, health } = describeMotor(wheel, frame);
      const age = value => value === noMotorReply ? "" : value;
      return [time, this.session, "电机", frame.time, wheel.name, wheel.address ? hexByte(wheel.address) : "",
        modeNames[frame.mode], frame.error, age(wheel.positionAge), age(wheel.flagsAge),
        wheel.flagsAge === noMotorReply ? "" : hexByte(wheel.flags),
        hexByte(wheel.faults), hexByte(wheel.latchedFlags), hexByte(wheel.latchedFaults), hexByte(wheel.events),
        current.join("、") || health, history.join("、"), ""];
    });
    this.append(rows);
  }

  fault(f) {
    if (!this.session) return;
    const time = new Date().toISOString(), reason = FaultDiagnostics.sources[f.source];
    const hex = value => "0x" + value.toString(16).toUpperCase().padStart(8, "0");
    const rows = f.wheels.map(w => {
      const row = Array(motorLogColumns.length).fill("");
      row[0]=time;row[1]=this.session;row[2]="故障快照";row[3]=f.time;
      row[4]=wheelNames[w.slot];row[5]=w.address?hexByte(w.address):"";row[6]="故障";row[7]=f.error;
      row[8]=w.positionValid?w.positionAge:"";row[9]=w.flagsValid?w.flagsAge:"";row[10]=w.flagsValid?hexByte(w.flags):"";row[11]=hexByte(w.faults);
      row[15]=reason;row[17]="停车前冻结现场";
      const c=f.can;
      const tail=[f.sequence,f.source,reason,modeNames[f.mode],f.phase,f.slot===255?"未指定":wheelNames[f.slot],
        f.source===5?f.dt:"",f.source===5?f.limit:"",Number(f.baseline),f.baseline?w.previous:"",w.positionValid?w.current:"",f.baseline&&w.positionValid?w.delta:"",
        Number(w.positionValid),Number(w.flagsValid),w.positionSequence,Number(f.canValid),
        ...(f.canValid?[c.started,c.faulted,c.txOk,c.txError,c.arbitration,c.busError,c.timeout,c.abortTimeout,c.abortError,hex(c.tsr),hex(c.errorTsr),hex(c.mailbox),c.rx,c.overrun,hex(c.hal),hex(c.esr)]:Array(16).fill("")),
        f.baseline&&w.previousMs!==null?w.previousMs:"",w.positionValid&&w.currentMs!==null?w.currentMs:"",f.baseline&&w.positionValid&&w.sampleDt!==null?w.sampleDt:"",f.minWindow??""];
      row.splice(18,tail.length,...tail);return row;
    });
    this.append(rows);
  }

  append(rows) {
    this.records.push(rows);
    if (this.records.length > motorLogLimit) this.records.shift();
  }

  csv() {
    const lines = [motorLogColumns.map(csvField).join(",")];
    for (const rows of this.records) {
      for (const row of rows) lines.push(Array.from({length:motorLogColumns.length},(_,i)=>csvField(row[i]??"")).join(","));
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
