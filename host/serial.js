"use strict";

function crc16(body) {
  let crc = 0xffff;
  for (let i = 0; i < body.length; i++) {
    crc ^= body.charCodeAt(i) << 8;
    for (let bit = 0; bit < 8; bit++) {
      crc = ((crc << 1) ^ (crc & 0x8000 ? 0x1021 : 0)) & 0xffff;
    }
  }
  return crc;
}

function encodeFrame(id, command) {
  const body = String(id) + " " + command;
  const check = crc16(body).toString(16).toUpperCase().padStart(4, "0");
  return new TextEncoder().encode("@" + body + "*" + check + "\n");
}

class FrameReader {
  constructor(onFrame, onJsonLine) {
    this.onFrame = onFrame;
    this.onJsonLine = onJsonLine;
    this.buffer = null;
    this.json = false;
  }

  push(bytes) {
    for (const byte of bytes) {
      if (byte === 64) {
        this.buffer = "";
        this.json = false;
      } else if (this.buffer === null) {
        if (byte === 123 && this.onJsonLine) {
          this.buffer = "{";
          this.json = true;
        }
      } else if (byte === 10) {
        this.finish();
      } else if (((byte >= 32 && byte <= 126) || (this.json && byte === 13)) &&
                 this.buffer.length < (this.json ? 320 : 255)) {
        this.buffer += String.fromCharCode(byte);
      } else {
        this.buffer = null;
      }
    }
  }

  finish() {
    const raw = this.buffer;
    this.buffer = null;
    if (this.json) {
      this.onJsonLine(raw.trimEnd());
      return;
    }
    const match = /^([0-9]{1,9}) ([A-Z]+)((?: -?\d{1,10})*)\*([0-9A-F]{4})$/.exec(raw);
    if (match && crc16(raw.slice(0, -5)) === parseInt(match[4], 16)) {
      const values = match[3] ? match[3].trim().split(" ").map(Number) : [];
      this.onFrame(Number(match[1]), match[2], values);
    }
  }
}

const errorLabels = {
  1: "设备通用错误", 2: "设备通信超时", 3: "参数超出范围或格式错误",
  4: "设备内存不足", 5: "设备资源不足", 6: "固件不支持此命令",
  7: "固件尚未就绪或会话已过期", 8: "设备已初始化", 9: "底盘忙或当前状态不允许此操作",
  10: "底盘执行失败，具体原因见最近底盘故障"
};

function deviceError(code) {
  return (errorLabels[code] || "设备错误") + "（" + code + "）";
}

class SerialLink {
  constructor(onMessage, onClose, onJsonLine) {
    this.onMessage = onMessage;
    this.onClose = onClose;
    this.onJsonLine = onJsonLine;
    this.connection = null;
    this.closing = null;
    this.nextId = 1;
  }

  async open() {
    if (this.connection || this.closing) throw new Error("串口正在使用");
    if (!navigator.serial) throw new Error("请用桌面 Chrome 或 Edge 通过本地启动地址打开");
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200, dataBits: 8, stopBits: 1, parity: "none", flowControl: "none" });
    const connection = {
      port, reader: port.readable.getReader(), writer: port.writable.getWriter(),
      requests: new Map(), writing: Promise.resolve(), backlog: 0
    };
    this.connection = connection;
    const parser = new FrameReader((id, verb, data) => {
      if (this.connection !== connection) return;
      const request = connection.requests.get(id);
      if (!request) {
        if (id === 0) this.onMessage(verb, data);
        return;
      }
      connection.requests.delete(id);
      clearTimeout(request.timeout);
      if (verb === "ERR" && data.length === 1) {
        const error = new Error(deviceError(data[0]));
        error.deviceCode = data[0];
        request.reject(error);
      }
      else if (verb === request.expected) request.resolve(data);
      else request.reject(new Error("固件回复格式不匹配"));
    }, this.onJsonLine && (line => {
      if (this.connection === connection) this.onJsonLine(line);
    }));
    connection.reading = this.read(connection, parser);
    return connection;
  }

  async read(connection, parser) {
    let reason = "串口已断开";
    try {
      while (this.connection === connection) {
        const { value, done } = await connection.reader.read();
        if (done) break;
        parser.push(value);
      }
    } catch (error) {
      reason = "串口读取失败 · " + error.message;
    } finally {
      connection.reader.releaseLock();
      if (this.connection === connection) {
        queueMicrotask(() => { if (this.connection === connection) void this.close(reason); });
      }
    }
  }

  send(command, id = 0) {
    const connection = this.connection;
    if (!connection) return Promise.reject(new Error("串口未连接"));
    if (connection.backlog >= 6) return Promise.reject(new Error("串口发送队列已满"));
    connection.backlog++;
    const next = connection.writing.then(async () => {
      if (this.connection !== connection) throw new Error("串口已断开");
      await connection.writer.write(encodeFrame(id, command));
    });
    connection.writing = next.catch(() => {});
    return next.finally(() => { connection.backlog--; });
  }

  request(command, expected = "OK") {
    const connection = this.connection;
    if (!connection) return Promise.reject(new Error("串口未连接"));
    const id = this.nextId;
    this.nextId = id === 999999999 ? 1 : id + 1;
    return new Promise((resolve, reject) => {
      const fail = error => {
        const entry = connection.requests.get(id);
        if (!entry) return;
        clearTimeout(entry.timeout);
        connection.requests.delete(id);
        reject(error);
      };
      const timeout = setTimeout(() => fail(new Error("等待固件回复超时")), 750);
      connection.requests.set(id, { expected, resolve, reject, timeout });
      this.send(command, id).catch(fail);
    });
  }

  close(reason = "已断开串口") {
    const connection = this.connection;
    if (!connection) return this.closing || Promise.resolve();
    this.connection = null;
    for (const request of connection.requests.values()) {
      clearTimeout(request.timeout);
      request.reject(new Error(reason));
    }
    connection.requests.clear();
    this.onClose(reason);
    this.closing = (async () => {
      await Promise.allSettled([connection.reader.cancel(), connection.writer.abort()]);
      await connection.reading;
      connection.writer.releaseLock();
      await connection.port.close().catch(() => {});
    })().finally(() => { this.closing = null; });
    return this.closing;
  }
}
