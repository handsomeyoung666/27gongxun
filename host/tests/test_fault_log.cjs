const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const root = path.resolve(__dirname, "..");
const FaultDiagnostics = require(path.join(root, "fault_log.js"));

const fault = FaultDiagnostics.info([3, 1, 0xffffffff, 6, 2, 2]);
assert.deepEqual(fault, { sequence: 1, time: 0xffffffff, source: 6, error: 2, slot: 2 });
assert.deepEqual(FaultDiagnostics.info([1, 1, 0xffffffff, 6, 2, 3, 2, 2, 1, 20, 0, 0]), fault);
assert.deepEqual(FaultDiagnostics.info([2, 1, 0xffffffff, 6, 2, 3, 2, 2, 1, 20, 0, 0, 20]), fault);
for (const invalid of [
  [3, 1, 20, 6, 2], [3, 1, 20, 6, 2, 4], [3, 1, 20, 99, 2, 2],
  [3, 1, 20, 6, 0, 2], [3, 1, -1, 6, 2, 2]
]) assert.throws(() => FaultDiagnostics.info(invalid));

const context = vm.createContext({ FaultDiagnostics, fault });
vm.runInContext(fs.readFileSync(path.join(root, "motor_log.js"), "utf8"), context);
const csv = vm.runInContext('const log = new MotorLog(); log.open(); log.fault(fault); log.event("test event"); log.csv()', context);
const rows = csv.trim().split("\r\n").map(row => row.split(",").map(value => value.slice(1, -1)));
assert.equal(rows.length, 4);
for (const row of rows) assert.equal(row.length, 10);
assert.deepEqual(rows[2].slice(2), ["故障摘要", "", "1", "4294967295", "6", "轮位反馈超时", "2", "右前"]);
assert.equal(rows[3][3], "test event");
console.log("PASS compact fault summary, legacy summary compatibility, validation and CSV.");
