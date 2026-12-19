#include <Arduino.h>
#include <ArduinoJson.h>
#include <HX_30HM.h>
#include <HX_30HM_Def.h>

// Servo bus pins. Not GPIO12 for RX: it is a strapping pin (MTDI) and the BusLinker TX idling high at reset
// selects 1.8 V flash -> boot loop. 14/27 are the robot board pins (same as robot_slave), so the bench tool runs on it.
#define RXD1 14
#define TXD1 27

const int MAX_SERVOS = 16;
const size_t INPUT_LINE_MAX = 512;

SerialServo servo(Serial1, 1000000, TXD1, RXD1);

char line[INPUT_LINE_MAX];
size_t lineLen = 0;
void sendJson(JsonDocument &doc) {
  serializeJson(doc, Serial);
  Serial.println();
}

void sendErr(const char *msg) {
  JsonDocument out; 
  out["type"] = "err";
  out["msg"] = msg;
  sendJson(out);
}

// Same 7-byte block as the library's write_pos_ex (registers 41..47: acc, goal pos, time, speed), but with
// the speed actually sent: the library's write_pos_ex puts the position into the speed bytes
// (HX_30HM.cpp:460), so any speed passed to it is ignored.
uint16_t signMag(int16_t v, uint8_t bit) {   // the library's MASK_HOST: magnitude plus a sign bit
  return v < 0 ? (uint16_t)(-v) | (1U << bit) : (uint16_t)v;
}

ServoStatus_t posEx(uint8_t id, uint8_t acc, int16_t speed, int16_t pos) {
  if (acc > 254) acc = 254;
  speed = constrain(speed, -3400, 3400);
  pos = constrain(pos, -30719, 30719);
  uint16_t p = signMag(pos, 15), s = signMag(speed, 15);
  uint8_t d[7] = {acc,
                  (uint8_t)(p & 0xFF), (uint8_t)(p >> 8),
                  0, 0,                                     // time = 0: move at the given speed
                  (uint8_t)(s & 0xFF), (uint8_t)(s >> 8)};
  return servo.general_write(id, REG_ACC, d, sizeof(d));
}

// "acc" / "speed" may be one number for every servo or an array with one value per servo
int16_t valueAt(JsonVariantConst v, size_t i, int16_t fallback) {
  if (v.is<JsonArrayConst>()) {
    JsonArrayConst a = v.as<JsonArrayConst>();
    return i < a.size() ? a[i].as<int16_t>() : fallback;
  }
  return v.isNull() ? fallback : v.as<int16_t>();
}

// --- stall watch: a move with "stall":[load, ms, steps] is read in turn until each servo gets to its goal. No
// `steps` closer for `ms`: |load| >= `load` = torque cut, otherwise only reported. Sends
// {"type":"stall","id":..,"pos":..,"goal":..,"load":..,"cut":0/1}. --- //
const int16_t WATCH_DONE_STEPS = 20;          // this close to the goal = arrived
const unsigned long WATCH_READ_MS = 15;       // one servo read per this, round robin
struct Watch {
  bool on;
  uint8_t id;
  int16_t goal, best;                         // best = closest it has got, -1 = not read yet
  int16_t load, steps;
  uint16_t ms;
  unsigned long progressAt;
};
Watch watches[MAX_SERVOS];

void watchStop(uint8_t id) {
  for (Watch &w : watches) if (w.on && w.id == id) w.on = false;
}

void watchStart(uint8_t id, int16_t goal, JsonArrayConst stall) {
  watchStop(id);
  if (stall.isNull() || stall.size() != 3 || stall[1].as<uint16_t>() == 0) return;
  for (Watch &w : watches) {
    if (w.on) continue;
    w = {true, id, goal, -1, stall[0].as<int16_t>(), stall[2].as<int16_t>(), stall[1].as<uint16_t>(), millis()};
    return;
  }
}

void watchPoll() {
  static unsigned long lastRead = 0;
  static size_t next = 0;
  if (millis() - lastRead < WATCH_READ_MS) return;
  Watch *w = nullptr;
  for (size_t k = 0; k < MAX_SERVOS; k++) {
    size_t i = (next + k) % MAX_SERVOS;
    if (watches[i].on) { w = &watches[i]; next = i + 1; break; }
  }
  if (!w) return;
  lastRead = millis();

  uint8_t r[6];   // 56-57 position, 58-59 speed, 60-61 load
  ServoStatus_t st = servo.general_read(w->id, 56, r, sizeof(r));
  if (st.error_bits.bit_rx || st.error_bits.bit_tx) return;
  unsigned long now = millis();
  uint16_t rawPos = r[0] | (r[1] << 8), rawLoad = r[4] | (r[5] << 8);
  int16_t pos = (rawPos & 0x8000) ? -(int16_t)(rawPos & 0x7FFF) : (int16_t)rawPos;          // sign in bit 15
  int16_t load = (rawLoad & 0x400) ? -(int16_t)(rawLoad & 0x3FF) : (int16_t)(rawLoad & 0x3FF);   // sign in bit 10
  int16_t dist = abs(w->goal - pos);

  if (dist <= WATCH_DONE_STEPS) { w->on = false; return; }
  if (w->best < 0 || dist <= w->best - w->steps) {
    w->best = dist;
    w->progressAt = now;
    return;
  }
  if (now - w->progressAt < w->ms) return;

  w->on = false;
  bool cut = abs(load) >= w->load;
  if (cut) servo.disable_torque(w->id);
  JsonDocument out;
  out["type"] = "stall";
  out["id"] = w->id;
  out["pos"] = pos;
  out["goal"] = w->goal;
  out["load"] = load;
  out["cut"] = cut ? 1 : 0;
  sendJson(out);
}

void handleMove(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  JsonArray pos = doc["pos"];
  if (ids.isNull() || pos.isNull() || ids.size() != pos.size() || ids.size() > MAX_SERVOS) {
    sendErr("move needs ids and pos arrays of the same length (max 16)");
    return;
  }

  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    int16_t p = pos[i].as<int16_t>();
    uint8_t acc = (uint8_t)valueAt(doc["acc"].as<JsonVariantConst>(), i, 3);
    int16_t speed = valueAt(doc["speed"].as<JsonVariantConst>(), i, 1000);
    servo.enable_torque(id);
    posEx(id, acc, speed, p);
    watchStart(id, p, doc["stall"].as<JsonArrayConst>());
    delay(20);
  }

  JsonDocument out;
  out["type"] = "ack";
  out["cmd"] = "move";
  out["n"] = ids.size();
  sendJson(out);
}

void handleRead(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  if (ids.isNull() || ids.size() > MAX_SERVOS) {
    sendErr("read needs an ids array (max 16)");
    return;
  }

  // read everything first so the library's debug lines don't land in the middle of the JSON reply
  int16_t vals[MAX_SERVOS];
  bool ok[MAX_SERVOS];
  for (size_t i = 0; i < ids.size(); i++) {
    int16_t p = 0;
    ServoStatus_t s = servo.read_pos(ids[i].as<uint8_t>(), &p);
    vals[i] = p;
    ok[i] = !s.error_bits.bit_rx;
    delay(10);
  }

  JsonDocument out;
  out["type"] = "pos";
  JsonArray oIds = out["ids"].to<JsonArray>();
  JsonArray oPos = out["pos"].to<JsonArray>();
  JsonArray oOk = out["ok"].to<JsonArray>();
  for (size_t i = 0; i < ids.size(); i++) {
    oIds.add(ids[i].as<uint8_t>());
    oPos.add(vals[i]);
    oOk.add(ok[i] ? 1 : 0);
  }
  sendJson(out);
}

// --- position offsets: keep them at 0 so positions are the servo's raw values --- //
// The offset is a stored setting that survives power cycles. Earlier sessions zeroed the arm by writing
// offsets; clearing them back to 0 makes every reading the raw encoder value, the same in every session.

void writeReg(uint8_t id, uint8_t addr, uint8_t value) {
  servo.general_write(id, addr, &value, 1);
  delay(20);
}

// Stored registers are write-protected until 0x37 is set to 0 (Hiwonder SDK table); relock afterwards
void writeOffset(uint8_t id, int16_t offset) {
  writeReg(id, 0x37, 0);
  servo.write_pos_offset(id, offset);
  delay(20);
  writeReg(id, 0x37, 1);
  delay(50);
}

// {"cmd":"clear_offsets","ids":[...]}  ->  {"type":"offsets","ids":[...],"was":[...],"now":[...],"ok":[...]}
// Only writes when the offset is not already 0, so running it every session does not rewrite the setting.
void handleClearOffsets(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  if (ids.isNull() || ids.size() > MAX_SERVOS) {
    sendErr("clear_offsets needs an ids array (max 16)");
    return;
  }

  // do all the bus traffic first so the library's debug lines don't land in the middle of the JSON reply
  int16_t was[MAX_SERVOS], now[MAX_SERVOS];
  bool ok[MAX_SERVOS];
  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    was[i] = 0;
    now[i] = 0;
    ServoStatus_t s = servo.read_pos_offset(id, &was[i]);
    ok[i] = !s.error_bits.bit_rx;
    if (!ok[i]) continue;               // no reply: leave it alone
    if (was[i] != 0) writeOffset(id, 0);
    s = servo.read_pos_offset(id, &now[i]);
    ok[i] = !s.error_bits.bit_rx && now[i] == 0;
  }

  JsonDocument out;
  out["type"] = "offsets";
  JsonArray oIds = out["ids"].to<JsonArray>();
  JsonArray oWas = out["was"].to<JsonArray>();
  JsonArray oNow = out["now"].to<JsonArray>();
  JsonArray oOk = out["ok"].to<JsonArray>();
  for (size_t i = 0; i < ids.size(); i++) {
    oIds.add(ids[i].as<uint8_t>());
    oWas.add(was[i]);
    oNow.add(now[i]);
    oOk.add(ok[i] ? 1 : 0);
  }
  sendJson(out);
}

// --- zeroing: set the offset so the pose each servo is in right now reads `target` (0 by default) --- //
// {"cmd":"zero","ids":[...],"target":[...]}  (target optional: one number or one per servo)
//   -> {"type":"zero","ids":[...],"pos":[...],"offset":[...],"result":[...]}
// The offset is a stored setting, so the new numbering stays the same in later sessions.
// Assumes the servo reports (raw position - offset). That sign is not confirmed, so the result is checked
// and the opposite sign is tried if needed; if neither works the original offset is put back.
const int16_t ZERO_TOLERANCE = 10;   // steps from the target that count as done (4096 steps per turn)
// uint8_t, not an enum: Arduino prototypes go above enums.
// ZERO_TURN = the offset is right, but the servo's turn counter puts the reading a whole turn (or more) off the
// target, e.g. 4096 instead of 0. The offset can't fix that (it only holds -2047..2047); a power-cycle should,
// if the counter resets at power-up (likely, not confirmed).
const uint8_t ZERO_NO_REPLY = 0, ZERO_DONE = 1, ZERO_ALREADY = 2, ZERO_FAILED = 3, ZERO_TURN = 4;

// write_pos_offset only accepts -2047..2047, so wrap across a full turn (e.g. 3000 -> -1096)
int16_t wrapOffset(int32_t v) {
  while (v > 2047)  v -= 4096;
  while (v < -2047) v += 4096;
  return (int16_t)v;
}

// Exactly at the target (within tolerance), with no full turns in between
bool nearTarget(int16_t pos, int16_t target) {
  return abs((int32_t)pos - target) <= ZERO_TOLERANCE;
}

// At the target plus or minus one or more whole turns (e.g. 4096 or -4096 when the target is 0)
bool nearTurn(int16_t pos, int16_t target) {
  int32_t diff = (int32_t)pos - target;
  int32_t turns = (diff + (diff >= 0 ? 2048 : -2048)) / 4096;   // nearest whole number of turns
  if (turns == 0) return false;
  return abs(diff - turns * 4096) <= ZERO_TOLERANCE;
}

const char *zeroResultName(uint8_t r) {
  switch (r) {
    case ZERO_DONE:    return "zeroed";
    case ZERO_ALREADY: return "already there";
    case ZERO_FAILED:  return "failed, offset restored";
    case ZERO_TURN:    return "full turn off";
    default:           return "no reply";
  }
}

uint8_t zeroServo(uint8_t id, int16_t target, int16_t &after, int16_t &offsetNow) {
  int16_t oldOffset = 0, pos = 0;
  after = 0;
  offsetNow = 0;

  ServoStatus_t s = servo.read_pos_offset(id, &oldOffset);
  if (s.error_bits.bit_rx) return ZERO_NO_REPLY;
  offsetNow = oldOffset;
  s = servo.read_pos(id, &pos);
  if (s.error_bits.bit_rx) return ZERO_NO_REPLY;
  after = pos;
  if (nearTarget(pos, target)) return ZERO_ALREADY;
  if (nearTurn(pos, target)) return ZERO_TURN;   // offset already right; only the turn counter is off

  int32_t shift = (int32_t)pos - target;
  int16_t tries[2] = {wrapOffset(oldOffset + shift), wrapOffset(oldOffset - shift)};   // both sign conventions
  for (uint8_t t = 0; t < 2; t++) {
    writeOffset(id, tries[t]);
    s = servo.read_pos(id, &after);
    if (s.error_bits.bit_rx) continue;
    if (nearTarget(after, target)) {
      offsetNow = tries[t];
      return ZERO_DONE;
    }
    if (nearTurn(after, target)) {   // right offset, a whole turn off: keep it, a power-cycle should finish it
      offsetNow = tries[t];
      return ZERO_TURN;
    }
  }

  writeOffset(id, oldOffset);   // neither worked: put the original back
  offsetNow = oldOffset;
  return ZERO_FAILED;
}

void handleZero(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  if (ids.isNull() || ids.size() > MAX_SERVOS) {
    sendErr("zero needs an ids array (max 16)");
    return;
  }

  // do all the bus traffic first so the library's debug lines don't land in the middle of the JSON reply
  uint8_t res[MAX_SERVOS];
  int16_t after[MAX_SERVOS], offs[MAX_SERVOS];
  for (size_t i = 0; i < ids.size(); i++) {
    int16_t target = valueAt(doc["target"].as<JsonVariantConst>(), i, 0);
    res[i] = zeroServo(ids[i].as<uint8_t>(), target, after[i], offs[i]);
  }

  JsonDocument out;
  out["type"] = "zero";
  JsonArray oIds = out["ids"].to<JsonArray>();
  JsonArray oPos = out["pos"].to<JsonArray>();
  JsonArray oOff = out["offset"].to<JsonArray>();
  JsonArray oRes = out["result"].to<JsonArray>();
  for (size_t i = 0; i < ids.size(); i++) {
    oIds.add(ids[i].as<uint8_t>());
    oPos.add(after[i]);
    oOff.add(offs[i]);
    oRes.add(zeroResultName(res[i]));
  }
  sendJson(out);
}

// --- built-in calibration: the servo's own "this pose is the middle" command --- //
// {"cmd":"cali","ids":[...]}  ->  same reply as zero: {"type":"zero","ids","pos","offset","result"}
// Writes 128 to the torque register (the library's cali_pos). On Feetech-style servos this sets the current
// pose as the middle (2048) and clears the turn counter, which the offset can't do. Not confirmed on the
// HX-30HM, so the position and offset are read back and reported.
void handleCali(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  if (ids.isNull() || ids.size() > MAX_SERVOS) {
    sendErr("cali needs an ids array (max 16)");
    return;
  }

  // do all the bus traffic first so the library's debug lines don't land in the middle of the JSON reply
  int16_t pos[MAX_SERVOS], offs[MAX_SERVOS];
  bool ok[MAX_SERVOS];
  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    pos[i] = 0;
    offs[i] = 0;
    writeReg(id, 0x37, 0);   // unlock: the calibration writes the stored offset
    servo.cali_pos(id);
    delay(100);
    writeReg(id, 0x37, 1);
    delay(50);
    ServoStatus_t s = servo.read_pos(id, &pos[i]);
    ok[i] = !s.error_bits.bit_rx;
    s = servo.read_pos_offset(id, &offs[i]);
    ok[i] = ok[i] && !s.error_bits.bit_rx;
  }

  JsonDocument out;
  out["type"] = "zero";
  JsonArray oIds = out["ids"].to<JsonArray>();
  JsonArray oPos = out["pos"].to<JsonArray>();
  JsonArray oOff = out["offset"].to<JsonArray>();
  JsonArray oRes = out["result"].to<JsonArray>();
  for (size_t i = 0; i < ids.size(); i++) {
    oIds.add(ids[i].as<uint8_t>());
    oPos.add(pos[i]);
    oOff.add(offs[i]);
    oRes.add(ok[i] ? "calibrated" : "no reply");
  }
  sendJson(out);
}

// Read-only register dump, for diagnosing settings such as the angle limits:
// {"cmd":"regs","ids":[...],"addr":9,"len":4}
//   -> {"type":"regs","addr":9,"len":4,"ids":[...],"data":[[b0,b1,b2,b3],...],"ok":[1,...]}
// Raw bytes are sent back; the PC decodes them. Nothing is written.
const uint8_t REGS_MAX_LEN = 16;

void handleRegs(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  uint8_t addr = doc["addr"] | 0;
  uint8_t len = doc["len"] | 1;
  if (ids.isNull() || ids.size() > MAX_SERVOS || len == 0 || len > REGS_MAX_LEN) {
    sendErr("regs needs an ids array (max 16) and len 1-16");
    return;
  }

  // read everything first so the library's debug lines don't land in the middle of the JSON reply
  uint8_t data[MAX_SERVOS][REGS_MAX_LEN];
  bool ok[MAX_SERVOS];
  for (size_t i = 0; i < ids.size(); i++) {
    memset(data[i], 0, len);
    ServoStatus_t s = servo.general_read(ids[i].as<uint8_t>(), addr, data[i], len);
    ok[i] = !s.error_bits.bit_rx && !s.error_bits.bit_tx;
    delay(10);
  }

  JsonDocument out;
  out["type"] = "regs";
  out["addr"] = addr;
  out["len"] = len;
  JsonArray oIds = out["ids"].to<JsonArray>();
  JsonArray oData = out["data"].to<JsonArray>();
  JsonArray oOk = out["ok"].to<JsonArray>();
  for (size_t i = 0; i < ids.size(); i++) {
    oIds.add(ids[i].as<uint8_t>());
    JsonArray row = oData.add<JsonArray>();
    for (uint8_t b = 0; b < len; b++) row.add(data[i][b]);
    oOk.add(ok[i] ? 1 : 0);
  }
  sendJson(out);
}

// --- angle limits (registers 9-12: min L/H, max L/H): the servo clamps every goal into this range --- //
// {"cmd":"set_limits","ids":[...],"data":[[minL,minH,maxL,maxH],...]}  ->  the same reply as regs addr 9 len 4,
// read back after writing. Takes raw bytes so the PC can put back exactly what it saved (arm_control.py keeps a
// backup). Only ever writes registers 9-12.
// TEMPORARY: 9-12 are not in the HX-30HM register list (V3.7); they behave like Feetech's min/max angle. The
// register list says that with the lock flag (0x37) at 1, NVS writes are not kept after power-off, so the lock is
// set to 1 first (its power-up default may be 0) and never cleared here. A servo power-cycle puts the old limits back.
const uint8_t REG_ANGLE_LIMITS = 9;

void handleSetLimits(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  JsonArray data = doc["data"];
  bool good = !ids.isNull() && !data.isNull() && ids.size() <= MAX_SERVOS && data.size() == ids.size();
  for (size_t i = 0; good && i < data.size(); i++) good = data[i].as<JsonArray>().size() == 4;
  if (!good) {
    sendErr("set_limits needs ids (max 16) and one [minL,minH,maxL,maxH] row per id");
    return;
  }

  // "persist":1 unlocks first so the limits are kept after power-off (for a servo that only reads its limits at
  // power-up). Default 0 = temporary.
  bool persist = (doc["persist"] | 0) != 0;
  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    JsonArray row = data[i];
    uint8_t b[4];
    for (uint8_t j = 0; j < 4; j++) b[j] = row[j].as<uint8_t>();
    writeReg(id, 0x37, persist ? 0 : 1);   // 1 = locked: applies now, not kept after power-off
    servo.general_write(id, REG_ANGLE_LIMITS, b, 4);
    delay(50);
    if (persist) writeReg(id, 0x37, 1);
  }

  // read back with the regs command so the PC sees what the servos now hold
  JsonDocument r;
  r["addr"] = REG_ANGLE_LIMITS;
  r["len"] = 4;
  JsonArray rIds = r["ids"].to<JsonArray>();
  for (size_t i = 0; i < ids.size(); i++) rIds.add(ids[i].as<uint8_t>());
  handleRegs(r);
}

// --- velocity mode (register 33: 0 = position, 1 = constant speed with the speed at 46, sign in bit 15) --- //
// {"cmd":"set_mode","ids":[...],"mode":0|1}  ->  the same reply as regs addr 33 len 1, read back after writing.
// The mode is a stored (NVS) setting and locked writes to those don't take effect, so this is a saved write:
// unlock, write, lock. It stays after power-off until set back to 0.
const uint8_t REG_MODE_SELECT = 33;

void handleSetMode(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  int mode = doc["mode"] | -1;
  if (ids.isNull() || ids.size() > MAX_SERVOS || mode < 0 || mode > 1) {
    sendErr("set_mode needs ids (max 16) and mode 0 or 1");
    return;
  }
  // torque off while the mode changes (the servo may refuse a mode change while it is driving), then back on:
  // the PC sets speed 0 before entering velocity mode and the goal to the current position before leaving it
  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    writeReg(id, REG_TORQUE_ENABLE, 0);
    writeReg(id, 0x37, 0);
    writeReg(id, REG_MODE_SELECT, (uint8_t)mode);
    writeReg(id, 0x37, 1);
    writeReg(id, REG_TORQUE_ENABLE, 1);
  }
  JsonDocument r;
  r["addr"] = REG_MODE_SELECT;
  r["len"] = 1;
  JsonArray rIds = r["ids"].to<JsonArray>();
  for (size_t i = 0; i < ids.size(); i++) rIds.add(ids[i].as<uint8_t>());
  handleRegs(r);
}

// {"cmd":"spin","ids":[...],"speed":[...],"acc":[...]}  ->  acc at 41 and speed at 46 for each servo (velocity
// mode only; in position mode 46 is just the move speed). speed -3400..3400, 0 = stop. Torque is switched on first.
void handleSpin(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  if (ids.isNull() || ids.size() > MAX_SERVOS) {
    sendErr("spin needs an ids array (max 16)");
    return;
  }
  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    uint8_t acc = (uint8_t)constrain(valueAt(doc["acc"].as<JsonVariantConst>(), i, 3), 0, 254);
    int16_t speed = constrain(valueAt(doc["speed"].as<JsonVariantConst>(), i, 0), -3400, 3400);
    uint16_t s = signMag(speed, 15);
    uint8_t sb[2] = {(uint8_t)(s & 0xFF), (uint8_t)(s >> 8)};
    servo.enable_torque(id);
    servo.general_write(id, REG_ACC, &acc, 1);
    servo.general_write(id, REG_GOAL_SPEED_L, sb, 2);
  }
  JsonDocument out;
  out["type"] = "ack";
  out["cmd"] = "spin";
  sendJson(out);
}

// {"cmd":"move_simple","ids":[...],"pos":[...]}  -> the library's write_pos (2 bytes at register 42 only),
// for comparing with move (posEx, 7 bytes at 41). Speed/acc stay whatever the servo last had.
void handleMoveSimple(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  JsonArray pos = doc["pos"];
  if (ids.isNull() || pos.isNull() || ids.size() != pos.size() || ids.size() > MAX_SERVOS) {
    sendErr("move_simple needs ids and pos arrays of the same length (max 16)");
    return;
  }
  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    servo.enable_torque(id);
    delay(20);
    servo.write_pos(id, pos[i].as<int16_t>());
    delay(20);
  }
  JsonDocument out;
  out["type"] = "ack";
  out["cmd"] = "move_simple";
  out["n"] = ids.size();
  sendJson(out);
}

// Pings IDs 0-253 and reports every one that really answers:
// {"type":"connected","ids":[6,7,10,11]}
// Only error_byte 0 with a matching id counts: the library's ping() also "passes" on an echo of its own packet.
void scanOtherBauds();

void scanServos() {
  uint8_t found[254];
  size_t n = 0;
  for (uint16_t id = 0; id <= 253; id++) {
    ServoStatus_t s = servo.ping((uint8_t)id);
    if (s.error_byte == 0 && s.id == id) found[n++] = (uint8_t)id;
  }

  JsonDocument out;
  out["type"] = "connected";
  JsonArray ids = out["ids"].to<JsonArray>();
  for (size_t i = 0; i < n; i++) ids.add(found[i]);
  sendJson(out);
  if (n == 0) scanOtherBauds();
}

// Nothing answered at 1 Mbaud: try the other baud rates of the Feetech STS table (register 6 = 0..7), in case
// a servo was set to one of them (e.g. by Hiwonder's app). Reports {"type":"baud_scan","baud":..,"ids":[..]} for
// each rate, then goes back to 1 Mbaud. Read-only: it only pings, so a servo found here needs its baud set back
// with the app (or this bridge running at that rate).
const uint32_t OTHER_BAUDS[] = {500000, 250000, 128000, 115200, 76800, 57600, 38400};

void scanOtherBauds() {
  for (uint32_t baud : OTHER_BAUDS) {
    Serial1.updateBaudRate(baud);
    delay(20);
    while (Serial1.available()) Serial1.read();
    JsonDocument out;
    out["type"] = "baud_scan";
    out["baud"] = baud;
    JsonArray ids = out["ids"].to<JsonArray>();
    for (uint16_t id = 0; id <= 253; id++) {
      ServoStatus_t s = servo.ping((uint8_t)id);
      if (s.error_byte == 0 && s.id == id) ids.add((uint8_t)id);
    }
    sendJson(out);
  }
  Serial1.updateBaudRate(1000000);
}

// {"cmd":"torque","ids":[...],"on":0}  -> release the servos so they can be moved by hand
// {"cmd":"torque","ids":[...],"on":1}  -> hold again at the current position
// Torque on first sets the goal to where the servo is now, so it does not snap back to an old goal.
// The torque switch is register 0x28 (the library's enable_torque / disable_torque write the same register).
void handleTorque(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  if (ids.isNull() || ids.size() > MAX_SERVOS) {
    sendErr("torque needs an ids array (max 16)");
    return;
  }
  bool on = (doc["on"] | 0) != 0;

  for (size_t i = 0; i < ids.size(); i++) {
    uint8_t id = ids[i].as<uint8_t>();
    if (on) {
      int16_t p = 0;
      ServoStatus_t s = servo.read_pos(id, &p);
      if (s.error_bits.bit_rx) continue;   
      posEx(id, 3, 1000, p);
      delay(20);
      servo.enable_torque(id);
    } else {
      servo.disable_torque(id);
    }
    delay(20);
  }

  JsonDocument out;
  out["type"] = "ack";
  out["cmd"] = "torque";
  out["on"] = on ? 1 : 0;
  sendJson(out);
}

// {"cmd":"torque_limit","ids":[...],"limit":[...]}  -> register 48-49 (0..1000, one number or one per servo).
// RAM: it goes back to the stored max torque at power-up. Replies {"type":"ack","cmd":"torque_limit"}.
void handleTorqueLimit(JsonDocument &doc) {
  JsonArray ids = doc["ids"];
  if (ids.isNull() || ids.size() > MAX_SERVOS) {
    sendErr("torque_limit needs an ids array (max 16)");
    return;
  }
  for (size_t i = 0; i < ids.size(); i++) {
    uint16_t t = (uint16_t)constrain(valueAt(doc["limit"].as<JsonVariantConst>(), i, 1000), 0, 1000);
    uint8_t b[2] = {(uint8_t)(t & 0xFF), (uint8_t)(t >> 8)};
    servo.general_write(ids[i].as<uint8_t>(), 48, b, 2);
  }
  JsonDocument out;
  out["type"] = "ack";
  out["cmd"] = "torque_limit";
  sendJson(out);
}

void handleLine(const char *text) {
  JsonDocument doc;
  DeserializationError e = deserializeJson(doc, text);
  if (e) {
    sendErr("bad json");
    return;
  }
  const char *cmd = doc["cmd"] | "";
  if (strcmp(cmd, "move") != 0 && strcmp(cmd, "read") != 0 && strcmp(cmd, "regs") != 0) {
    for (JsonVariantConst id : doc["ids"].as<JsonArrayConst>()) watchStop(id.as<uint8_t>());   // something else drives it now
  }
  if (strcmp(cmd, "move") == 0) handleMove(doc);
  else if (strcmp(cmd, "read") == 0) handleRead(doc);
  else if (strcmp(cmd, "clear_offsets") == 0) handleClearOffsets(doc);
  else if (strcmp(cmd, "scan") == 0) scanServos();
  else if (strcmp(cmd, "torque") == 0) handleTorque(doc);
  else if (strcmp(cmd, "regs") == 0) handleRegs(doc);
  else if (strcmp(cmd, "zero") == 0) handleZero(doc);
  else if (strcmp(cmd, "cali") == 0) handleCali(doc);
  else if (strcmp(cmd, "set_limits") == 0) handleSetLimits(doc);
  else if (strcmp(cmd, "move_simple") == 0) handleMoveSimple(doc);
  else if (strcmp(cmd, "set_mode") == 0) handleSetMode(doc);
  else if (strcmp(cmd, "spin") == 0) handleSpin(doc);
  else if (strcmp(cmd, "torque_limit") == 0) handleTorqueLimit(doc);
  else sendErr("unknown cmd");
}

void setup() {
  Serial.begin(115200);
  delay(500);   // give the servos time to be ready
  scanServos(); // print which servo IDs are on the bus
  JsonDocument out;
  out["type"] = "ready";
  sendJson(out);
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[lineLen] = '\0';
      if (lineLen > 0) handleLine(line);
      lineLen = 0;
    } else if (lineLen < INPUT_LINE_MAX - 1) {
      line[lineLen++] = c;
    } else {
      lineLen = 0;   // too long: drop it
      sendErr("line too long");
    }
  }
  watchPoll();
}
