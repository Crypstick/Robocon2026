// protocol.h - binary messaging between the PC, the wired ESP32 (src/pc_master) and the robot
// (src/robot_slave). Mirror: src/protocol.py. Spec + sources: documentationMaterial/espnow-messaging.md
//
// One copy, shared by both firmware envs through lib/. `py src/protocol.py --selftest` checks the struct sizes match.
//
// Radio packet (one esp_now_send, <= 250 B):  [ver u8][seq u8] then records [type u8][len u8][payload len B] ...
//   Unknown record types are skipped using len, so an older robot ignores record types it doesn't know.
// Serial frame (PC <-> master only):          COBS( packet + CRC-16/CCITT-FALSE little-endian ) + 0x00
//   The radio leg needs no CRC of its own: ESP-NOW frames carry an FCS and the peer is CCMP-encrypted.
// All numbers are little-endian (the ESP32 is little-endian; Python uses '<' struct formats).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace proto {

constexpr uint8_t VERSION = 1;
constexpr size_t MAX_PACKET = 250;          // ESP_NOW_MAX_DATA_LEN (v1.0)
constexpr uint8_t ARM_MAX = 8;              // most arm servos a target / config can carry
constexpr size_t MAX_FRAME = MAX_PACKET + 2 + (MAX_PACKET + 2) / 254 + 2;   // + CRC, COBS overhead, delimiter

// ---- registry: one byte per record type ----
enum Type : uint8_t {
    CMD     = 0x01,   // PC -> robot, every tick (50 Hz): drive
    ARM_TGT = 0x02,   // PC -> robot, resent until TELEM.armAckN == n
    ARM_CFG = 0x03,   // PC -> robot, once a second: arm servo IDs, angle limits, heading PID
    TELEM   = 0x81,   // robot -> PC, 20 Hz
    LOG     = 0xF0,   // master -> PC: plain text (send errors, counters)
};

struct __attribute__((packed)) Header { uint8_t ver; uint8_t seq; };
struct __attribute__((packed)) RecordHeader { uint8_t type; uint8_t len; };

// CMD
enum CmdFlags : uint8_t { CMD_ZERO_YAW = 1 << 0, CMD_CLEAR_ERRORS = 1 << 1 };
struct __attribute__((packed)) Cmd {
    float transVel;      // translational velocity (turns/s)
    float transAngle;    // radians
    float cmdRot;        // rotational velocity
    uint16_t buttons;    // bit i = BUTTON_ORDER[i] in the PC script
    uint8_t flags;       // CmdFlags
};

// ARM_TGT = ArmTargetHead + count x ArmServo
// ARM_STOP: freeze arm servos where they are (servo list ignored). useMask 0 = every servo (e-stop), otherwise only
//   the servos whose bit is set (a trigger jog released).
// ARM_GRIP: move as normal, then close-until-grip on the first servo in useMask (its pos = fully closed): the robot
//   reads that servo's load, and once it grips it sets that servo's torque limit to the load it gripped with
//   (capped at gripHoldMax) and keeps the goal at fully closed, so it keeps squeezing with that same force
//   (grip settings in ArmConfigTail).
enum ArmFlags : uint8_t { ARM_STOP = 1 << 0, ARM_GRIP = 1 << 1 };
struct __attribute__((packed)) ArmTargetHead {
    uint16_t n;          // target counter: a new n is a new target, repeats are ignored
    uint8_t flags;       // ArmFlags
    uint8_t useMask;     // bit i = move servo i (0 = leave that servo alone, "null" in the PC poses)
    uint8_t count;       // servo entries that follow, in ARM_CFG id order
};
struct __attribute__((packed)) ArmServo { int16_t pos; int16_t speed; uint8_t acc; };

// ARM_CFG = uint8 count + count x uint8 id + count x ArmLimit (same order) + ArmConfigTail
// Angle limits per servo (sign in bit 15 on the wire to the servo; plain int16 here). 0 / 0 = leave that servo's
// stored limits alone (a real 0 / 0 would freeze the servo, so it never means "write").
struct __attribute__((packed)) ArmLimit { int16_t min, max; };
struct __attribute__((packed)) ArmConfigTail {
    float kp, ki, kd;         // heading PID
    int16_t gripLoad;         // |load| (registers 60-61) that counts as gripping
    uint16_t gripLoadMs;      // how long the load must stay that high
    int16_t gripHoldMax;      // cap on the hold torque limit (register 48, 0..1000); the hold uses the grip load
    uint16_t gripTimeoutMs;   // give up and hold where it is after this long
};

// Telem.gripState
enum GripState : uint8_t { GRIP_IDLE = 0, GRIP_CLOSING = 1, GRIP_GRIPPED = 2, GRIP_EMPTY = 3, GRIP_TIMEOUT = 4,
                           GRIP_NO_REPLY = 5 };

// TELEM
struct __attribute__((packed)) Telem {
    float vel[4];             // ODrive velocity estimates, odrv1..4
    uint32_t err[4];          // latched axis errors
    uint8_t state[4];         // axis states
    float hdgTarget, yaw, corr;
    uint16_t armAckN;         // last arm target n accepted (0 = none yet)
    uint8_t rxDropped;        // packets the robot dropped (queue full / bad), wraps at 255
    uint8_t imuErr;           // last Wire.endTransmission() code: 0 ok, 4 NACK, 5 timeout/stuck bus
    uint8_t canState;         // TWAI state: 0 stopped, 1 running, 2 bus-off, 3 recovering
    uint8_t canBusOffs;       // bus-offs since boot, wraps at 255
    uint8_t canTxErr;         // TWAI transmit error counter (bus-off at 256)
    uint8_t canRxErr;         // TWAI receive error counter
    uint32_t canBusErr;       // bus errors since boot
    uint8_t gripState;        // GripState of the last grip
    int16_t gripLoad;         // gripper load at the last read while closing (0 when no grip has run)
    uint32_t uptimeMs;        // millis() on the robot: going down = the robot rebooted
    uint8_t resetReason;      // esp_reset_reason() of the last boot (9 = brownout, 4 = panic, 5-7 = watchdog)
    uint8_t armMissing;       // bit i = arm servo i (ARM_CFG id order) gave no reply to its last check
    uint8_t odrvSilent;       // bit i = no heartbeat from odrv i+1 for over 1 s (its state / vel are stale)
    int16_t gripPos;          // where the gripper stopped on its last grip (GRIP_POS_UNKNOWN once it moves again)
};

constexpr int16_t GRIP_POS_UNKNOWN = -32768;

static_assert(sizeof(Header) == 2, "Header size");
static_assert(sizeof(Cmd) == 15, "Cmd size");
static_assert(sizeof(ArmTargetHead) == 5, "ArmTargetHead size");
static_assert(sizeof(ArmServo) == 5, "ArmServo size");
static_assert(sizeof(ArmLimit) == 4, "ArmLimit size");
static_assert(sizeof(ArmConfigTail) == 20, "ArmConfigTail size");
static_assert(sizeof(Telem) == 72, "Telem size");

// ---- building a packet ----
struct Writer {
    uint8_t buf[MAX_PACKET];
    size_t len = 0;
    void start(uint8_t seq) { buf[0] = VERSION; buf[1] = seq; len = sizeof(Header); }
    // add one record; false (and nothing added) if it would not fit
    bool add(uint8_t type, const void *payload, size_t n) {
        if (n > 255 || len + 2 + n > MAX_PACKET) return false;
        buf[len++] = type;
        buf[len++] = (uint8_t)n;
        memcpy(buf + len, payload, n);
        len += n;
        return true;
    }
};

// ---- reading a packet: calls f(type, payload, len) for each record. false = bad header or truncated ----
template <typename F>
bool forEachRecord(const uint8_t *pkt, size_t len, F f) {
    if (len < sizeof(Header) || pkt[0] != VERSION) return false;
    size_t i = sizeof(Header);
    while (i < len) {
        if (i + 2 > len) return false;
        uint8_t type = pkt[i], n = pkt[i + 1];
        i += 2;
        if (i + n > len) return false;
        f(type, pkt + i, (size_t)n);
        i += n;
    }
    return true;
}

// ---- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection). Python: binascii.crc_hqx(data, 0xFFFF) ----
inline uint16_t crc16(const uint8_t *d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

// ---- COBS (Cheshire & Baker 1999): removes every 0x00 so 0x00 can delimit frames ----
// out needs len + len/254 + 1 bytes. Returns the encoded length (no delimiter written).
inline size_t cobsEncode(const uint8_t *in, size_t len, uint8_t *out) {
    size_t w = 1, codeIdx = 0;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++) {
        if (in[i] == 0) {
            out[codeIdx] = code; codeIdx = w++; code = 1;
        } else {
            out[w++] = in[i];
            if (++code == 0xFF) { out[codeIdx] = code; codeIdx = w++; code = 1; }
        }
    }
    out[codeIdx] = code;
    return w;
}
// Returns the decoded length, or 0 if the input is malformed. out needs len bytes.
inline size_t cobsDecode(const uint8_t *in, size_t len, uint8_t *out) {
    size_t r = 0, w = 0;
    while (r < len) {
        uint8_t code = in[r++];
        if (code == 0) return 0;
        for (uint8_t i = 1; i < code; i++) {
            if (r >= len) return 0;
            out[w++] = in[r++];
        }
        if (code < 0xFF && r < len) out[w++] = 0;
    }
    return w;
}

// packet -> serial frame (COBS of packet + CRC, then 0x00). Returns the frame length, 0 if too long.
inline size_t frame(const uint8_t *pkt, size_t len, uint8_t *out) {
    if (len > MAX_PACKET) return 0;
    uint8_t tmp[MAX_PACKET + 2];
    memcpy(tmp, pkt, len);
    uint16_t c = crc16(pkt, len);
    tmp[len] = (uint8_t)(c & 0xFF);
    tmp[len + 1] = (uint8_t)(c >> 8);
    size_t n = cobsEncode(tmp, len + 2, out);
    out[n++] = 0;
    return n;
}
// serial frame body (bytes between delimiters, delimiter excluded) -> packet. Returns the packet length,
// 0 if COBS or the CRC is bad.
inline size_t unframe(const uint8_t *in, size_t len, uint8_t *pkt) {
    if (len == 0 || len > MAX_FRAME) return 0;
    uint8_t tmp[MAX_FRAME];
    size_t n = cobsDecode(in, len, tmp);
    if (n < 3 || n - 2 > MAX_PACKET) return 0;
    uint16_t c = (uint16_t)tmp[n - 2] | ((uint16_t)tmp[n - 1] << 8);
    if (crc16(tmp, n - 2) != c) return 0;
    memcpy(pkt, tmp, n - 2);
    return n - 2;
}

}  // namespace proto
