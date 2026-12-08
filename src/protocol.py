"""Binary messaging between the PC, the wired ESP32 (src/pc_master) and the robot (src/robot_slave).

Mirror of protocol.h (keep them in step). Spec + sources: documentationMaterial/espnow-messaging.md

Radio packet (<= 250 B):  [ver u8][seq u8] + records [type u8][len u8][payload]
Serial frame (PC<->master): COBS(packet + CRC-16/CCITT-FALSE, little-endian) + b"\\x00"

    py src/protocol.py --selftest
"""
import binascii
import struct
import sys
from pathlib import Path

VERSION = 1
MAX_PACKET = 250
ARM_MAX = 8

# ---- registry ----
CMD = 0x01       # PC -> robot, every tick
ARM_TGT = 0x02   # PC -> robot, resent until TELEM armAckN == n
ARM_CFG = 0x03   # PC -> robot, once a second
TELEM = 0x81     # robot -> PC, 20 Hz
LOG = 0xF0       # master -> PC, text

CMD_ZERO_YAW = 1 << 0
CMD_CLEAR_ERRORS = 1 << 1
ARM_STOP = 1 << 0   # mask 0 = freeze every servo (e-stop), otherwise only the masked ones
ARM_GRIP = 1 << 1   # close-until-grip on the first masked servo (its pos = fully closed)
# esp_reset_reason_t (ESP-IDF esp_system.h), sent in TELEM.resetReason
RESET_REASONS = {0: "unknown", 1: "power-on", 2: "reset pin", 3: "software restart", 4: "crash (panic)",
                 5: "interrupt watchdog", 6: "task watchdog", 7: "other watchdog", 8: "deep sleep wake",
                 9: "BROWNOUT (supply voltage dipped)", 10: "SDIO", 11: "USB", 12: "JTAG", 13: "efuse error",
                 14: "power glitch", 15: "CPU lockup"}
GRIP_IDLE, GRIP_CLOSING, GRIP_GRIPPED, GRIP_EMPTY, GRIP_TIMEOUT, GRIP_NO_REPLY = range(6)   # Telem.gripState (protocol.h GripState)
GRIP_POS_UNKNOWN = -32768   # TELEM gripPos: the gripper moved since its last grip (GRIP_POS_UNKNOWN in protocol.h)
GRIP_STATES = {0: "idle", 1: "closing", 2: "gripped", 3: "closed on nothing", 4: "timeout", 5: "gripper no reply"}
NULL_POS = None   # a None position = leave that servo alone (useMask bit 0)

CMD_FMT = struct.Struct("<fffHB")             # 15
ARM_HEAD_FMT = struct.Struct("<HBBB")         # 5: n, flags, useMask, count
ARM_SERVO_FMT = struct.Struct("<hhB")         # 5: pos, speed, acc
ARM_LIM_FMT = struct.Struct("<hh")             # 4: min, max per servo (0, 0 = leave its stored limits alone)
ARM_CFG_TAIL_FMT = struct.Struct("<fffhHhH")   # 20: kp, ki, kd, gripLoad, gripLoadMs, gripHoldMax, gripTimeoutMs
TELEM_FMT = struct.Struct("<4f4I4B3fHBB4BIBhIBBBh")  # 72

ODRV_KEYS = [f"odrv{i}-speed" for i in range(1, 5)]


# ---- records ----
def cmd_record(trans_vel, trans_angle, cmd_rot, buttons=0, zero_yaw=False, clear_errors=False):
    flags = (CMD_ZERO_YAW if zero_yaw else 0) | (CMD_CLEAR_ERRORS if clear_errors else 0)
    return CMD, CMD_FMT.pack(trans_vel, trans_angle, cmd_rot, buttons & 0xFFFF, flags)


def arm_target_record(n, pos=(), speed=(), acc=(), stop=False, stop_mask=0, grip=False):
    """pos/speed/acc in ARM_IDS order; a None position leaves that servo alone.
    stop: freeze the servos in stop_mask (bit i = ARM_IDS[i]; 0 = all). grip: close-until-grip on the first
    servo with a position."""
    if stop:
        return ARM_TGT, ARM_HEAD_FMT.pack(n, ARM_STOP, stop_mask & 0xFF, 0)
    if len(pos) > ARM_MAX:
        raise ValueError(f"{len(pos)} servos, max {ARM_MAX}")
    mask = 0
    body = b""
    for i, (p, s, a) in enumerate(zip(pos, speed, acc)):
        if p is not None:
            mask |= 1 << i
        body += ARM_SERVO_FMT.pack(0 if p is None else p, s, a)
    return ARM_TGT, ARM_HEAD_FMT.pack(n, ARM_GRIP if grip else 0, mask, len(pos)) + body


def arm_config_record(ids, lims, kp, ki, kd, grip=(400, 100, 800, 5000)):
    """lims = one (min, max) per id, or None = leave that servo's stored limits alone.
    grip = (load, load_ms, hold_max, timeout_ms) for ARM_GRIP targets."""
    if not 1 <= len(ids) <= ARM_MAX or len(lims) != len(ids):
        raise ValueError(f"need 1..{ARM_MAX} ids and one lims entry per id")
    lim_bytes = b"".join(ARM_LIM_FMT.pack(*(lim or (0, 0))) for lim in lims)
    return ARM_CFG, bytes([len(ids), *ids]) + lim_bytes + ARM_CFG_TAIL_FMT.pack(kp, ki, kd, *grip)


def decode_telem(payload):
    v = TELEM_FMT.unpack(payload)
    d = {k: v[i] for i, k in enumerate(ODRV_KEYS)}
    d["err"] = list(v[4:8])
    d["state"] = list(v[8:12])
    d["hdg"] = list(v[12:15])
    d["armAckN"], d["rxDropped"], d["imuErr"] = v[15], v[16], v[17]
    d["canState"], d["canBusOffs"], d["canTxErr"], d["canRxErr"], d["canBusErr"] = v[18], v[19], v[20], v[21], v[22]
    d["gripState"], d["gripLoad"] = v[23], v[24]
    d["uptimeMs"], d["resetReason"] = v[25], v[26]
    d["armMissing"], d["odrvSilent"] = v[27], v[28]
    d["gripPos"] = None if v[29] == GRIP_POS_UNKNOWN else v[29]
    return d


# ---- packets ----
def encode_packet(seq, records):
    out = bytearray([VERSION, seq & 0xFF])
    for rtype, payload in records:
        if len(payload) > 255:
            raise ValueError("record too long")
        out += bytes([rtype, len(payload)]) + payload
    if len(out) > MAX_PACKET:
        raise ValueError(f"packet is {len(out)} B, over {MAX_PACKET}")
    return bytes(out)


def decode_packet(pkt):
    """-> (seq, [(type, payload), ...]); raises ValueError on a bad header or truncation."""
    if len(pkt) < 2 or pkt[0] != VERSION:
        raise ValueError("bad header / version")
    i, recs = 2, []
    while i < len(pkt):
        if i + 2 > len(pkt):
            raise ValueError("truncated record header")
        t, n = pkt[i], pkt[i + 1]
        i += 2
        if i + n > len(pkt):
            raise ValueError("truncated record")
        recs.append((t, bytes(pkt[i:i + n])))
        i += n
    return pkt[1], recs


# ---- CRC + COBS ----
def crc16(data):
    return binascii.crc_hqx(data, 0xFFFF)   # CRC-16/CCITT-FALSE


def cobs_encode(data):
    out = bytearray([0])
    code_idx, code = 0, 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data):
    out, r = bytearray(), 0
    while r < len(data):
        code = data[r]
        r += 1
        if code == 0:
            raise ValueError("zero byte inside COBS data")
        for _ in range(code - 1):
            if r >= len(data):
                raise ValueError("COBS truncated")
            out.append(data[r])
            r += 1
        if code < 0xFF and r < len(data):
            out.append(0)
    return bytes(out)


def frame(pkt):
    """packet -> serial bytes (COBS(pkt + crc) + 0x00)"""
    return cobs_encode(pkt + struct.pack("<H", crc16(pkt))) + b"\x00"


def unframe(body):
    """bytes between delimiters -> packet; raises ValueError on bad COBS / CRC"""
    raw = cobs_decode(body)
    if len(raw) < 3:
        raise ValueError("frame too short")
    pkt, crc = raw[:-2], struct.unpack("<H", raw[-2:])[0]
    if crc16(pkt) != crc:
        raise ValueError("CRC mismatch")
    return pkt


class FrameReader:
    """Feed raw serial bytes; yields packets. Bytes before the first delimiter (boot text) and frames with a bad
    CRC are dropped and counted, so a replugged or rebooted master resyncs on its own."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0
        self.junk = bytearray()   # last bytes that failed to decode, for printing boot / panic text

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b"\x00")
            if i < 0:
                if len(self.buf) > 4096:   # no delimiter for ages: garbage, keep the tail only
                    self.buf = self.buf[-512:]
                return
            body, self.buf = bytes(self.buf[:i]), self.buf[i + 1:]
            if not body:
                continue
            try:
                yield unframe(body)
            except ValueError:
                self.bad += 1
                self.junk = bytearray(body[-200:])


# ---- self test ----
def _selftest():
    assert crc16(b"123456789") == 0x29B1, hex(crc16(b"123456789"))
    for size, fmt in ((15, CMD_FMT), (5, ARM_HEAD_FMT), (5, ARM_SERVO_FMT), (4, ARM_LIM_FMT), (20, ARM_CFG_TAIL_FMT), (72, TELEM_FMT)):
        assert fmt.size == size, (fmt.format, fmt.size)

    # COBS edge cases (round trip, never contains 0x00)
    cases = [b"", b"\x00", b"\x00\x00", b"\x11\x22\x00\x33", bytes(range(1, 255)), bytes(range(1, 256)),
             bytes(254) + b"\x01", bytes([1]) * 600, bytes(range(256)) * 2]
    for c in cases:
        e = cobs_encode(c)
        assert b"\x00" not in e and cobs_decode(e) == c, c[:8]
    assert cobs_encode(b"\x11\x22\x00\x33") == b"\x03\x11\x22\x02\x33"   # Wikipedia / paper example

    # worst case PC -> robot packet: CMD + 8-servo ARM_TGT + 8-id ARM_CFG
    recs = [cmd_record(-5.657, 3.927, -2.0, 0x3FFF, True, True),
            arm_target_record(65535, [-30719] * 7 + [None], [-3400] * 8, [254] * 8),
            arm_config_record([1, 2, 3, 4, 5, 6, 7, 8], [(-30719, 30719)] * 8, 0.01, 1.0, 0.0, (1000, 65535, -40, 65535))]
    pkt = encode_packet(200, recs)
    assert len(pkt) <= MAX_PACKET
    print(f"worst-case PC->robot packet: {len(pkt)} B (limit {MAX_PACKET}), framed {len(frame(pkt))} B")
    seq, back = decode_packet(unframe(frame(pkt)[:-1]))
    assert seq == 200 and back == recs

    tel = TELEM_FMT.pack(1.5, -2.25, 3.0, -4.0, 0xFFFFFFFF, 0, 1, 2, 8, 8, 1, 0, -179.5, 179.25, 0.5, 4242, 3, 4, 1, 2, 96, 0, 123456, 2, -507, 3600000, 9, 0b0101, 0b1000, 2412)
    tpkt = encode_packet(7, [(TELEM, tel)])
    d = decode_telem(decode_packet(tpkt)[1][0][1])
    assert d["odrv2-speed"] == -2.25 and d["err"][0] == 0xFFFFFFFF and d["armAckN"] == 4242 and d["imuErr"] == 4
    assert d["canState"] == 1 and d["canBusOffs"] == 2 and d["canTxErr"] == 96 and d["canBusErr"] == 123456
    assert d["gripState"] == 2 and d["gripLoad"] == -507 and d["uptimeMs"] == 3600000 and d["resetReason"] == 9
    assert d["armMissing"] == 0b0101 and d["odrvSilent"] == 0b1000 and d["gripPos"] == 2412
    print(f"telemetry packet: {len(tpkt)} B, framed {len(frame(tpkt))} B")

    # FrameReader: junk before the first delimiter, a corrupted frame, then two good ones
    fr = FrameReader()
    bad = bytearray(frame(tpkt)); bad[3] ^= 0x55
    got = list(fr.feed(b"ets Jul 29 2019 boot text\r\n\x00" + bytes(bad) + frame(tpkt) + frame(pkt)))
    assert got == [tpkt, pkt] and fr.bad == 2, (len(got), fr.bad)

    # the shared protocol.h struct sizes must match this file
    protocol_h = Path(__file__).resolve().parent.parent / "lib" / "protocol" / "protocol.h"
    h = protocol_h.read_text()
    for name, size in (("Cmd", 15), ("ArmTargetHead", 5), ("ArmServo", 5), ("ArmLimit", 4), ("ArmConfigTail", 20), ("Telem", 72)):
        assert f"sizeof({name}) == {size}" in h, f"protocol.h static_assert for {name} != {size}"
    print("protocol selftest: OK")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        _selftest()
    else:
        print(__doc__)
