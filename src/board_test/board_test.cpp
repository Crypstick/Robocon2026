// board_test - checks the robot board's soldered connections with the real devices plugged in.
// Flash it (env board_test), open the serial monitor at 115200, and read the RESULT line every ~2 s.
// Wiggle wires / press on joints while it runs: a bad joint shows up as a test flipping to FAIL.
//
//   1. idle levels (boot only): each input line should read HIGH with the device powered (pull-down on the pin,
//      so an unsoldered or unpowered line reads LOW)
//   2. I2C: bus scan + navX WHOAMI + yaw reads (turn the board: the yaw should change)
//   3. BusLinker: finds servo IDs and reads their position and voltage
//   4. CAN loopback: sends a frame in self-test mode; it only comes back if ESP TX -> transceiver -> bus ->
//      transceiver -> ESP RX all work. Needs only the transceiver powered, no ODrives.
//   5. CAN with ODrives: listens for heartbeats and sends one frame that must be ACKed by a node on the bus
//
// Pins must match src/robot_slave/robot_slave.cpp.
#include <Arduino.h>
#include <Wire.h>
#include "driver/twai.h"
#include <HX_30HM.h>

// ---- pins (same as robot_slave) ----
#define BUSLINKER_RX 14   // ESP RX <- BusLinker TX
#define BUSLINKER_TX 27   // ESP TX -> BusLinker RX
#define CAN_TX 25         // ESP TX -> transceiver CTX/TXD (must be able to output: not 34-39)
#define CAN_RX 26         // ESP RX <- transceiver CRX/RXD
#define IMU_SDA 22
#define IMU_SCL 23

// ---- settings ----
const uint32_t CAN_BITRATE = 250000;   // same as the ODrives
const uint8_t NAVX_ADDR = 0x32;
const uint8_t SERVO_SCAN_MAX_ID = 30;  // pings IDs 0..this (about 20 ms per missing ID)
const uint8_t ODRIVE_COUNT = 4;        // node IDs 1..4
const uint32_t CAN_LISTEN_MS = 600;
const uint32_t CYCLE_MS = 2000;

static_assert(CAN_TX < 34 && BUSLINKER_TX < 34 && IMU_SDA < 34 && IMU_SCL < 34,
              "GPIO34-39 are input-only: CAN TX, BusLinker TX, SDA and SCL cannot use them");

SerialServo servo(Serial1, 1000000, BUSLINKER_TX, BUSLINKER_RX);

const char *TWAI_STATES[] = {"stopped", "running", "BUS-OFF", "recovering"};

// ---------------------------------------------------------------------------------------------------------
// 1. idle levels: an input pin with a pull-down reads HIGH only if something drives it high
bool idleCheckOne(const char *name, int pin, const char *highMeans) {
    if (pin >= 34) {
        pinMode(pin, INPUT);   // 34-39 have no internal pull: an open line floats and can read either way
    } else {
        pinMode(pin, INPUT_PULLDOWN);
    }
    delay(2);
    int highs = 0;
    for (int i = 0; i < 100; i++) { highs += digitalRead(pin); delayMicroseconds(50); }
    bool ok = highs > 95;
    Serial.printf("  %-14s GPIO%-2d %3d%% high  %s  (%s)%s\n", name, pin, highs, ok ? "ok  " : "FAIL",
                  ok ? highMeans : "LOW = not soldered, device off, or no pull-up",
                  pin >= 34 ? " [no internal pull on this pin]" : "");
    pinMode(pin, INPUT);
    return ok;
}

String idleFailed;   // names of the lines that failed the idle check, empty = all ok

void idleCheck() {
    Serial.println("idle levels (devices powered, nothing sending):");
    if (!idleCheckOne("BusLinker RX", BUSLINKER_RX, "BusLinker TX idles high")) idleFailed += " BusLinkerRX";
    if (!idleCheckOne("CAN RX", CAN_RX, "transceiver powered, bus recessive")) idleFailed += " CAN_RX";
    if (!idleCheckOne("I2C SDA", IMU_SDA, "pull-up present")) idleFailed += " SDA";
    if (!idleCheckOne("I2C SCL", IMU_SCL, "pull-up present")) idleFailed += " SCL";
}

// ---------------------------------------------------------------------------------------------------------
// 2. I2C
bool navxRead(uint8_t reg, uint8_t *out, uint8_t n) {
    Wire.beginTransmission(NAVX_ADDR);
    Wire.write(reg);
    Wire.write(n);
    if (Wire.endTransmission() != 0) return false;
    if (Wire.requestFrom(NAVX_ADDR, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) out[i] = Wire.read();
    return true;
}

bool i2cTest() {
    Serial.print("I2C   scan:");
    int found = 0;
    bool navxSeen = false;
    for (uint8_t a = 1; a < 127; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            Serial.printf(" 0x%02X", a);
            found++;
            if (a == NAVX_ADDR) navxSeen = true;
        }
    }
    if (!found) Serial.print(" nothing (check SDA/SCL solder, pull-ups, navX power)");
    Serial.println();
    if (!navxSeen) { Serial.printf("I2C   navX at 0x%02X: FAIL, not answering\n", NAVX_ADDR); return false; }

    uint8_t who = 0;
    bool whoOk = navxRead(0x00, &who, 1);   // NAVX_REG_WHOAMI
    int good = 0;
    float yaw = 0;
    for (int i = 0; i < 20; i++) {
        uint8_t b[2];
        if (navxRead(0x16, b, 2)) {          // NAVX_REG_YAW_L, signed hundredths of a degree
            good++;
            yaw = (int16_t)(b[0] | (b[1] << 8)) / 100.0f;
        }
        delay(5);
    }
    bool ok = whoOk && good == 20;
    Serial.printf("I2C   navX whoami 0x%02X, %d/20 yaw reads ok, yaw %.2f deg  %s\n", who, good, yaw,
                  ok ? "PASS" : "FAIL");
    return ok;
}

// ---------------------------------------------------------------------------------------------------------
// 3. BusLinker
// Some half-duplex adapters echo every byte the ESP sends on GPIO27 straight back on GPIO14 (the servo library
// skips that echo). If this one does, the wiring can be checked with no servo plugged in. The robot's BusLinker
// does not echo, so a FAIL here only matters when no servo answers either.
bool busLinkerEchoTest() {
    const uint8_t ping[] = {0xFF, 0xFF, 200, 0x02, 0x01, (uint8_t)~(200 + 0x02 + 0x01)};   // ping ID 200 (unused)
    while (Serial1.available()) Serial1.read();
    Serial1.write(ping, sizeof(ping));
    Serial1.flush();
    uint8_t back[sizeof(ping)];
    size_t got = 0;
    uint32_t start = millis();
    while (got < sizeof(ping) && millis() - start < 20) {
        if (Serial1.available()) back[got++] = Serial1.read();
    }
    bool ok = got == sizeof(ping) && memcmp(back, ping, sizeof(ping)) == 0;
    Serial.printf("SERVO BusLinker echo (GPIO27 -> BusLinker -> GPIO14): %s", ok ? "yes" : "no");
    if (!ok) {
        Serial.printf(" (%u/%u bytes back", (unsigned)got, (unsigned)sizeof(ping));
        for (size_t i = 0; i < got; i++) Serial.printf(" %02X", back[i]);
        Serial.print("; fine if servos are found below)");
    }
    Serial.println();
    return ok;
}

int servoTest() {
    Serial.print("SERVO ids:");
    int found = 0;
    for (uint8_t id = 0; id <= SERVO_SCAN_MAX_ID; id++) {
        int16_t pos;
        ServoStatus_t st = servo.read_pos(id, &pos);
        if (st.error_bits.bit_tx || st.error_bits.bit_rx) continue;
        uint8_t vol = 0;
        servo.read_voltage(id, &vol);
        Serial.printf("  %u(pos %d, %.1f V)", id, pos, vol / 10.0f);
        found++;
    }
    if (!found) Serial.print(" none (check GPIO14/27 solder, TX->RX crossed, BusLinker power, common GND)");
    Serial.println();
    return found;
}

// ---------------------------------------------------------------------------------------------------------
// 4 + 5. CAN
twai_timing_config_t canTiming() {
    switch (CAN_BITRATE) {
        case 1000000: return TWAI_TIMING_CONFIG_1MBITS();
        case 500000:  return TWAI_TIMING_CONFIG_500KBITS();
        case 100000:  return TWAI_TIMING_CONFIG_100KBITS();
        default:      return TWAI_TIMING_CONFIG_250KBITS();
    }
}

bool canStart(twai_mode_t mode) {
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX, mode);
    g.rx_queue_len = 64;
    twai_timing_config_t t = canTiming();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
    if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
    return true;
}

// never starts a recovery, so the driver can always be removed (stop is only allowed while running)
void canEnd() {
    twai_status_info_t s;
    if (twai_get_status_info(&s) == ESP_OK && s.state == TWAI_STATE_RUNNING) twai_stop();
    twai_driver_uninstall();
}

void canPrintStatus(const char *label) {
    twai_status_info_t s;
    if (twai_get_status_info(&s) != ESP_OK) return;
    Serial.printf("CAN   %s: state %s, tx_err %lu, rx_err %lu, bus_err %lu, tx_failed %lu, arb_lost %lu\n", label,
                  TWAI_STATES[s.state], (unsigned long)s.tx_error_counter, (unsigned long)s.rx_error_counter,
                  (unsigned long)s.bus_error_count, (unsigned long)s.tx_failed_count,
                  (unsigned long)s.arb_lost_count);
}

bool canLoopbackTest() {
    if (!canStart(TWAI_MODE_NO_ACK)) { Serial.println("CAN   loopback: driver start FAILED"); return false; }
    twai_message_t tx = {};
    tx.identifier = 0x7FF;                     // node 63: no ODrive uses it
    tx.flags = TWAI_MSG_FLAG_SELF;             // self-reception: our own frame comes back through the transceiver
    tx.data_length_code = 2;
    tx.data[0] = 0xA5; tx.data[1] = 0x5A;
    bool ok = false;
    if (twai_transmit(&tx, pdMS_TO_TICKS(50)) == ESP_OK) {
        twai_message_t rx;
        uint32_t start = millis();
        while (millis() - start < 100) {
            if (twai_receive(&rx, pdMS_TO_TICKS(20)) != ESP_OK) continue;
            if (rx.identifier == 0x7FF && rx.data_length_code == 2 && rx.data[0] == 0xA5 && rx.data[1] == 0x5A) {
                ok = true;
                break;
            }
        }
    }
    Serial.printf("CAN   loopback (TX pin -> transceiver -> RX pin): %s\n",
                  ok ? "PASS" : "FAIL (TX/RX swapped or unsoldered, transceiver unpowered, or CANH/CANL shorted)");
    if (!ok) canPrintStatus("loopback");
    canEnd();
    return ok;
}

int canOdriveTest() {
    if (!canStart(TWAI_MODE_NORMAL)) { Serial.println("CAN   normal: driver start FAILED"); return 0; }

    // one harmless frame that some node must ACK: RTR for node 1's Get_Encoder_Estimates (0x09)
    twai_message_t tx = {};
    tx.identifier = (1 << 5) | 0x09;
    tx.rtr = 1;
    tx.data_length_code = 8;
    twai_transmit(&tx, pdMS_TO_TICKS(50));

    uint32_t beats[ODRIVE_COUNT + 1] = {};
    uint32_t err[ODRIVE_COUNT + 1] = {};
    uint8_t state[ODRIVE_COUNT + 1] = {};
    uint32_t frames = 0;
    uint32_t start = millis();
    twai_message_t rx;
    while (millis() - start < CAN_LISTEN_MS) {
        if (twai_receive(&rx, pdMS_TO_TICKS(20)) != ESP_OK) continue;
        frames++;
        uint32_t node = rx.identifier >> 5, cmd = rx.identifier & 0x1F;
        if (cmd == 0x01 && node >= 1 && node <= ODRIVE_COUNT && rx.data_length_code >= 5) {   // heartbeat
            beats[node]++;
            err[node] = rx.data[0] | (rx.data[1] << 8) | (rx.data[2] << 16) | ((uint32_t)rx.data[3] << 24);
            state[node] = rx.data[4];
        }
    }

    twai_status_info_t s = {};
    twai_get_status_info(&s);
    bool txAcked = s.tx_error_counter == 0 && s.state == TWAI_STATE_RUNNING;

    int seen = 0;
    Serial.printf("CAN   ODrives (%lu frames in %lu ms):", (unsigned long)frames, (unsigned long)CAN_LISTEN_MS);
    for (int n = 1; n <= ODRIVE_COUNT; n++) {
        if (beats[n]) {
            seen++;
            Serial.printf("  node%d ok (state %u, err 0x%lX)", n, state[n], (unsigned long)err[n]);
        } else {
            Serial.printf("  node%d MISSING", n);
        }
    }
    Serial.println();
    Serial.printf("CAN   our frame ACKed by the bus: %s\n",
                  txAcked ? "PASS" : "FAIL (no ODrive ACK: wiring, termination, GND, or bitrate)");
    canPrintStatus("normal");
    canEnd();
    return txAcked ? seen : -seen - 1;   // negative = TX not acked
}

// ---------------------------------------------------------------------------------------------------------
uint32_t cycle = 0;

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n\n=== robot board test ===");
    Serial.printf("pins: BusLinker RX%d TX%d | CAN TX%d RX%d | I2C SDA%d SCL%d | CAN %lu bit/s\n", BUSLINKER_RX,
                  BUSLINKER_TX, CAN_TX, CAN_RX, IMU_SDA, IMU_SCL, (unsigned long)CAN_BITRATE);
    idleCheck();
    Wire.begin(IMU_SDA, IMU_SCL, 100000);
    Wire.setTimeOut(10);
    servo.begin();
}

void loop() {
    uint32_t t0 = millis();
    Serial.printf("\n--- test %lu ---\n", (unsigned long)++cycle);
    bool i2c = i2cTest();
    bool echo = busLinkerEchoTest();
    int servos = servoTest();
    bool loopback = canLoopbackTest();
    int odr = canOdriveTest();
    bool acked = odr >= 0;
    int odrSeen = acked ? odr : -odr - 1;

    Serial.printf("RESULT: idle %s%s | I2C %s | BusLinker %s, servos %d | CAN loopback %s | CAN ack %s | "
                  "ODrives %d/%d\n",
                  idleFailed.length() ? "FAIL:" : "ok", idleFailed.c_str(), i2c ? "PASS" : "FAIL",
                  (echo || servos > 0) ? "PASS" : "FAIL (no servo answered, no echo)", servos,
                  loopback ? "PASS" : "FAIL",
                  acked ? "PASS" : "FAIL", odrSeen, ODRIVE_COUNT);

    uint32_t used = millis() - t0;
    if (used < CYCLE_MS) delay(CYCLE_MS - used);
}
