#include <Arduino.h>
#include <HX_30HM.h>
#include <HX_30HM_Def.h>


// --- config stuff ----
#define RXD1 14   // robot board BusLinker pins, same as robot_slave
#define TXD1 27
#define BAUD 1000000

const uint8_t CURRENT_ID = 0;   // ID the servo has now (0xFE = broadcast, one servo on bus only)
const uint8_t NEW_ID     = 1;   // ID it should become (0-253)
// -------------------------

// Named to avoid clashing with the REG_* macros in HX_30HM_Def.h
const uint8_t ID_ADDR   = 5;    // servo ID register
const uint8_t LOCK_ADDR = 55;   // write-protect lock: 0 = unlocked, 1 = locked

SerialServo servo(Serial1, BAUD, TXD1, RXD1);

bool idResponds(uint8_t id) {
  ServoStatus_t s = servo.ping(id);
  Serial.printf("  ping(%u) -> id:%u error:0x%X\n", id, s.id, s.error_byte);
  return s.id == id && s.error_byte == 0;
}

// Writes reply or not depending on the response-level register, so write results are only logged
void writeReg(uint8_t id, uint8_t addr, uint8_t value) {
  ServoStatus_t s = servo.general_write(id, addr, &value, 1);
  Serial.printf("  write id:%u reg:%u val:%u -> error:0x%X\n", id, addr, value, s.error_byte);
  delay(20);
}   

bool changeServoId(uint8_t from, uint8_t to) {
  if (to > 253) {
    Serial.println("NEW_ID must be 0-253");
    return false;
  }
  if (from == to) {
    Serial.println("CURRENT_ID and NEW_ID are the same, nothing to do");
    return false;
  }

  Serial.println("Before change:");
  bool fromBefore = idResponds(from);
  if (from != 0xFE && !fromBefore) {
    Serial.println("Servo does not answer at CURRENT_ID, aborting");
    return false;
  }

  Serial.println("Changing ID:");
  writeReg(from, LOCK_ADDR, 0);   // unlock
  writeReg(from, ID_ADDR, to);    // write new ID
  writeReg(to, LOCK_ADDR, 1);     // relock using the NEW id
  delay(100);

  Serial.println("After change:");
  bool newOk = idResponds(to);
  bool oldGone = (from == 0xFE) || !idResponds(from);
  return newOk && oldGone;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.printf("Changing servo ID %u -> %u\n", CURRENT_ID, NEW_ID);

  bool ok = changeServoId(CURRENT_ID, NEW_ID);
  Serial.println(ok ? "PASS: servo answers at the new ID only"
                    : "FAIL: see log above");
  Serial.println("Power-cycle the servo and re-run with CURRENT_ID = NEW_ID's value in a ping-only check to confirm it persisted.");
}

void loop() {

}