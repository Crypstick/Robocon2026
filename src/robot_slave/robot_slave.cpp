#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>

#include <AHRSProtocol.h>
#include <IMUProtocol.h>
#include <IMURegisters.h>
#include <Wire.h>

#include "driver/twai.h"
#include "ODriveESP32TWAI.hpp"

#include <math.h>

#include <HX_30HM.h>
#include <HX_30HM_Def.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <atomic>

#include "protocol.h"   // binary messages, shared with pc_master and src/protocol.py (lib/protocol/)

// BusLinker serial. RX must NOT be GPIO12: it is a strapping pin (MTDI), and the BusLinker TX idling high at
// reset selects 1.8 V flash -> boot loop "invalid header: 0xffffffff". GPIO27 sits directly above GPIO14.
#define RXD1 14
#define TXD1 27

// navX2 on I2C
#define IMU_SDA 22
#define IMU_SCL 23

// this one is connected to ROBOT  //

// --- function declarations --- //

void handlePacket(const uint8_t *pkt, size_t len);

void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status);
void OnDataReceive(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len);

void driveTrain_setSpeed(int imuFail = 0, float headingCorrection=0);
void stopAll();
float pidStraighten();
bool imuYawPlausible(float yaw);
float wrapDegrees(float d);

bool setupCan();

void onHeartbeat(Heartbeat_msg_t& msg, void* user_data);
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data);
void onCanMessage(const CanMsg& msg);

bool receiveHeartbeats();
bool putClosedLoops();

void handleDriveErrors();
void canKeepAlive();
void sendTelemetry();

bool processIMU();
void imuBusRecover();
void imuDebugPrint();

void armReceive(const proto::ArmTargetHead &h, const uint8_t *servos);
void armReceiveConfig(const uint8_t *ids, const proto::ArmLimit *lims, uint8_t count, const proto::ArmConfigTail &tail);
void armApply();
void armApplyConfig();
void armCaptureStart();
void armTorqueOn();
void armFreeze(uint8_t mask);
void armManualLinkCheck();
void gripBegin(uint8_t idx, int16_t goal, int16_t speed, uint8_t acc);
void gripPoll();
void gripHoldAt(int16_t pos);
void gripSetTorque(uint8_t idx, uint16_t torque);
void armCheckServo(uint8_t idx);
void armCheckAll();
void armHealthCheck();
void armWatchStart(uint8_t idx, int16_t goal);
void armWatchPoll();
void armTorqueOnServo(uint8_t idx);
void armSpin(uint8_t idx, int16_t speed, uint8_t acc);
void armSpinStop(uint8_t idx);
void armSpinPoll();
void armSetMode(uint8_t idx, uint8_t mode);
void capStart(const proto::UncapParams &c);
void capPoll();
void capFinish(uint8_t result);
uint8_t gripIdxFor(const bool *use);
void armDebugPrint();
void armDebugPoll();
int16_t armFromSignMag(uint16_t raw);



// --- variable declarations --- //

unsigned long lastMessageTime = 0; // millis() when the last valid packet from the PC arrived
unsigned long lastTelemetry = 0;

// ESP-NOW receive: the callback runs in the Wi-Fi task, so it only copies the bytes into this queue;
// loop() decodes them (Espressif: "do not do lengthy operations in the callback function").
struct RxPacket { uint8_t len; uint8_t data[proto::MAX_PACKET]; };
QueueHandle_t rxQueue = nullptr;
std::atomic<uint8_t> rxDropped{0};   // queue full / oversize / bad packet; sent in telemetry (Wi-Fi task + loop)
uint8_t txSeq = 0;

float TRVel = 0; float TLVel = 0; float BRVel = 0; float BLVel = 0;
float KP = 0.01; float KI = 1; float KD = 0; float pastError = 0;   // fallback until the PC's arm config arrives
float transVel = 0; float transAngle = 0; float cmdRot = 0; float driveAngle = 0;
float rawYaw = 0; float currentYaw = 0; float pitch = 0; float roll = 0; float heading = 0; float zeroOffset = 0; float headingCorrection = 0; float headingTarget = 0;
int pos1 = 0; int pos2 = 0; int pos3 = 0; int pos4 = 0; int pos5 = 0;

bool zeroYawCmd = false;       
bool lastZeroYawCmd = false;
bool newDriveCmd = false;

int latchedError[4] = {0, 0, 0, 0};    
twai_status_info_t canStatus = {};   // latest TWAI status, sent in telemetry (loop() only)
uint8_t canBusOffCount = 0;          // bus-offs since boot, wraps at 255
bool clearErrorsCmd = false;           
bool lastClearErrorsCmd = false;

float COMMAND_PERIOD_MS = 20;          // loop() period
float lastCommandTime = 0;

esp_now_peer_info_t peerInfo;
uint8_t masterAddress[] = {0xD4, 0x8A, 0xFC, 0xA0, 0x7B, 0x4C}; // the mac of the one sending to
// same as on transmitter
static const char* PMK_KEY_STR = "XABqkVajNdMXUG8t";
static const char* LMK_KEY_STR = "JUO+D7GGRsJDhi1V";

int register_address = NAVX_REG_YAW_L;


// --- Odrive declarations --- //

#define CAN_BAUDRATE  250000   // CAN bus baudrate. Max`ke sure this matches for every device on the bus

#define TRodrv1_NODE_ID 1  // ODrive node_id for TRodrv1
#define TLodrv2_NODE_ID 2
#define BLodrv3_NODE_ID 3
#define BRodrv4_NODE_ID 4 // watchdog enabled 16/10/26

// Pins used to connect to CAN bus transceiver. the CRX is to the RX pin, CTX to the TX pin
#define ESP32_TWAI_TX_PIN 25
#define ESP32_TWAI_RX_PIN 26

#define NAVX_SENSOR_DEVICE_I2C_ADDRESS_7BIT  0x32
#define NUM_BYTES_TO_READ                    8

byte imuData[512];

struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
  unsigned long last_heartbeat_ms = 0; // millis() when the last heartbeat arrived, used to detect CAN loss
};

ESP32TWAIIntf can_intf;

ODriveCAN TRodrv1(wrap_can_intf(can_intf), TRodrv1_NODE_ID); 
ODriveCAN TLodrv2(wrap_can_intf(can_intf), TLodrv2_NODE_ID); 
ODriveCAN BLodrv3(wrap_can_intf(can_intf), BLodrv3_NODE_ID);
ODriveCAN BRodrv4(wrap_can_intf(can_intf), BRodrv4_NODE_ID);

ODriveCAN* odrives[] = {&TRodrv1, &TLodrv2, &BLodrv3, &BRodrv4}; // Make sure all ODriveCAN instances are accounted for here

ODriveUserData odrv_user_data[4]; // index thru for 1 to 4

// --- HiWonder arm: targets sent from the PC (shoulder-button sequences) --- //
// The PC runs the sequence (poses + waits) and sends the CURRENT target as an ARM_TGT record (protocol.h):
//   n, useMask (bit i = move servo i; 0 = "null" = leave it alone), then pos / speed / acc per config ID,
//   or the ARM_STOP flag = e-stop: every arm servo holds where it is now.
// A new n means a new target; repeats of the same n are ignored. The PC resends the record until telemetry
// echoes n back (armAckN). loop() sends a target to the servos with one sync write (no reply wait).
// A new target simply overwrites the servo goal, so switching sequences retargets the arm mid-move.

SerialServo servo(Serial1, 1000000, TXD1, RXD1);   // UART is started by servo.begin() in setup()

// Arm config comes from the PC as an ARM_CFG record, at connect and every second: ids, angle limits, PID.
// Until the first one arrives the fallback IDs below are used and the angle limits are left alone.
const uint8_t ARM_MAX = proto::ARM_MAX;                      // most servos a config can list
const uint8_t ARM_FALLBACK_IDS[] = {7, 10, 6, 11};           // used until the PC sends a config
const uint8_t ARM_DEFAULT_ACC = 3;                           // used if an acc entry is missing
const int16_t ARM_DEFAULT_SPEED = 1000;                      // used if a speed entry is missing
const uint8_t REG_ANGLE_LIMITS = 9;                          // 9-12: min L/H, max L/H (sign in bit 15)
const uint8_t REG_LOCK = 0x37;                               // 0 = next stored-setting writes are kept

// active arm config: loop() only
uint8_t armIds[ARM_MAX];
uint8_t armCount = 0;

// set while decoding a packet, applied later in the same loop() pass (everything runs in loop() now)
bool armHasPending = false;
bool armStopPending = false;                                 // freeze arm servos where they are
uint8_t armStopMask = 0;                                     // bit i = armIds[i]; 0 = every servo (e-stop)
bool armPendingGrip = false;                                 // ARM_GRIP: close-until-grip after the move
long armPendingN = 0;
bool armPendingUse[ARM_MAX];
bool armPendingRel[ARM_MAX];                                 // pos is an amount added to where it is now
int16_t armPendingPos[ARM_MAX];
int16_t armPendingSpeed[ARM_MAX];
uint8_t armPendingAcc[ARM_MAX];
long armLastN = -1;                                          // last n accepted; echoed in telemetry

bool armCfgHasPending = false;
uint8_t armCfgPendingIds[ARM_MAX];
uint8_t armCfgPendingCount = 0;
proto::ArmLimit armCfgPendingLim[ARM_MAX];   // 0 / 0 = leave that servo's limits alone
// last config seen, so the once-a-second resend of the same config is ignored
uint8_t armCfgSeenIds[ARM_MAX];
uint8_t armCfgSeenCount = 0;
proto::ArmLimit armCfgSeenLim[ARM_MAX];
bool armCfgSeen = false;

// --- gripper: close until it grips (ARM_GRIP target). Settings come with the arm config (ArmConfigTail). --- //
// gripBegin() starts it after the move is sent; gripPoll() reads the gripper's position + load (registers 56-61)
// every GRIP_READ_MS. |load| >= gripLoad for gripLoadMs while the jaws move less than stallSteps = gripped (the load
// alone is also high while they close on nothing): its torque limit (register 48) is set to the
// average |load| over that time (capped at gripHoldMax) and the goal stays at fully closed, so it keeps squeezing
// with the force it gripped with: shaken open, it pushes back with the same force; it never backs off.
// The next move of the gripper puts the torque limit back to GRIP_FULL_TORQUE first.
// Reaching the target = closed on nothing. A new target that moves the gripper, or a stop that includes it, ends it.
const unsigned long GRIP_READ_MS = 20;
const int16_t GRIP_DONE_STEPS = 15;   // this close to the target = fully closed
int16_t gripLoad = 400;               // fallbacks until the config arrives
uint16_t gripLoadMs = 100;
int16_t gripHoldMax = 800;
const uint16_t GRIP_FULL_TORQUE = 1000;
const uint8_t REG_TORQUE_LIMIT = 48;   // 48-49, RAM: back to the stored max torque at power-up
int8_t gripTorqueLowIdx = -1;         // armIds index whose torque limit is lowered (-1 = none)
uint16_t gripTimeoutMs = 5000;
bool gripActive = false;
uint8_t gripIdx = 0;                  // index into armIds
int16_t gripGoal = 0, gripSpeed = 0;
uint8_t gripAcc = 0;
unsigned long gripStart = 0, gripLastRead = 0, gripHighSince = 0;
bool gripHigh = false;
int16_t gripHighPos = 0;              // where the jaws were when gripHighSince started
bool gripSqueezeHard = false;         // ARM_SQUEEZE came before the grip was done: full torque once it is
long gripHighSum = 0;                 // |load| readings since it went high, for the hold torque
uint16_t gripHighCount = 0;
uint8_t gripState = proto::GRIP_IDLE;

// Arm servo presence: loop() reads one arm servo's position every ARM_CHECK_PERIOD_MS (round robin), with a
// short reply wait so a missing servo costs ARM_CHECK_TIMEOUT_MS, not the usual 20 ms. Sent in Telem.armMissing.
uint8_t armMissing = 0;                       // bit i = armIds[i] gave no reply to its last check
const unsigned long ARM_CHECK_PERIOD_MS = 250;
const uint32_t ARM_CHECK_TIMEOUT_MS = 3;      // a reply at 1 Mbaud takes well under 1 ms
const uint32_t SERVO_RX_TIMEOUT_MS = 20;      // the library default, restored after each check
int16_t gripLastLoad = 0;
int16_t gripStopPos = proto::GRIP_POS_UNKNOWN;   // where the last grip ended (telemetry gripPos)

// --- stall watch: each servo given a goal is read in turn until it gets there. No stallSteps closer for stallMs:
// high load = torque cut (armStalled, limp until its next pose), low load = only reported (armShort). --- //
int16_t stallLoad = 700;                 // fallbacks until the config arrives
uint16_t stallMs = 500;                  // 0 = watch off
int16_t stallSteps = 30;
const int16_t ARM_GOAL_DONE_STEPS = 20;  // this close to the goal = arrived
const unsigned long ARM_WATCH_READ_MS = 15;   // one servo read per this, round robin over the watched servos
bool armWatching[ARM_MAX];
int16_t armWatchGoal[ARM_MAX];
int16_t armWatchBest[ARM_MAX];           // closest it has got (steps from the goal), -1 = not read yet
unsigned long armWatchProgressAt[ARM_MAX];
uint8_t armStalled = 0;                  // bit i = armIds[i] torque cut by the stall watch
uint8_t armShort = 0;                    // bit i = armIds[i] stopped short with low load

// --- velocity mode (ARM_SPIN / ARM_SPIN_STOP) --- //
enum SpinState : uint8_t { SPIN_OFF = 0, SPIN_ON = 1, SPIN_STOPPING = 2 };
uint8_t armSpinState[ARM_MAX];
unsigned long armSpinStopAt[ARM_MAX];
const uint8_t SPIN_STOP_ACC = 250;           // braking
const unsigned long SPIN_STOP_SETTLE_MS = 300;   // after speed 0, before reading where it stopped
bool armPendingSpin = false, armPendingSpinStop = false;
bool armPendingSqueeze = false;   // ARM_SQUEEZE: full torque on the gripper, goal unchanged

// --- manual mode (ARM_MANUAL): the goal is the end of the joint's range, the PC sends a stop when the stick is let
// go. No packets for MANUAL_LINK_LOST_MS = that stop can't come, so the robot freezes those servos itself. --- //
const unsigned long MANUAL_LINK_LOST_MS = 300;
const unsigned long MANUAL_FREEZE_RETRY_MS = 100;   // a servo that didn't answer the freeze is tried again
bool armPendingManual = false;
uint8_t armManualMask = 0;                // bit i = armIds[i] is on its way to a manual goal

// --- start-relative servos (ArmConfigTail.startRelMask): positions are steps from where the servo was at the PC
// script's start. Read again whenever startToken changes. --- //
uint8_t armStartRelMask = 0;
uint16_t armStartToken = 0;
uint8_t armStartKnown = 0;                // bit i = armStartPos[i] has been read for this token
int16_t armStartPos[ARM_MAX];
bool armStartCapturePending = false;
const unsigned long ARM_START_RETRY_MS = 500;

// --- uncap (ARM_UNCAP): the robot unscrews the cap on its own, see proto::UncapParams --- //
enum CapPhase : uint8_t { CAP_OFF = 0, CAP_SPIN = 1, CAP_RELEASE = 2, CAP_PUSH = 3, CAP_LIFT = 4 };
CapPhase capPhase = CAP_OFF;
proto::UncapParams cap;                  // settings of the uncap in progress
proto::UncapParams capPendingParams;
bool capPending = false;
uint8_t capState = proto::CAP_IDLE;      // Telem.capState
uint8_t capTries = 0;
bool capLidOff = false;
bool capProbing = false;
int16_t capProbeFrom = 0, capLidOffAt = 0, capWristGoal = 0, capLastU = 0;
bool capHaveU = false;
long capTurned = 0;                      // uncapper steps this phase, unwrapped across the 0/4095 wrap
unsigned long capStartMs = 0, capPhaseMs = 0, capNextProbeMs = 0, capProbeMs = 0, capHighSince = 0,
              capStallSince = 0, capLastRead = 0;
const unsigned long CAP_READ_MS = 15;
const unsigned long CAP_WRIST_MOVE_MS = 3000;   // push down / lift: give up waiting after this

// --- debug switches (set to false to quieten the serial monitor) --- //
const bool DEBUG_ARM = true;            // DBG counters each second, every config / target received, per-servo values
const bool DEBUG_ARM_POLL = false;      // every ARM_POLL_MS read each arm servo's live state (one read per servo:
                                        // ~1 ms if it answers, ~20 ms if not, so it briefly holds up the drive loop)
const unsigned long ARM_POLL_MS = 2000;
const bool PRINT_IMU = false;           // the "rawYaw: .." line, ~50 per second
const bool PRINT_HEARTBEAT = false;     // "heartbeat from node X", one per ODrive heartbeat

// --- Motor power watch: what each ODrive's spinout check (electrical vs mechanical power) and current-limit check
// see. Every MOTOR_POWER_POLL_MS each ODrive is asked (RTR) for Get_Powers and Get_Iq, one ODrive per
// MOTOR_POWER_POLL_MS / 4 so the TX queue never gets a burst. Replies are also decoded if the ODrives send them
// cyclically (axis0.config.can.powers_msg_rate_ms / iq_msg_rate_ms). The peaks since the last TELEM go to the PC in
// a MOTOR_PWR record. 0 = don't ask. --- //
const uint16_t MOTOR_POWER_POLL_MS = 20;
struct MotorPowerWindow {
    float elecMax, mechAtElecMax, mechMin, elecAtMechMin, iqMax, iqSetAtIqMax;
    uint8_t powerReplies, iqReplies;
};
MotorPowerWindow motorPower[4] = {};
float lastVelCmd[4] = {0, 0, 0, 0};   // as sent with setVelocity (TR / BR are sent negated)
unsigned long lastPowerPollMs = 0;
uint8_t powerPollNext = 0;
void motorPowerPoll();
void motorPowerReply(const CanMsg& msg);
void addMotorPowers(proto::Writer& w);

// debug: what arrived from the PC (printed from loop(), once a second)
uint32_t dbgRxCount = 0, dbgCfgCount = 0, dbgParseErr = 0, dbgArmRx = 0;
int dbgLastLen = 0;
const char *dbgCfgResult = "none yet";   // what armReceiveConfig did with the last config
bool dbgCfgArrived = false;              // set per config record, printed + cleared in armDebugPrint()

// navX2 I2C health. Wire.endTransmission(): 0 ok, 2 address NACK, 4 data NACK / other, 5 timeout (stuck bus,
// often weak pull-ups). After IMU_RECOVER_AFTER failures in a row the bus is cleared and Wire restarted.
const uint8_t IMU_RECOVER_AFTER = 5;
const unsigned long IMU_SETUP_WAIT_MS = 2000;  // ODrive watchdog is 1 s, so setup() keeps feeding them while it waits
bool imuZeroed = false;
uint8_t imuLastErr = 0;                  // last non-zero code (sent in telemetry; 0 once a read succeeds)
uint8_t imuFailStreak = 0;
uint32_t imuErrCount[7] = {0, 0, 0, 0, 0, 0, 0};   // per code (6 = short read), printed once a second when non-zero
uint32_t imuRecoveries = 0;

// Bad reads that still pass I2C (the yaw leaps tens of degrees for a sample or two, then comes back): a yaw that moved
// faster than IMU_MAX_RATE_DPS since the last good read is ignored, unless IMU_CONFIRM_READS reads in a row agree
// (a real turn while the IMU wasn't answering). Short gaps (failed or ignored reads) keep field-oriented drive and
// heading hold on the last good yaw for up to IMU_HOLD_MS; longer than that = robot-oriented until it answers.
const float IMU_MAX_RATE_DPS = 720;      // the robot turns ~300 deg/s flat out
const uint8_t IMU_CONFIRM_READS = 3;
const unsigned long IMU_HOLD_MS = 250;
unsigned long imuLastGoodMs = 0;         // 0 = no good read yet
float imuCandidateYaw = 0;               // the last ignored yaw, for the confirm count
uint8_t imuConfirmCount = 0;
uint32_t imuRejected = 0;                // ignored reads since the last print


void setup() {
    Serial.begin(115200);
    WiFi.mode(WIFI_STA);
    Wire.begin(IMU_SDA, IMU_SCL, 100000); // navX2; add 4.7k pull-ups to 3.3 V (the internal ~45k are too weak)
    Wire.setTimeOut(10);                  // default 50 ms: a stuck bus would stall the 20 ms loop

    rxQueue = xQueueCreate(4, sizeof(RxPacket));   // before ESP-NOW starts delivering

    for ( int i = 0; i < sizeof(imuData); i++ ) {
    imuData[i] = 0;
    }

    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);

    delay(1000);
    Serial.print("mac address: ");
    Serial.println(WiFi.macAddress());

    // --- ESPNOW Setup --- //
    if (esp_now_init() != ESP_OK) {
        Serial.println("Error initializing ESP-NOW");
        return;
    }

    esp_now_set_pmk((uint8_t *)PMK_KEY_STR);

    // Register the master as peer
    memcpy(peerInfo.peer_addr, masterAddress, 6);
    peerInfo.channel = 0;
    // Setting the master device LMK key
    for (uint8_t i = 0; i < 16; i++) {
        peerInfo.lmk[i] = LMK_KEY_STR[i];
    }
    // Set encryption to true
    peerInfo.encrypt = true;

    esp_now_register_recv_cb(OnDataReceive); // always gets data when it receives, calls wtv is the argument on receive
    esp_now_register_send_cb(OnDataSent); // register sending, calls wtv is the argument on send

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("Failed to add peer");
        return;
    }

    esp_now_rate_config_t rateConfig = {};
    rateConfig.phymode = WIFI_PHY_MODE_LR;
    rateConfig.rate = WIFI_PHY_RATE_LORA_500K;
    if (esp_now_set_peer_rate_config(masterAddress, &rateConfig) != ESP_OK) {
        Serial.println("Failed to set peer rate config");
    }

    Serial.println("ESP-NOW Receiver Ready");

    servo.begin();   // start the BusLinker UART here, not in the global constructor (init-order bug)
    armCount = sizeof(ARM_FALLBACK_IDS);
    memcpy(armIds, ARM_FALLBACK_IDS, armCount);
    armTorqueOn();   // arm holds where it is; it only moves once the PC sends a shoulder sequence
    armCheckAll();   // so the first telemetry already says which arm servos answer

    

    // setting up odrive //
    
    // Register callbacks for the heartbeat and encoder feedback messages
    for (int i = 0; i < 4; i++) {
        odrives[i]->onFeedback(onFeedback, &odrv_user_data[i]);
        odrives[i]->onStatus(onHeartbeat, &odrv_user_data[i]);
    }

    // Configure and initialize the CAN bus interface. 
    if (!setupCan()) {
        Serial.println("CAN failed to initialize: reset required");
        while (true); // spin indefinitely
    } else {
        Serial.println("success");
    };

    Serial.println("Waiting for ODrives...");
    float lastPrint = 0;
    while (!receiveHeartbeats()) {
        pumpEvents(can_intf); // keep pumping continuously so the rx queue never overflows
        twai_get_status_info(&canStatus);
        sendTelemetry();

        if (millis() - lastPrint > 500) {
            lastPrint = millis();
            twai_status_info_t s;
            twai_get_status_info(&s);
            Serial.printf("heartbeat TRodrv1 %s TLodrv2 %s BLodrv3 %s BRodrv4 %s | "
                          "missed=%lu overrun=%lu tx_err=%lu rx_err=%lu bus_err=%lu\n",
                          odrv_user_data[0].received_heartbeat ? "yes" : "NO",
                          odrv_user_data[1].received_heartbeat ? "yes" : "NO",
                          odrv_user_data[2].received_heartbeat ? "yes" : "NO",
                          odrv_user_data[3].received_heartbeat ? "yes" : "NO",
                          s.rx_missed_count, s.rx_overrun_count, s.tx_error_counter, s.rx_error_counter, s.bus_error_count);
        }
    }

    Serial.println("found ODrives");
    // Errors from before this boot (WATCHDOG_TIMER_EXPIRED when this board reset or froze): latch them now,
    // because putClosedLoops below clears them on the ODrives, so the PC still gets to see them.
    Serial.printf("reset reason %d\n", (int)esp_reset_reason());
    const uint32_t ODRIVE_INITIALIZING = 0x1;   // set while an ODrive is still starting up: not a fault
    for (int i = 0; i < 4; i++) {
        uint32_t before = odrv_user_data[i].last_heartbeat.Axis_Error & ~ODRIVE_INITIALIZING;
        latchedError[i] |= before;
        if (before) Serial.printf("ODrive %d had error 0x%08lX at boot\n", i + 1, (unsigned long)before);
    }

    // request bus voltage and current (1sec timeout)
    Serial.println("attempting to read bus voltage and current");
    Get_Bus_Voltage_Current_msg_t vbus;
    bool vbusFound = false;
    
    while (!vbusFound) {
        if (!TLodrv2.request(vbus, 1000)) {
            Serial.println("vbus request failed!");
            // spin indefinitely
            vbusFound = false;
        }
        else { 
            vbusFound = true;
        }
    }

    Serial.print("DC voltage [V]: ");
    Serial.println(vbus.Bus_Voltage);
    Serial.print("DC current [A]: ");
    Serial.println(vbus.Bus_Current);

    Serial.println("Enabling closed loop control...");
    while (!putClosedLoops()) {

        for (int i = 0; i < 4; i++) {
            if (odrv_user_data[i].last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
                odrives[i]->clearErrors();
                delay(1);
                odrives[i]->setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
            }
        }
        // Pump events for 150ms. This delay is needed for two reasons;
        // 1. If there is an error condition, such as missing DC power, the ODrive might
        //    briefly attempt to enter CLOSED_LOOP_CONTROL state, so we can't rely
        //    on the first heartbeat response, so we want to receive at least two
        //    heartbeats (100ms default interval).
        // 2. If the bus is congested, the setState command won't get through
        //    immediately but can be delayed.
        for (int i = 0; i < 15; ++i) {
            delay(10);
            pumpEvents(can_intf);
            twai_get_status_info(&canStatus);
            sendTelemetry();
        }
    }

    Serial.println("ODrives running!");

    unsigned long imuWaitStart = millis();
    while (!imuZeroed && millis() - imuWaitStart < IMU_SETUP_WAIT_MS) {
        if (processIMU()) {
            zeroOffset = rawYaw; // for field oriented drive
            imuZeroed = true;
        } else {
            driveTrain_setSpeed(1);
            pumpEvents(can_intf);
            imuDebugPrint();
            sendTelemetry();
            delay(10);
        }
    }
    if (!imuZeroed) {
        Serial.println("IMU not answering: robot oriented drive until it does");
    }
    
}

void loop() {

    pumpEvents(can_intf); // This is required on some platforms to handle incoming feedback CAN messages. This has been found to reduce the number of dropped messages, however it can be removed for applications requiring loop times over 100Hz.
    motorPowerPoll();

    // decode everything the ESP-NOW callback queued (cheap, so it runs every pass, not just every 20 ms)
    RxPacket rx;
    while (xQueueReceive(rxQueue, &rx, 0) == pdTRUE) {
        handlePacket(rx.data, rx.len);
    }

    if (!newDriveCmd && millis() - lastCommandTime < COMMAND_PERIOD_MS) {
         return;
    }
    newDriveCmd = false;
    lastCommandTime = millis();

        
    bool controllerLost = (millis() - lastMessageTime > 1000);
    bool canLost = false;                                      // CAN from any ODrive
    for (int i = 0; i < 4; i++) {
        if (millis() - odrv_user_data[i].last_heartbeat_ms > 1000) {
            canLost = true;
        }
    }

    if (controllerLost || canLost) {
        transVel = 0;
        cmdRot = 0;
    }

    bool imuRead = processIMU();
    bool imuUsable = imuRead || (imuLastGoodMs != 0 && millis() - imuLastGoodMs < IMU_HOLD_MS);
    if (!imuUsable) {
        headingCorrection = 0;
        driveTrain_setSpeed(1); // no yaw for a while: robot oriented drive until the IMU answers again
    } else {
        if (!imuZeroed || (zeroYawCmd && !lastZeroYawCmd)) {
            zeroOffset = rawYaw;
            headingTarget = 0;
            imuZeroed = true;
            Serial.println("rawYaw zeroed");
        }
        lastZeroYawCmd = zeroYawCmd;
        headingCorrection = pidStraighten();
        driveTrain_setSpeed(0, headingCorrection);
    }

    canKeepAlive();

    handleDriveErrors();

    if (DEBUG_ARM) armDebugPrint();
    imuDebugPrint();

    armApplyConfig();   // a new / changed arm config: IDs, angle limits
    armCaptureStart();  // a new PC script start: read the start-relative servos
    armApply();         // send a new arm target, if one arrived
    armManualLinkCheck();   // manual mode: PC gone quiet, freeze what it was moving
    gripPoll();         // close-until-grip in progress: read the gripper load
    armHealthCheck();   // one arm servo presence check every ARM_CHECK_PERIOD_MS
    armWatchPoll();     // stall watch on servos still on their way to a goal
    armSpinPoll();      // finish stopping a spin: hold where it stopped, position mode
    capPoll();          // uncap in progress
    if (DEBUG_ARM_POLL) armDebugPoll();

    sendTelemetry();
}

// --- self-defined functions --- //

// One TELEM record at 20 Hz (74 B packet), not one packet per CAN feedback frame. Called from loop() and from
// setup()'s waits, so the PC sees a robot stuck waiting for the ODrives (odrvSilent, canState) instead of silence.
void sendTelemetry() {
    if (millis() - lastTelemetry < 50) return;
    lastTelemetry = millis();
    proto::Telem t;
    for (int i = 0; i < 4; i++) {
        t.vel[i] = odrv_user_data[i].last_feedback.Vel_Estimate;
        t.err[i] = (uint32_t)latchedError[i];
        t.state[i] = (uint8_t)odrv_user_data[i].last_heartbeat.Axis_State;
    }
    t.hdgTarget = headingTarget;
    t.yaw = currentYaw;
    t.corr = headingCorrection;
    t.armAckN = armLastN < 0 ? 0 : (uint16_t)armLastN;
    t.rxDropped = rxDropped;
    t.imuErr = imuLastErr;
    t.canState = (uint8_t)canStatus.state;
    t.canBusOffs = canBusOffCount;
    t.canTxErr = canStatus.tx_error_counter > 255 ? 255 : (uint8_t)canStatus.tx_error_counter;
    t.canRxErr = canStatus.rx_error_counter > 255 ? 255 : (uint8_t)canStatus.rx_error_counter;
    t.canBusErr = canStatus.bus_error_count;
    t.gripState = gripState;
    t.gripLoad = gripLastLoad;
    bool gripFromStart = gripIdx < armCount && (armStartRelMask & armStartKnown & (1 << gripIdx));
    t.gripPos = (gripStopPos == proto::GRIP_POS_UNKNOWN || !gripFromStart) ? gripStopPos
                : (int16_t)(gripStopPos - armStartPos[gripIdx]);
    t.uptimeMs = millis();
    t.resetReason = (uint8_t)esp_reset_reason();
    t.armMissing = armMissing & (uint8_t)((1u << armCount) - 1);
    t.armStalled = armStalled;
    t.armShort = armShort;
    t.armMoving = 0;
    for (uint8_t i = 0; i < armCount; i++) if (armWatching[i]) t.armMoving |= 1 << i;
    t.capState = capState;
    t.capTries = capTries;
    t.odrvSilent = 0;
    for (int i = 0; i < 4; i++) {
        if (millis() - odrv_user_data[i].last_heartbeat_ms > 1000) t.odrvSilent |= 1 << i;
    }

    proto::Writer w;
    w.start(txSeq++);
    w.add(proto::TELEM, &t, sizeof(t));
    addMotorPowers(w);
    esp_err_t result = esp_now_send(masterAddress, w.buf, w.len);
    if (result != ESP_OK && result != ESP_ERR_ESPNOW_NO_MEM) {   // NO_MEM: the next one replaces it anyway
        Serial.print("Send error: ");
        Serial.println(esp_err_to_name(result));
    }
}

// Called from loop() for each packet the ESP-NOW callback queued. Records whose length doesn't match their
// type are counted as parse errors and skipped; unknown types are skipped silently (newer PC, older robot).
void handlePacket(const uint8_t *pkt, size_t len) {
    dbgRxCount++;
    dbgLastLen = len;
    bool ok = proto::forEachRecord(pkt, len, [](uint8_t type, const uint8_t *p, size_t n) {
        switch (type) {
        case proto::CMD: {
            if (n != sizeof(proto::Cmd)) { dbgParseErr++; return; }
            proto::Cmd c;
            memcpy(&c, p, sizeof(c));
            transVel = c.transVel;
            transAngle = c.transAngle;
            cmdRot = c.cmdRot;
            zeroYawCmd = c.flags & proto::CMD_ZERO_YAW;
            clearErrorsCmd = c.flags & proto::CMD_CLEAR_ERRORS;
            newDriveCmd = true;
            break;
        }
        case proto::ARM_TGT: {
            if (n < sizeof(proto::ArmTargetHead)) { dbgParseErr++; return; }
            proto::ArmTargetHead h;
            memcpy(&h, p, sizeof(h));
            if (h.flags & proto::ARM_UNCAP) {
                if (n != sizeof(h) + sizeof(proto::UncapParams)) { dbgParseErr++; return; }
            } else if (h.count > ARM_MAX || n != sizeof(h) + h.count * sizeof(proto::ArmServo)) {
                dbgParseErr++;
                return;
            }
            armReceive(h, p + sizeof(h));
            break;
        }
        case proto::ARM_CFG: {
            if (n < 1 || p[0] == 0 || p[0] > ARM_MAX ||
                n != 1 + p[0] * (1 + sizeof(proto::ArmLimit)) + sizeof(proto::ArmConfigTail)) {
                dbgParseErr++;
                dbgCfgResult = "REJECTED: bad length or id count (1..8)";
                dbgCfgArrived = true;
                return;
            }
            dbgCfgCount++;
            proto::ArmLimit lims[ARM_MAX];
            memcpy(lims, p + 1 + p[0], p[0] * sizeof(proto::ArmLimit));
            proto::ArmConfigTail tail;
            memcpy(&tail, p + 1 + p[0] * (1 + sizeof(proto::ArmLimit)), sizeof(tail));
            armReceiveConfig(p + 1, lims, p[0], tail);
            break;
        }
        default:
            break;
        }
    });
    if (!ok) {
        dbgParseErr++;
        rxDropped++;
        return;
    }
    lastMessageTime = millis();
}

// --- motor control functions --- //


void driveTrain_setSpeed(int imuFail, float headingCorrection) {

    if (imuFail) {
        driveAngle = transAngle;
    } else {
        driveAngle = transAngle - ((rawYaw - zeroOffset) * PI / 180); // confirm if i need to rawYaw + zeroOffset instead
    }


    float TLVel = transVel * sin(driveAngle) - cmdRot - headingCorrection;
    float TRVel = transVel * cos(driveAngle) + cmdRot + headingCorrection;
    float BLVel = transVel * cos(driveAngle) - cmdRot - headingCorrection;
    float BRVel = transVel * sin(driveAngle) + cmdRot + headingCorrection;

    lastVelCmd[0] = -TRVel;
    lastVelCmd[1] = TLVel;
    lastVelCmd[2] = BLVel;
    lastVelCmd[3] = -BRVel;
    TRodrv1.setVelocity(lastVelCmd[0]);
    TLodrv2.setVelocity(lastVelCmd[1]);
    BLodrv3.setVelocity(lastVelCmd[2]);
    BRodrv4.setVelocity(lastVelCmd[3]);
};

// --- ESPNOW specific functions --- //

// Runs in the Wi-Fi task: copy and queue only. No parsing, no Serial, no String. loop() decodes.
void OnDataReceive(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
    if (len <= 0 || len > (int)proto::MAX_PACKET || rxQueue == nullptr) {
        rxDropped++;
        return;
    }
    RxPacket rx;
    rx.len = (uint8_t)len;
    memcpy(rx.data, incomingData, len);
    if (xQueueSend(rxQueue, &rx, 0) != pdTRUE) {
        rxDropped++;   // loop() fell behind; the next packet carries a fresh command anyway
    }
}

std::atomic<uint32_t> dbgDeliveryFail{0};   // telemetry packets the master didn't ack (Wi-Fi task; DBG line)

void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    if (status != ESP_NOW_SEND_SUCCESS) {
        dbgDeliveryFail++;   // no Serial here: this runs in the high-priority Wi-Fi task
    }
}

// --- Odrive CAN specific functions --- //

bool setupCan() {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)ESP32_TWAI_TX_PIN,
        (gpio_num_t)ESP32_TWAI_RX_PIN,
        TWAI_MODE_NORMAL
    );
    g_config.rx_queue_len = 128; // default is 5, which overflows with 4 ODrives sending feedback + heartbeats
    g_config.tx_queue_len = 32;  // default is 5: the 4 velocity commands + the power / Iq requests

    twai_timing_config_t t_config;
    switch (CAN_BAUDRATE) {
        case 1000000: t_config = TWAI_TIMING_CONFIG_1MBITS(); break;
        case 250000:  t_config = TWAI_TIMING_CONFIG_250KBITS(); break;
        case 100000:  t_config = TWAI_TIMING_CONFIG_100KBITS(); break;
        default:      t_config = TWAI_TIMING_CONFIG_250KBITS(); break;
    }

    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        return false;
    }

    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
        return false;
    }

    return true;
}

// Called every time a Heartbeat message arrives from the ODrive
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
  odrv_user_data->last_heartbeat_ms = millis();
}

// Called every time a feedback message arrives from the ODrive
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

// Called for every message that arrives on the CAN bus
void onCanMessage(const CanMsg& msg) {
    if ((msg.id & 0x1F) == 0x01) { // heartbeat cmd id; node id is the upper bits
        if (PRINT_HEARTBEAT) Serial.printf("heartbeat from node %lu\n", (unsigned long)(msg.id >> 5));
    }
    motorPowerReply(msg);
    for (auto odrive: odrives) {
        onReceive(msg, *odrive);
    }
}

// Get_Powers / Get_Iq from odrv node 1..4 (TRodrv1..BRodrv4): fold into that ODrive's window.
void motorPowerReply(const CanMsg& msg) {
    uint8_t cmd = msg.id & 0x1F;
    uint32_t node = msg.id >> 5;
    if (node < 1 || node > 4 || msg.len < 8 || (cmd != Get_Powers_msg_t::cmd_id && cmd != Get_Iq_msg_t::cmd_id)) return;
    MotorPowerWindow& w = motorPower[node - 1];
    float a, b;
    memcpy(&a, msg.buffer, 4);
    memcpy(&b, msg.buffer + 4, 4);
    if (cmd == Get_Powers_msg_t::cmd_id) {   // a = electrical, b = mechanical [W]
        if (w.powerReplies == 0 || a > w.elecMax) { w.elecMax = a; w.mechAtElecMax = b; }
        if (w.powerReplies == 0 || b < w.mechMin) { w.mechMin = b; w.elecAtMechMin = a; }
        if (w.powerReplies < 255) w.powerReplies++;
    } else {                                 // a = Iq setpoint, b = Iq measured [A]
        if (w.iqReplies == 0 || fabsf(b) > fabsf(w.iqMax)) { w.iqMax = b; w.iqSetAtIqMax = a; }
        if (w.iqReplies < 255) w.iqReplies++;
    }
}

// One ODrive per call, in turn: RTR for Get_Powers and Get_Iq (they answer with the same ID and the data).
void motorPowerPoll() {
    if (MOTOR_POWER_POLL_MS == 0 || millis() - lastPowerPollMs < MOTOR_POWER_POLL_MS / 4) return;
    lastPowerPollMs = millis();
    uint32_t node = powerPollNext + 1;
    powerPollNext = (powerPollNext + 1) % 4;
    sendMsg(can_intf, (node << 5) | Get_Powers_msg_t::cmd_id, 0, nullptr);
    sendMsg(can_intf, (node << 5) | Get_Iq_msg_t::cmd_id, 0, nullptr);
}

int16_t clampI16(float v) {
    return (int16_t)constrain(lroundf(v), -32767L, 32767L);
}

// MOTOR_PWR record with the peaks since the last call, then start new windows.
void addMotorPowers(proto::Writer& w) {
    proto::MotorPowers mp;
    for (int i = 0; i < 4; i++) {
        const MotorPowerWindow& m = motorPower[i];
        proto::MotorPower& o = mp.m[i];
        o.elecMax = m.powerReplies ? clampI16(m.elecMax) : 0;
        o.mechAtElecMax = m.powerReplies ? clampI16(m.mechAtElecMax) : 0;
        o.mechMin = m.powerReplies ? clampI16(m.mechMin) : 0;
        o.elecAtMechMin = m.powerReplies ? clampI16(m.elecAtMechMin) : 0;
        o.iqMax = m.iqReplies ? clampI16(m.iqMax * 100) : 0;
        o.iqSetAtIqMax = m.iqReplies ? clampI16(m.iqSetAtIqMax * 100) : 0;
        o.velCmd = clampI16(lastVelCmd[i] * 100);
        o.powerReplies = m.powerReplies;
        o.iqReplies = m.iqReplies;
        motorPower[i] = MotorPowerWindow{};
    }
    w.add(proto::MOTOR_PWR, &mp, sizeof(mp));
}

bool receiveHeartbeats() {

        for (int i = 0; i < 4; i++) {
        if (!odrv_user_data[i].received_heartbeat) {
            return false;
        }
    }
    return true;
    /*
    for testing CAN bus in isolation, its using TLodrv2

    if (!odrv_user_data[1].received_heartbeat) {
        Serial.print(String(1));
        Serial.println("failed heartbeat");
        return false;
    }
    return true;
    */
}

bool putClosedLoops() {
    bool allClosed = true;
    for (int i = 0; i < 4; i++) {
        if (odrv_user_data[i].last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
            Serial.printf("node %d not in closed loop\n", i + 1);
            allClosed = false;
        }
    }
    return allClosed;
}

// Called every loop(): restart the CAN controller the moment it goes bus-off (too many bus errors, e.g.
// noise at high motor current), instead of waiting for 1 s of missing heartbeats, by which time the ODrive
// watchdogs (1 s) have already tripped. Prints a line on bus-off, on restart, and once a second while bus
// errors are still being counted, so the serial monitor shows when the bus is struggling.
void canKeepAlive() {
    static unsigned long busOffAt = 0;
    static uint32_t lastBusErr = 0;
    static unsigned long lastErrPrint = 0;
    twai_status_info_t s;
    if (twai_get_status_info(&s) != ESP_OK) return;
    canStatus = s;

    if (s.state == TWAI_STATE_BUS_OFF) {
        busOffAt = millis();
        canBusOffCount++;
        Serial.printf("CAN BUS-OFF: tx_err=%lu rx_err=%lu bus_err=%lu, recovering\n",
                      (unsigned long)s.tx_error_counter, (unsigned long)s.rx_error_counter,
                      (unsigned long)s.bus_error_count);
        twai_initiate_recovery();   // state goes RECOVERING, then STOPPED
    } else if (s.state == TWAI_STATE_STOPPED) {
        if (twai_start() == ESP_OK) {
            Serial.printf("CAN restarted (%lu ms after bus-off)\n", busOffAt ? millis() - busOffAt : 0UL);
        }
        busOffAt = 0;
    } else if (s.state == TWAI_STATE_RUNNING && s.bus_error_count != lastBusErr
               && millis() - lastErrPrint >= 1000) {
        Serial.printf("CAN errors: bus_err=%lu (+%lu) tx_err=%lu rx_err=%lu\n",
                      (unsigned long)s.bus_error_count, (unsigned long)(s.bus_error_count - lastBusErr),
                      (unsigned long)s.tx_error_counter, (unsigned long)s.rx_error_counter);
        lastBusErr = s.bus_error_count;
        lastErrPrint = millis();
    }
}

// latch every ODrive axis error until the PC sends clearErrors
void handleDriveErrors() {
    if (clearErrorsCmd && !lastClearErrorsCmd) {
        for (int i = 0; i < 4; i++) {
            odrives[i]->clearErrors();
            delay(1);
            odrives[i]->setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
            odrv_user_data[i].last_heartbeat.Axis_Error = 0;   // stops the old heartbeat relatching it
            latchedError[i] = 0;
        }
        Serial.println("errors cleared");
    } else {
        for (int i = 0; i < 4; i++) {
            latchedError[i] |= odrv_user_data[i].last_heartbeat.Axis_Error;
        }
    }
    lastClearErrorsCmd = clearErrorsCmd;
}

/* --- IMU-based functions  --- */

// Count an IMU failure by its code; after IMU_RECOVER_AFTER in a row, clear and restart the bus.
void imuFailed(uint8_t code) {
    imuLastErr = code;
    imuErrCount[code <= 6 ? code : 4]++;
    if (++imuFailStreak >= IMU_RECOVER_AFTER) {
        imuFailStreak = 0;
        imuBusRecover();
    }
}

// Free a bus whose SDA is stuck low (a slave mid-byte after a glitch): up to 9 SCL pulses, then a STOP,
// then restart Wire (NXP UM10204 section 3.1.16). Takes well under 1 ms.
void imuBusRecover() {
    imuRecoveries++;
    Wire.end();
    pinMode(IMU_SDA, INPUT_PULLUP);
    pinMode(IMU_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(IMU_SCL, HIGH);
    delayMicroseconds(5);
    for (int i = 0; i < 9 && digitalRead(IMU_SDA) == LOW; i++) {
        digitalWrite(IMU_SCL, LOW);
        delayMicroseconds(5);
        digitalWrite(IMU_SCL, HIGH);
        delayMicroseconds(5);
    }
    // STOP: SDA low -> high while SCL is high
    pinMode(IMU_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(IMU_SDA, LOW);
    delayMicroseconds(5);
    digitalWrite(IMU_SCL, HIGH);
    delayMicroseconds(5);
    digitalWrite(IMU_SDA, HIGH);
    delayMicroseconds(5);
    Wire.begin(IMU_SDA, IMU_SCL, 100000);
    Wire.setTimeOut(10);
}

// Once a second, if anything failed: per-code counts since the last print (no per-failure spam).
void imuDebugPrint() {
    static unsigned long last = 0;
    if (millis() - last < 1000) return;
    last = millis();
    uint32_t total = imuRejected;
    for (int i = 0; i < 7; i++) total += imuErrCount[i];
    if (total == 0) return;
    Serial.printf("IMU I2C errors last 1s: nack(4)=%lu timeout(5)=%lu addr(2)=%lu bus(1/3)=%lu short-read(6)=%lu "
                  "yaw-jump-ignored=%lu  bus recoveries so far=%lu\n",
                  (unsigned long)imuErrCount[4], (unsigned long)imuErrCount[5], (unsigned long)imuErrCount[2],
                  (unsigned long)(imuErrCount[1] + imuErrCount[3]), (unsigned long)imuErrCount[6],
                  (unsigned long)imuRejected, (unsigned long)imuRecoveries);
    for (int i = 0; i < 7; i++) imuErrCount[i] = 0;
    imuRejected = 0;
}

bool processIMU() {
    // point the navX at the rawYaw register and tell it how many bytes we want
    Wire.beginTransmission(NAVX_SENSOR_DEVICE_I2C_ADDRESS_7BIT);
    Wire.write(register_address);
    Wire.write(NUM_BYTES_TO_READ);
    uint8_t code = Wire.endTransmission();   // 0 ok, 2 address NACK, 4 data NACK / other, 5 timeout
    if (code != 0) {
        imuFailed(code);
        return false;
    }

    int received = Wire.requestFrom(NAVX_SENSOR_DEVICE_I2C_ADDRESS_7BIT, NUM_BYTES_TO_READ);
    delay(1);
    if (received != NUM_BYTES_TO_READ) {
        imuFailed(6);   // 6 = short read (our own code, not a Wire one)
        return false;
    }

    int imuBytes = 0;
    while (Wire.available() && imuBytes < NUM_BYTES_TO_READ) {
        imuData[imuBytes] = Wire.read();
        imuBytes++;
    }
    if (imuBytes != NUM_BYTES_TO_READ) {
        imuFailed(6);
        return false;
    }
    imuFailStreak = 0;
    imuLastErr = 0;

    // Decode received imuData to floating-point orientation values
    float yaw = IMURegisters::decodeProtocolSignedHundredthsFloat((char *)&imuData[0]);
    if (!imuYawPlausible(yaw)) {
        imuRejected++;
        return false;
    }
    imuLastGoodMs = millis();
    rawYaw     = yaw;
    pitch   = IMURegisters::decodeProtocolSignedHundredthsFloat((char *)&imuData[2]);
    roll    = IMURegisters::decodeProtocolSignedHundredthsFloat((char *)&imuData[4]);
    heading = IMURegisters::decodeProtocolUnsignedHundredthsFloat((char *)&imuData[6]);
    if (PRINT_IMU) {
        Serial.print("rawYaw:  ");
        Serial.print(rawYaw,2);
        Serial.print("  pitch:  ");
        Serial.print(pitch,2);
        Serial.print("  roll:  ");
        Serial.print(roll,2);
        Serial.print("  heading:  ");
        Serial.print(heading,2);
        Serial.println("");
    }
    return true;
}
// -180..180
float wrapDegrees(float d) {
    while (d > 180) d -= 360;
    while (d < -180) d += 360;
    return d;
}

// False = a yaw jump faster than the robot can turn: ignore it, unless IMU_CONFIRM_READS reads in a row agree.
bool imuYawPlausible(float yaw) {
    if (imuLastGoodMs == 0) return true;
    float dt = min((millis() - imuLastGoodMs) / 1000.0f, 0.1f);   // after a long gap, the confirm count decides
    if (fabsf(wrapDegrees(yaw - rawYaw)) <= IMU_MAX_RATE_DPS * dt + 2) {
        imuConfirmCount = 0;
        return true;
    }
    bool agrees = imuConfirmCount > 0 && fabsf(wrapDegrees(yaw - imuCandidateYaw)) <= IMU_MAX_RATE_DPS * 0.03f;
    imuConfirmCount = agrees ? imuConfirmCount + 1 : 1;
    imuCandidateYaw = yaw;
    if (imuConfirmCount < IMU_CONFIRM_READS) return false;
    imuConfirmCount = 0;
    return true;
}

float pidStraighten() {
    currentYaw = rawYaw - zeroOffset;
    if (currentYaw > 180)  { 
        currentYaw -= 360; 
    }
    if (currentYaw < -180) {
        currentYaw += 360; 
    }

    if (transVel == 0 || cmdRot != 0) { // if stop moving 
        headingTarget = currentYaw;
    }

    float currentError = headingTarget - currentYaw;
    if (currentError > 180)  { 
        currentError -= 360; 
    }
    if (currentError < -180) { 
        currentError += 360; 
        }
    float headingCorrectionOut = KP*currentError + KD*(currentError - pastError);
    pastError = currentError;
    return headingCorrectionOut;
};

/* --- arm functions --- */

// Called from handlePacket for an ARM_TGT record (length already checked): store a new target; armApply()
// sends it later in the same loop() pass. servos = h.count x proto::ArmServo, in ARM_CFG id order.
void armReceive(const proto::ArmTargetHead &h, const uint8_t *servos) {
    long n = h.n;
    if (n == armLastN) return;            // a resend of the target we already have (the PC resends until acked)
    dbgArmRx++;

    if (h.flags & proto::ARM_STOP) {      // drop any target not sent yet, freeze in armApply()
        armHasPending = false;
        armStopPending = true;
        armStopMask = h.useMask;          // 0 = every servo (e-stop)
        armPendingN = n;
        armLastN = n;
        return;
    }

    if (h.flags & proto::ARM_UNCAP) {
        memcpy(&capPendingParams, servos, sizeof(capPendingParams));
        capPending = true;
        armHasPending = false;
        armPendingN = n;
        armLastN = n;
        return;
    }

    for (uint8_t i = 0; i < ARM_MAX; i++) {
        proto::ArmServo s = {0, ARM_DEFAULT_SPEED, ARM_DEFAULT_ACC};   // servos past count: left alone anyway
        if (i < h.count) memcpy(&s, servos + i * sizeof(proto::ArmServo), sizeof(s));
        armPendingUse[i] = i < h.count && (h.useMask & (1 << i));      // bit 0 = "null" = leave that servo alone
        armPendingRel[i] = armPendingUse[i] && (h.relMask & (1 << i));
        armPendingPos[i] = s.pos;
        armPendingSpeed[i] = s.speed;
        armPendingAcc[i] = s.acc;
    }
    armPendingGrip = h.flags & proto::ARM_GRIP;
    armPendingSpin = h.flags & proto::ARM_SPIN;
    armPendingSpinStop = h.flags & proto::ARM_SPIN_STOP;
    armPendingSqueeze = h.flags & proto::ARM_SQUEEZE;
    armPendingManual = h.flags & proto::ARM_MANUAL;
    armPendingN = n;
    armHasPending = true;
    armLastN = n;
}

// Called from loop(): send the newest target to the servos in one broadcast packet.
// sync_write_pos_ex (HX_30HM.cpp:508) writes acc / pos / time / speed correctly and waits for no reply.
void armApply() {
    if (armStopPending) {
        armStopPending = false;
        if (gripActive && (armStopMask == 0 || (armStopMask & (1 << gripIdx)))) {
            gripActive = false;
            gripState = proto::GRIP_IDLE;
        }
        armFreeze(armStopMask);
        return;
    }
    if (capPending) {
        capPending = false;
        capStart(capPendingParams);
        return;
    }
    if (!armHasPending) return;
    if (capPhase != CAP_OFF && (armPendingUse[cap.wristIdx] || armPendingUse[cap.uncapIdx])) {
        Serial.println("uncap: a new goal for the wrist / uncapper, uncap stopped");
        capFinish(proto::CAP_STOPPED);
    }
    if (armPendingSpin || armPendingSpinStop) {
        armHasPending = false;
        for (uint8_t i = 0; i < armCount; i++) {
            if (!armPendingUse[i]) continue;
            if (armPendingSpin) armSpin(i, armPendingSpeed[i], armPendingAcc[i]);
            else armSpinStop(i);
        }
        return;
    }
    if (armPendingSqueeze) {   // no move: the goal stays where the grip left it (fully closed)
        armHasPending = false;
        for (uint8_t i = 0; i < armCount; i++) {
            if (!armPendingUse[i]) continue;
            gripSetTorque(i, GRIP_FULL_TORQUE);
            if (gripActive && i == gripIdx) gripSqueezeHard = true;
            Serial.printf("arm servo %u: squeezing at full torque\n", armIds[i]);
            break;
        }
        return;
    }
    for (uint8_t i = 0; i < armCount; i++) {   // a position goal for a spinning servo: straight back to position mode
        if (armPendingUse[i] && armSpinState[i] != SPIN_OFF) {
            uint8_t sb[2] = {0, 0};
            servo.general_write(armIds[i], REG_GOAL_SPEED_L, sb, 2);
            armSetMode(i, 0);
            armSpinState[i] = SPIN_OFF;
        }
    }
    if (gripActive && armPendingUse[gripIdx]) {   // a new goal for the gripper replaces the grip
        gripActive = false;
        gripState = proto::GRIP_IDLE;
    }
    if (armPendingUse[gripIdx]) gripStopPos = proto::GRIP_POS_UNKNOWN;   // the gripper moves: last grip's stop is stale

    for (uint8_t i = 0; i < armCount; i++) {   // start-relative servo: its start + pos
        if (!armPendingUse[i] || armPendingRel[i] || !(armStartRelMask & (1 << i))) continue;
        if (!(armStartKnown & (1 << i))) {
            armPendingUse[i] = false;
            Serial.printf("arm servo %u: start position not read yet, its goal %d skipped\n", armIds[i], armPendingPos[i]);
            continue;
        }
        armPendingPos[i] = (int16_t)constrain((long)armStartPos[i] + armPendingPos[i], -30719L, 30719L);
    }
    for (uint8_t i = 0; i < armCount; i++) {   // by(...): current position + amount
        if (!armPendingRel[i]) continue;
        int16_t now;
        ServoStatus_t st = servo.read_pos(armIds[i], &now);
        if (st.error_bits.bit_tx || st.error_bits.bit_rx) {
            armPendingUse[i] = false;
            Serial.printf("arm servo %u: no position reply, its by(%d) skipped\n", armIds[i], armPendingPos[i]);
            continue;
        }
        armPendingPos[i] = (int16_t)constrain((long)now + armPendingPos[i], -30719L, 30719L);
    }
    const bool *use = armPendingUse;
    const int16_t *pos = armPendingPos, *speed = armPendingSpeed;
    const uint8_t *acc = armPendingAcc;
    long n = armPendingN;
    armHasPending = false;
    if (gripTorqueLowIdx >= 0 && gripTorqueLowIdx < armCount && use[gripTorqueLowIdx]) {
        gripSetTorque(gripTorqueLowIdx, GRIP_FULL_TORQUE);   // the gripper moves again: full torque back
    }

    int16_t rows[ARM_MAX][4];   // {id, acc, speed, pos}; entry i belongs to armIds[i]
    uint8_t count = 0;
    for (uint8_t i = 0; i < armCount; i++) {
        if (!use[i]) continue;
        rows[count][0] = armIds[i];
        rows[count][1] = acc[i];
        rows[count][2] = speed[i];
        rows[count][3] = pos[i];
        count++;
    }
    for (uint8_t i = 0; i < armCount; i++) {
        if (use[i] && (armStalled & (1 << i))) armTorqueOnServo(i);   // limp after a stall: hold again
    }
    if (count > 0) {
        servo.sync_write_pos_ex(rows, count);
    }
    uint8_t gripWith = armPendingGrip ? gripIdxFor(use) : 0xFF;
    for (uint8_t i = 0; i < armCount; i++) {
        if (!use[i]) continue;
        armShort &= ~(1 << i);
        if (armPendingManual) armManualMask |= 1 << i;
        else armManualMask &= ~(1 << i);
        if (i == gripWith) armWatching[i] = false;   // gripping is meant to stall: gripPoll handles it
        else armWatchStart(i, pos[i]);
    }
    Serial.printf("arm n=%ld: sync_write %u servos\n", n, count);
    if (armPendingGrip) {
        armPendingGrip = false;
        for (uint8_t i = 0; i < armCount; i++) {
            if (use[i]) { gripBegin(i, pos[i], speed[i], acc[i]); break; }
        }
    }
    if (DEBUG_ARM) {
        for (uint8_t i = 0; i < count; i++) {
            Serial.printf("  servo %d -> pos %d  speed %d  acc %d\n", rows[i][0], rows[i][3], rows[i][2], rows[i][1]);
        }
        for (uint8_t i = 0; i < armCount; i++) {
            if (!use[i]) Serial.printf("  servo %u: null in this pose, left alone\n", armIds[i]);
        }
    }
}

// Once a second: what has arrived over ESP-NOW. Each config record also gets its own line.
void armDebugPrint() {
    if (dbgCfgArrived) {
        dbgCfgArrived = false;
        Serial.printf("DBG armcfg #%lu received: %s\n", (unsigned long)dbgCfgCount, (const char *)dbgCfgResult);
    }
    static unsigned long last = 0;
    if (millis() - last < 1000) return;
    last = millis();
    Serial.printf("DBG rx=%lu armcfg=%lu armTargets=%lu parseErr=%lu lastLen=%d cfgSeen=%d armCount=%u ids=[",
                  (unsigned long)dbgRxCount, (unsigned long)dbgCfgCount, (unsigned long)dbgArmRx,
                  (unsigned long)dbgParseErr, dbgLastLen, armCfgSeen, armCount);
    for (uint8_t i = 0; i < armCount; i++) Serial.printf(i ? ",%u" : "%u", armIds[i]);
    Serial.printf("] lastN=%ld rxDropped=%u telemFail=%lu ctrlAge=%lums\n", armLastN, (unsigned)rxDropped,
                  (unsigned long)dbgDeliveryFail, millis() - lastMessageTime);
}

// Every ARM_POLL_MS: read registers 40..66 of each arm servo in one go and print its live state.
void armDebugPoll() {
    static unsigned long last = 0;
    if (millis() - last < ARM_POLL_MS) return;
    last = millis();
    for (uint8_t i = 0; i < armCount; i++) {
        uint8_t r[27];   // r[k] = register 40 + k
        ServoStatus_t s = servo.general_read(armIds[i], 40, r, sizeof(r));
        if (s.error_bits.bit_rx || s.error_bits.bit_tx) {
            Serial.printf("POLL servo %u: NO REPLY (power / wiring / ID?)\n", armIds[i]);
            continue;
        }
        Serial.printf("POLL servo %u: pos %d goal %d torque %u acc %u speed %d lock %u moving %u volt %.1f temp %u err 0x%02X\n",
                      armIds[i],
                      armFromSignMag(r[16] | (r[17] << 8)),   // 56 present position
                      armFromSignMag(r[2] | (r[3] << 8)),     // 42 goal position
                      r[0],                                   // 40 torque switch
                      r[1],                                   // 41 acceleration
                      armFromSignMag(r[6] | (r[7] << 8)),     // 46 motion speed
                      r[15],                                  // 55 lock flag
                      r[26],                                  // 66 moving flag
                      r[22] / 10.0,                           // 62 voltage (0.1 V)
                      r[23],                                  // 63 temperature
                      r[25]);                                 // 65 status: bit0 volt, 1 sensor, 2 temp, 3 current, 4 angle, 5 overload
    }
}

// Stop: read where each arm servo in mask is right now (mask 0 = every servo, the e-stop) and make that its goal,
// so it stops and keeps holding (torque stays on, nothing drops). acc 254 = the hardest deceleration the servo
// allows. A servo that doesn't answer the read is left on its old goal, and the printout says so.
void armFreeze(uint8_t mask) {
    int16_t rows[ARM_MAX][4];
    uint8_t count = 0;
    if (capPhase != CAP_OFF && (mask == 0 || (mask & ((1 << cap.wristIdx) | (1 << cap.uncapIdx))))) {
        capPhase = CAP_OFF;          // the freeze below stops the uncapper and holds the wrist
        capState = proto::CAP_STOPPED;
        Serial.println("uncap: stopped by the arm stop / e-stop");
    }
    for (uint8_t i = 0; i < armCount; i++) {
        if (mask != 0 && !(mask & (1 << i))) continue;
        armWatching[i] = false;
        if (armSpinState[i] != SPIN_OFF) armManualMask &= ~(1 << i);
        if (armSpinState[i] == SPIN_ON) { armSpinStop(i); continue; }
        if (armSpinState[i] == SPIN_STOPPING) continue;
        int16_t pos;
        ServoStatus_t st = servo.read_pos(armIds[i], &pos);
        if (st.error_bits.bit_tx || st.error_bits.bit_rx) {
            Serial.printf("arm E-STOP: servo %u no reply, NOT stopped\n", armIds[i]);
            continue;
        }
        rows[count][0] = armIds[i];
        rows[count][1] = 254;
        rows[count][2] = ARM_DEFAULT_SPEED;
        rows[count][3] = pos;
        count++;
        armManualMask &= ~(1 << i);
    }
    if (count > 0) servo.sync_write_pos_ex(rows, count);
    Serial.printf(mask ? "arm stop: froze %u servos (mask)\n" : "arm E-STOP: froze %u of %u servos\n", count, armCount);
}

void armManualLinkCheck() {
    static unsigned long lastFreeze = 0;
    if (armManualMask == 0 || millis() - lastMessageTime <= MANUAL_LINK_LOST_MS) return;
    if (millis() - lastFreeze < MANUAL_FREEZE_RETRY_MS) return;
    lastFreeze = millis();
    Serial.println("manual mode: no packets from the PC, freezing the joints it was moving");
    armFreeze(armManualMask);
}

// Torque on for every arm servo in the active config, in one broadcast packet (register 40 = 0x28).
void armTorqueOn() {
    uint8_t data[ARM_MAX * 2];
    uint8_t len = 0;
    for (uint8_t i = 0; i < armCount; i++) {
        data[len++] = armIds[i];
        data[len++] = 1;
    }
    if (len > 0) servo.sync_write(REG_TORQUE_ENABLE, data, len, 1);
}

// Called from handlePacket for an ARM_CFG record (length already checked, 1 <= count <= ARM_MAX). Stores the
// PID gains, and queues the IDs / limits for armApplyConfig() only when they differ from the last config
// (it is resent every second).
void armReceiveConfig(const uint8_t *ids, const proto::ArmLimit *lims, uint8_t count, const proto::ArmConfigTail &tail) {
    KP = tail.kp;
    KI = tail.ki;
    KD = tail.kd;
    gripLoad = tail.gripLoad;
    gripLoadMs = tail.gripLoadMs;
    gripHoldMax = tail.gripHoldMax;
    gripTimeoutMs = tail.gripTimeoutMs;
    stallLoad = tail.stallLoad;
    stallMs = tail.stallMs;
    stallSteps = tail.stallSteps;
    armStartRelMask = tail.startRelMask;
    if (tail.startToken != armStartToken) {   // the PC script (re)started: where those servos are now = its start
        armStartToken = tail.startToken;
        armStartKnown = 0;
        armStartCapturePending = true;
    }

    dbgCfgArrived = true;
    uint8_t newIds[ARM_MAX];
    memcpy(newIds, ids, count);
    for (uint8_t i = 0; i < count; i++) {
        bool leaveAlone = lims[i].min == 0 && lims[i].max == 0;
        if (!leaveAlone && lims[i].min >= lims[i].max) {   // min must be below max
            dbgCfgResult = "REJECTED: lim min >= max";
            return;
        }
    }

    bool same = armCfgSeen && count == armCfgSeenCount && memcmp(lims, armCfgSeenLim, count * sizeof(proto::ArmLimit)) == 0
                && memcmp(newIds, armCfgSeenIds, count) == 0;
    if (same) {
        dbgCfgResult = "same as before, ignored (KP/KI/KD updated)";
        return;
    }
    dbgCfgResult = "NEW, queued for loop()";

    memcpy(armCfgSeenIds, newIds, count);
    armCfgSeenCount = count;
    memcpy(armCfgSeenLim, lims, count * sizeof(proto::ArmLimit));
    armCfgSeen = true;

    memcpy(armCfgPendingIds, newIds, count);
    armCfgPendingCount = count;
    memcpy(armCfgPendingLim, lims, count * sizeof(proto::ArmLimit));
    armCfgHasPending = true;
}

// sign in bit 15, magnitude in the rest: the servo's encoding for positions and angle limits
uint16_t armSignMag(int16_t v) {
    return v < 0 ? (uint16_t)(-v) | 0x8000 : (uint16_t)v;
}

int16_t armFromSignMag(uint16_t raw) {
    return (raw & 0x8000) ? -(int16_t)(raw & 0x7FFF) : (int16_t)raw;
}

// Called from loop(): switch to a new config, torque on, and save the angle limits in any servo whose stored
// limits differ (unlock 0x37, write 9-12, lock). Saved limits apply at once. Only runs when the config changed,
// so there is no flash wear from the once-a-second resend.
void armApplyConfig() {
    if (!armCfgHasPending) return;

    uint8_t ids[ARM_MAX];
    uint8_t count;
    proto::ArmLimit lims[ARM_MAX];
    memcpy(ids, armCfgPendingIds, armCfgPendingCount);
    count = armCfgPendingCount;
    memcpy(lims, armCfgPendingLim, count * sizeof(proto::ArmLimit));
    armCfgHasPending = false;

    memcpy(armIds, ids, count);
    armCount = count;
    for (uint8_t i = 0; i < ARM_MAX; i++) armWatching[i] = false;
    for (uint8_t i = 0; i < ARM_MAX; i++) armSpinState[i] = SPIN_OFF;
    armStalled = armShort = armManualMask = 0;   // the bits follow the new id order
    Serial.printf("arm config: %u servos, limits:", count);
    for (uint8_t i = 0; i < count; i++) {
        if (lims[i].min == 0 && lims[i].max == 0) Serial.printf(" %u left alone", ids[i]);
        else Serial.printf(" %u %d..%d", ids[i], lims[i].min, lims[i].max);
    }
    Serial.println();
    armTorqueOn();
    armCheckAll();   // the armMissing bits follow the new id order
    for (uint8_t i = 0; i < count; i++) {   // velocity mode is saved in the servo: a reboot mid-spin leaves it on
        uint8_t mode = 0;
        ServoStatus_t st = servo.general_read(ids[i], REG_MODE, &mode, 1);
        if (st.error_bits.bit_rx || st.error_bits.bit_tx || mode == 0) continue;
        uint8_t zero[2] = {0, 0};
        servo.general_write(ids[i], REG_GOAL_SPEED_L, zero, 2);
        armSpinState[i] = SPIN_ON;
        armSpinStop(i);   // armSpinPoll holds it where it stops and switches to position mode
        Serial.printf("arm servo %u was left in velocity mode: stopping it\n", ids[i]);
    }
    if (DEBUG_ARM) {
        Serial.print("  ids:");
        for (uint8_t i = 0; i < count; i++) Serial.printf(" %u", ids[i]);
        Serial.printf("   torque-on broadcast sent   KP %.3f KI %.3f KD %.3f\n", KP, KI, KD);
    }

    for (uint8_t i = 0; i < count; i++) {
        if (lims[i].min == 0 && lims[i].max == 0) continue;   // not in SERVO_LIMITS: its stored limits stay
        int16_t lim[2] = {lims[i].min, lims[i].max};
        uint16_t mn = armSignMag(lim[0]), mx = armSignMag(lim[1]);
        uint8_t want[4] = {(uint8_t)(mn & 0xFF), (uint8_t)(mn >> 8), (uint8_t)(mx & 0xFF), (uint8_t)(mx >> 8)};
        uint8_t have[4] = {0, 0, 0, 0};
        ServoStatus_t s = servo.general_read(ids[i], REG_ANGLE_LIMITS, have, 4);
        if (s.error_bits.bit_rx || s.error_bits.bit_tx) {
            Serial.printf("arm limits servo %u: no reply, left alone\n", ids[i]);
            continue;
        }
        if (memcmp(have, want, 4) == 0) {   // already right: no write
            if (DEBUG_ARM) Serial.printf("arm limits servo %u: already %d..%d, no write\n", ids[i], lim[0], lim[1]);
            continue;
        }

        uint8_t unlock = 0, lock = 1;
        servo.general_write(ids[i], REG_LOCK, &unlock, 1);
        servo.general_write(ids[i], REG_ANGLE_LIMITS, want, 4);
        servo.general_write(ids[i], REG_LOCK, &lock, 1);
        Serial.printf("arm limits servo %u: was %d..%d, now %d..%d\n", ids[i],
                      armFromSignMag(have[0] | (have[1] << 8)), armFromSignMag(have[2] | (have[3] << 8)),
                      lim[0], lim[1]);
    }
}

// Called from loop(): read the start-relative servos once per startToken (retried until each one answers).
void armCaptureStart() {
    static unsigned long lastTry = 0;
    if (!armStartCapturePending || armCfgHasPending || millis() - lastTry < ARM_START_RETRY_MS) return;
    lastTry = millis();
    bool missing = false;
    for (uint8_t i = 0; i < armCount; i++) {
        if (!(armStartRelMask & (1 << i)) || (armStartKnown & (1 << i))) continue;
        int16_t pos;
        ServoStatus_t st = servo.read_pos(armIds[i], &pos);
        if (st.error_bits.bit_tx || st.error_bits.bit_rx) {
            missing = true;
            Serial.printf("arm servo %u: no position reply, start not stored yet (its moves are skipped)\n", armIds[i]);
            continue;
        }
        armStartPos[i] = pos;
        armStartKnown |= 1 << i;
        Serial.printf("arm servo %u: start position %d (its poses are steps from here)\n", armIds[i], pos);
    }
    armStartCapturePending = missing;
}

// --- gripper: close until it grips --- //

// Called from armApply() right after the move towards goal (fully closed) was sent.
void gripBegin(uint8_t idx, int16_t goal, int16_t speed, uint8_t acc) {
    int16_t pos;
    ServoStatus_t st = servo.read_pos(armIds[idx], &pos);
    if (st.error_bits.bit_tx || st.error_bits.bit_rx) {
        gripState = proto::GRIP_NO_REPLY;
        Serial.printf("grip servo %u: no reply, closing without load check\n", armIds[idx]);
        return;
    }
    gripIdx = idx;
    gripGoal = goal;
    gripSpeed = speed;
    gripAcc = acc;
    gripStart = gripLastRead = millis();
    gripHigh = false;
    gripSqueezeHard = false;
    gripLastLoad = 0;
    gripActive = true;
    gripState = proto::GRIP_CLOSING;
    Serial.printf("grip servo %u: closing %d -> %d (load %d for %u ms)\n", armIds[idx], pos, goal, gripLoad, gripLoadMs);
}

// The goal stays at fully closed, so it keeps squeezing.
void gripDone(int16_t pos) {
    long hold = constrain(gripHighSum / gripHighCount, 0L, (long)constrain(gripHoldMax, 0, 1000));
    if (gripSqueezeHard) hold = GRIP_FULL_TORQUE;
    gripSetTorque(gripIdx, (uint16_t)hold);
    gripActive = false;
    gripState = proto::GRIP_GRIPPED;
    gripStopPos = pos;
    Serial.printf("grip servo %u: gripped at %d (load %d), squeezing with torque %ld\n", armIds[gripIdx], pos,
                  gripLastLoad, hold);
}

// Called every loop(): one read every GRIP_READ_MS while a grip is running (~1 ms if the servo answers).
void gripPoll() {
    if (!gripActive || millis() - gripLastRead < GRIP_READ_MS) return;
    gripLastRead = millis();
    uint8_t r[6];   // 56-57 position, 58-59 speed, 60-61 load
    ServoStatus_t s = servo.general_read(armIds[gripIdx], 56, r, sizeof(r));
    unsigned long now = millis();
    if (s.error_bits.bit_rx || s.error_bits.bit_tx) {
        if (now - gripStart >= gripTimeoutMs) {
            gripActive = false;
            gripState = proto::GRIP_NO_REPLY;
            Serial.printf("grip servo %u: no reply, gave up\n", armIds[gripIdx]);
        }
        return;
    }
    int16_t pos = armFromSignMag(r[0] | (r[1] << 8));
    uint16_t raw = r[4] | (r[5] << 8);
    int16_t load = (raw & 0x400) ? -(int16_t)(raw & 0x3FF) : (int16_t)(raw & 0x3FF);   // sign in bit 10
    gripLastLoad = load;

    if (abs(load) >= gripLoad) {
        if (!gripHigh || abs(pos - gripHighPos) >= stallSteps) {
            gripHigh = true;
            gripHighSince = now;
            gripHighPos = pos;
            gripHighSum = 0;
            gripHighCount = 0;
        }
        gripHighSum += abs(load);
        gripHighCount++;
        if (now - gripHighSince >= gripLoadMs) {
            gripDone(pos);
            return;
        }
    } else {
        gripHigh = false;
    }
    if (abs(pos - gripGoal) <= GRIP_DONE_STEPS) {
        gripActive = false;
        gripState = proto::GRIP_EMPTY;
        gripStopPos = pos;
        Serial.printf("grip servo %u: fully closed, nothing gripped\n", armIds[gripIdx]);
        return;
    }
    if (now - gripStart >= gripTimeoutMs) {
        if (gripHigh) {   // still pushing on something that gives slowly (a squashing bottle)
            gripDone(pos);
            return;
        }
        gripHoldAt(pos);
        gripState = proto::GRIP_TIMEOUT;
        gripStopPos = pos;
        Serial.printf("grip servo %u: no grip after %u ms, holding %d\n", armIds[gripIdx], gripTimeoutMs, pos);
    }
}

// Torque limit (register 48-49) of armIds[idx]. Remembers a lowered one so the next gripper move restores it.
void gripSetTorque(uint8_t idx, uint16_t torque) {
    uint8_t b[2] = {(uint8_t)(torque & 0xFF), (uint8_t)(torque >> 8)};
    servo.general_write(armIds[idx], REG_TORQUE_LIMIT, b, 2);
    gripTorqueLowIdx = torque < GRIP_FULL_TORQUE ? (int8_t)idx : -1;
}

void gripHoldAt(int16_t pos) {
    int16_t row[1][4] = {{(int16_t)armIds[gripIdx], (int16_t)gripAcc, gripSpeed, pos}};
    servo.sync_write_pos_ex(row, 1);
    gripActive = false;
}

// Read armIds[idx]'s position as a presence check; prints when it stops or starts answering.
void armCheckServo(uint8_t idx) {
    int16_t pos;
    servo.set_rx_timeout(ARM_CHECK_TIMEOUT_MS);
    ServoStatus_t st = servo.read_pos(armIds[idx], &pos);
    servo.set_rx_timeout(SERVO_RX_TIMEOUT_MS);
    bool missing = st.error_bits.bit_tx || st.error_bits.bit_rx;
    uint8_t bit = 1 << idx;
    if (missing != ((armMissing & bit) != 0)) {
        Serial.printf(missing ? "arm servo %u NOT ANSWERING (BusLinker wiring / power / servo ID)\n"
                              : "arm servo %u answering\n", armIds[idx]);
    }
    armMissing = missing ? (armMissing | bit) : (armMissing & ~bit);
}

void armCheckAll() {
    armMissing = 0;
    for (uint8_t i = 0; i < armCount; i++) armCheckServo(i);
    Serial.print("arm servos:");
    for (uint8_t i = 0; i < armCount; i++) Serial.printf(" %u %s", armIds[i], (armMissing >> i) & 1 ? "MISSING" : "ok");
    Serial.println();
}

// Called every loop(): checks the next arm servo every ARM_CHECK_PERIOD_MS. Skipped while a grip is closing,
// so gripPoll() keeps its read rate.
void armHealthCheck() {
    static unsigned long lastCheck = 0;
    static uint8_t next = 0;
    if (armCount == 0 || gripActive || millis() - lastCheck < ARM_CHECK_PERIOD_MS) return;
    lastCheck = millis();
    if (next >= armCount) next = 0;
    armCheckServo(next++);
}

// --- stall watch --- //

// The servo armApply() grips with: the first one in the target (same rule as its gripBegin call).
uint8_t gripIdxFor(const bool *use) {
    for (uint8_t i = 0; i < armCount; i++) if (use[i]) return i;
    return 0xFF;
}

void armTorqueOnServo(uint8_t idx) {
    uint8_t on = 1;
    servo.general_write(armIds[idx], REG_TORQUE_ENABLE, &on, 1);
    armStalled &= ~(1 << idx);
    Serial.printf("stall watch servo %u: torque back on for its new goal\n", armIds[idx]);
}

void armWatchStart(uint8_t idx, int16_t goal) {
    armWatching[idx] = true;   // also tells the PC when it has arrived (Telem.armMoving)
    armWatchGoal[idx] = goal;
    armWatchBest[idx] = -1;
    armWatchProgressAt[idx] = millis();
}

// Called every loop(): reads the next watched servo's position + load (registers 56-61) every ARM_WATCH_READ_MS.
// Skipped while a grip is closing, so gripPoll() keeps the bus.
void armWatchPoll() {
    static unsigned long lastRead = 0;
    static uint8_t next = 0;
    if (gripActive || armCount == 0 || millis() - lastRead < ARM_WATCH_READ_MS) return;
    uint8_t idx = 0xFF;
    for (uint8_t k = 0; k < armCount; k++) {
        uint8_t i = (next + k) % armCount;
        if (armWatching[i]) { idx = i; break; }
    }
    if (idx == 0xFF) return;
    next = idx + 1;
    lastRead = millis();

    uint8_t r[6];   // 56-57 position, 58-59 speed, 60-61 load
    ServoStatus_t st = servo.general_read(armIds[idx], REG_PRESENT_POSITION_L, r, sizeof(r));
    if (st.error_bits.bit_rx || st.error_bits.bit_tx) return;   // armHealthCheck reports missing servos
    unsigned long now = millis();
    int16_t pos = armFromSignMag(r[0] | (r[1] << 8));
    uint16_t raw = r[4] | (r[5] << 8);
    int16_t load = (raw & 0x400) ? -(int16_t)(raw & 0x3FF) : (int16_t)(raw & 0x3FF);   // sign in bit 10
    int16_t dist = abs(armWatchGoal[idx] - pos);

    if (dist <= ARM_GOAL_DONE_STEPS) {
        armWatching[idx] = false;
        return;
    }
    if (armWatchBest[idx] < 0 || dist <= armWatchBest[idx] - stallSteps) {
        armWatchBest[idx] = dist;
        armWatchProgressAt[idx] = now;
        return;
    }
    if (stallMs == 0 || now - armWatchProgressAt[idx] < stallMs) return;

    armWatching[idx] = false;
    if (abs(load) >= stallLoad) {
        uint8_t off = 0;
        servo.general_write(armIds[idx], REG_TORQUE_ENABLE, &off, 1);
        armStalled |= 1 << idx;
        Serial.printf("STALL servo %u: stuck at %d (goal %d) with load %d for %u ms: TORQUE CUT\n", armIds[idx], pos,
                      armWatchGoal[idx], load, stallMs);
    } else {
        armShort |= 1 << idx;
        Serial.printf("stall watch servo %u: stopped at %d, short of goal %d (load %d, low): left on\n", armIds[idx],
                      pos, armWatchGoal[idx], load);
    }
}

// --- velocity mode --- //

// Register 33 (0 = position, 1 = velocity). Torque off while it changes (the servo may refuse while driving).
// Saved write, like the bench bridge's set_mode.
void armSetMode(uint8_t idx, uint8_t mode) {
    uint8_t off = 0, on = 1, unlock = 0, lock = 1;
    servo.general_write(armIds[idx], REG_TORQUE_ENABLE, &off, 1);
    servo.general_write(armIds[idx], REG_LOCK, &unlock, 1);
    servo.general_write(armIds[idx], REG_MODE, &mode, 1);
    servo.general_write(armIds[idx], REG_LOCK, &lock, 1);
    servo.general_write(armIds[idx], REG_TORQUE_ENABLE, &on, 1);
}

void armSpin(uint8_t idx, int16_t speed, uint8_t acc) {
    armWatching[idx] = false;
    uint16_t s = armSignMag(constrain(speed, -3400, 3400));
    uint8_t sb[2] = {(uint8_t)(s & 0xFF), (uint8_t)(s >> 8)}, zero[2] = {0, 0};
    if (armSpinState[idx] != SPIN_ON) {
        servo.general_write(armIds[idx], REG_GOAL_SPEED_L, zero, 2);   // speed 0 before the switch
        armSetMode(idx, 1);
    }
    servo.general_write(armIds[idx], REG_ACC, &acc, 1);
    servo.general_write(armIds[idx], REG_GOAL_SPEED_L, sb, 2);
    armSpinState[idx] = SPIN_ON;
    Serial.printf("spin servo %u: velocity mode, speed %d (acc %u)\n", armIds[idx], speed, acc);
}

// Brake now; armSpinPoll() finishes once it has stopped (no waiting here, the drive keeps running).
void armSpinStop(uint8_t idx) {
    if (armSpinState[idx] != SPIN_ON) return;
    uint8_t acc = SPIN_STOP_ACC, zero[2] = {0, 0};
    servo.general_write(armIds[idx], REG_ACC, &acc, 1);
    servo.general_write(armIds[idx], REG_GOAL_SPEED_L, zero, 2);
    armSpinState[idx] = SPIN_STOPPING;
    armSpinStopAt[idx] = millis();
    Serial.printf("spin servo %u: stopping\n", armIds[idx]);
}

// A stopped spin: make where it stopped the goal (register 42 only, so it doesn't drive back to an old goal),
// then position mode.
void armSpinPoll() {
    for (uint8_t i = 0; i < armCount; i++) {
        if (armSpinState[i] != SPIN_STOPPING || millis() - armSpinStopAt[i] < SPIN_STOP_SETTLE_MS) continue;
        int16_t pos;
        ServoStatus_t st = servo.read_pos(armIds[i], &pos);
        if (st.error_bits.bit_tx || st.error_bits.bit_rx) {
            Serial.printf("spin servo %u: no position reply, back to position mode on its old goal\n", armIds[i]);
        } else {
            uint16_t g = armSignMag(pos);
            uint8_t gb[2] = {(uint8_t)(g & 0xFF), (uint8_t)(g >> 8)};
            servo.general_write(armIds[i], REG_GOAL_POSITION_L, gb, 2);
        }
        armSetMode(i, 0);
        armSpinState[i] = SPIN_OFF;
        Serial.printf("spin servo %u: stopped, holding at %d, position mode\n", armIds[i], pos);
    }
}

// --- uncap --- //

void capWristTo(int16_t goal, int16_t speed) {
    int16_t row[1][4] = {{armIds[cap.wristIdx], ARM_DEFAULT_ACC, speed, goal}};
    armWatching[cap.wristIdx] = false;
    servo.sync_write_pos_ex(row, 1);
    capWristGoal = goal;
}

void capStart(const proto::UncapParams &c) {
    if (c.wristIdx >= armCount || c.uncapIdx >= armCount || c.wristIdx == c.uncapIdx) {
        Serial.printf("uncap: wrist / uncapper index %u / %u not in the arm config: not started\n", c.wristIdx,
                      c.uncapIdx);
        capState = proto::CAP_STOPPED;
        return;
    }
    cap = c;
    armWatching[cap.wristIdx] = false;
    armSpin(cap.uncapIdx, cap.speed, cap.acc);
    unsigned long now = millis();
    capPhase = CAP_SPIN;
    capState = proto::CAP_RUNNING;
    capTries = 0;
    capLidOff = false;
    capProbing = false;
    capHaveU = false;
    capTurned = 0;
    capStartMs = capPhaseMs = now;
    capNextProbeMs = now + cap.probeEveryMs;
    capStallSince = 0;
    Serial.printf("uncap: unscrewing at %d, %s\n", cap.speed, cap.detect ? "lift checks on" : "spinning set turns");
}

// End of the uncap. Lid off / turns done have already let go; jammed / timeout / stopped just stop the uncapper
// (the cap stays held) and put the wrist back where its lift try started.
void capFinish(uint8_t result) {
    if (armSpinState[cap.uncapIdx] == SPIN_ON) armSpinStop(cap.uncapIdx);
    if (capPhase == CAP_SPIN && capProbing) capWristTo(capProbeFrom, cap.probeSpeed);
    capPhase = CAP_OFF;
    capState = result;
    Serial.printf("uncap: done, state %u after %u tries\n", result, capTries);
}

void capRelease() {
    capPhase = CAP_RELEASE;
    capPhaseMs = millis();
    capTurned = 0;
    armSpin(cap.uncapIdx, -cap.speed, cap.acc);   // already in velocity mode: just turns the other way
}

void capPoll() {
    if (capPhase == CAP_OFF || millis() - capLastRead < CAP_READ_MS) return;
    capLastRead = millis();
    uint8_t w[6], u[6];   // 56-57 position, 58-59 speed, 60-61 load
    ServoStatus_t sw = servo.general_read(armIds[cap.wristIdx], REG_PRESENT_POSITION_L, w, sizeof(w));
    ServoStatus_t su = servo.general_read(armIds[cap.uncapIdx], REG_PRESENT_POSITION_L, u, sizeof(u));
    unsigned long now = millis();
    if (now - capStartMs >= (unsigned long)cap.timeoutMs + cap.releaseTimeoutMs + 2 * CAP_WRIST_MOVE_MS + 2000) {
        capFinish(proto::CAP_TIMEOUT);   // a servo stopped answering: don't run forever
        return;
    }
    if (sw.error_bits.bit_rx || sw.error_bits.bit_tx || su.error_bits.bit_rx || su.error_bits.bit_tx) return;
    int16_t wpos = armFromSignMag(w[0] | (w[1] << 8));
    uint16_t wraw = w[4] | (w[5] << 8), uraw = u[4] | (u[5] << 8);
    int16_t wload = (wraw & 0x400) ? -(int16_t)(wraw & 0x3FF) : (int16_t)(wraw & 0x3FF);
    int16_t uload = (uraw & 0x400) ? -(int16_t)(uraw & 0x3FF) : (int16_t)(uraw & 0x3FF);
    int16_t upos = armFromSignMag(u[0] | (u[1] << 8));
    if (capHaveU) {
        int16_t d = upos - capLastU;
        capTurned += d > 2048 ? d - 4096 : d < -2048 ? d + 4096 : d;
    }
    capLastU = upos;
    capHaveU = true;
    long turnsX100 = labs(capTurned) * 100 / 4096;

    if (capPhase == CAP_SPIN) {
        if (now - capStartMs >= cap.timeoutMs) {
            Serial.printf("uncap: lid still on after %u ms (%u tries)\n", cap.timeoutMs, capTries);
            capFinish(proto::CAP_TIMEOUT);
            return;
        }
        if (cap.stallMs > 0 && abs(uload) >= cap.stallLoad) {
            if (capStallSince == 0) capStallSince = now;
            else if (now - capStallSince >= cap.stallMs) {
                Serial.printf("uncap: uncapper load %d for %u ms: jammed\n", uload, cap.stallMs);
                capFinish(proto::CAP_JAMMED);
                return;
            }
        } else {
            capStallSince = 0;
        }
        if (!cap.detect) {
            if (turnsX100 >= cap.capTurnsX100) capRelease();
            return;
        }
        if (!capProbing) {
            if (now >= capNextProbeMs && turnsX100 >= cap.minTurnsX100) {
                capTries++;
                capProbing = true;
                capProbeFrom = wpos;
                capProbeMs = now;
                capHighSince = 0;
                capWristTo(wpos + cap.probeRange, cap.probeSpeed);
            }
            return;
        }
        int16_t moved = wpos - capProbeFrom;
        if (abs(wload) >= cap.probeLoad) {
            if (capHighSince == 0) capHighSince = now;
        } else {
            capHighSince = 0;
        }
        bool capOn = capHighSince != 0 && now - capHighSince >= cap.probeLoadMs;
        if (!capOn && moved >= cap.lidFreeSteps && abs(wload) < cap.probeLoad) {
            Serial.printf("uncap: try %u moved %d up with load %d: lid off\n", capTries, moved, wload);
            capLidOff = true;
            capLidOffAt = wpos;
            capProbing = false;
            capRelease();
            return;
        }
        bool noAnswer = now - capProbeMs > (unsigned long)cap.probeRange * 1000UL / max((int)cap.probeSpeed, 1) + 1000;
        if (capOn || noAnswer) {
            Serial.printf("uncap: try %u %s (moved %d, load %d), back down\n", capTries,
                          capOn ? "cap still on" : "no answer", moved, wload);
            capWristTo(capProbeFrom, cap.probeSpeed);
            capProbing = false;
            capNextProbeMs = now + cap.probeEveryMs;
        }
        return;
    }
    if (capPhase == CAP_RELEASE) {
        if (turnsX100 < cap.releaseTurnsX100 && now - capPhaseMs < cap.releaseTimeoutMs) return;
        armSpinStop(cap.uncapIdx);
        if (!capLidOff) capLidOffAt = wpos;   // turns done: from where the wrist is now
        capPhase = CAP_LIFT;                 // up a bit first, then the push down
        capPhaseMs = now;
        capWristTo(capLidOffAt + cap.lidOffLift, cap.wristSpeed);
        return;
    }
    if (abs(wpos - capWristGoal) > ARM_GOAL_DONE_STEPS && now - capPhaseMs < CAP_WRIST_MOVE_MS) return;
    if (capPhase == CAP_LIFT) {
        capPhase = CAP_PUSH;
        capPhaseMs = now;
        capWristTo(capLidOffAt + cap.lidOffLift - cap.pushDown, cap.wristSpeed);
        return;
    }
    capFinish(capLidOff ? proto::CAP_LID_OFF : proto::CAP_TURNS_DONE);
}
