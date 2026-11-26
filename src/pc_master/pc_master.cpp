// roboconPCMaster_bin - the ESP32 wired to the PC. A dumb relay for the binary protocol (protocol.h):
//   PC --serial: COBS(packet+CRC)+0x00--> here --ESP-NOW: packet--> robot (RoboconRobotSlave_armSeqTest)
//   PC <--serial: COBS(packet+CRC)+0x00-- here <--ESP-NOW: packet-- robot
// It never looks inside the packets, so message changes only touch protocol.h / protocol.py and the robot.
// Its own messages (counters, send errors) go to the PC as LOG records, so the serial stream stays binary.
// The JSON version for the older RoboconRobotSlave is in legacy/roboconPCMaster.
#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <atomic>

#include "protocol.h"

uint8_t slaveAddress[] = {0x00, 0x4B, 0x12, 0xEC, 0x59, 0x98}; // the robot's MAC
// PMK and LMK keys: must match the robot sketch
static const char *PMK_KEY_STR = "XABqkVajNdMXUG8t";
static const char *LMK_KEY_STR = "JUO+D7GGRsJDhi1V";

esp_now_peer_info_t peerInfo;

// robot -> PC: the receive callback (Wi-Fi task) only queues; loop() frames and writes to Serial
struct RxPacket { uint8_t len; uint8_t data[proto::MAX_PACKET]; };
QueueHandle_t rxQueue = nullptr;

// PC -> robot: bytes collected until the 0x00 delimiter
uint8_t frameBuf[proto::MAX_FRAME];
size_t frameLen = 0;
bool frameOverflow = false;   // too many bytes without a delimiter: drop until the next 0x00

// counters, reported once a second as a LOG record when something went wrong
uint32_t cntTx = 0, cntBadFrame = 0, cntNoMem = 0, cntSendErr = 0, cntRx = 0;
std::atomic<uint32_t> cntDeliveryFail{0}, cntRxDropped{0};   // written in the Wi-Fi task
uint8_t logSeq = 0;

void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status);
void OnDataReceive(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len);

void writeFrame(const uint8_t *pkt, size_t len) {
    uint8_t out[proto::MAX_FRAME];
    size_t n = proto::frame(pkt, len, out);
    if (n) Serial.write(out, n);
}

void sendLog(const char *fmt, ...) {
    char text[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n >= (int)sizeof(text)) n = sizeof(text) - 1;
    proto::Writer w;
    w.start(logSeq++);
    w.add(proto::LOG, text, n);
    writeFrame(w.buf, w.len);
}

// The C side of COBS / CRC can't be tested on the PC (no host compiler), so check it here at every boot
// with the same vectors as `py src/protocol.py --selftest`.
bool selfTest() {
    if (proto::crc16((const uint8_t *)"123456789", 9) != 0x29B1) return false;
    const uint8_t sample[] = {0x11, 0x22, 0x00, 0x33};
    uint8_t enc[8], dec[8];
    size_t n = proto::cobsEncode(sample, sizeof(sample), enc);
    const uint8_t expect[] = {0x03, 0x11, 0x22, 0x02, 0x33};
    if (n != sizeof(expect) || memcmp(enc, expect, n) != 0) return false;
    if (proto::cobsDecode(enc, n, dec) != sizeof(sample) || memcmp(dec, sample, sizeof(sample)) != 0) return false;
    uint8_t big[300], frm[proto::MAX_FRAME], back[proto::MAX_PACKET];
    for (int i = 0; i < 250; i++) big[i] = (uint8_t)i;   // includes 0x00 and a 254-byte run of non-zeros
    size_t f = proto::frame(big, 250, frm);
    if (f == 0 || frm[f - 1] != 0 || memchr(frm, 0, f - 1) != nullptr) return false;
    if (proto::unframe(frm, f - 1, back) != 250 || memcmp(back, big, 250) != 0) return false;
    return true;
}

void setup() {
    Serial.setRxBufferSize(1024);
    Serial.begin(115200);
    Serial.setDebugOutput(false);   // core log lines would land in the middle of the binary stream
    WiFi.mode(WIFI_STA);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);

    rxQueue = xQueueCreate(8, sizeof(RxPacket));

    delay(1000);
    sendLog("master boot, mac %s, protocol v%u, selftest %s", WiFi.macAddress().c_str(), proto::VERSION,
            selfTest() ? "OK" : "FAILED (protocol.h COBS/CRC broken)");

    if (esp_now_init() != ESP_OK) {
        sendLog("Error initializing ESP-NOW");
        return;
    }
    esp_now_set_pmk((uint8_t *)PMK_KEY_STR);
    esp_now_register_recv_cb(OnDataReceive);
    esp_now_register_send_cb(OnDataSent);

    memcpy(peerInfo.peer_addr, slaveAddress, 6);
    peerInfo.channel = 0;
    for (uint8_t i = 0; i < 16; i++) peerInfo.lmk[i] = LMK_KEY_STR[i];
    peerInfo.encrypt = true;
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        sendLog("Failed to add peer");
        return;
    }

    esp_now_rate_config_t rateConfig = {};
    rateConfig.phymode = WIFI_PHY_MODE_LR;
    rateConfig.rate = WIFI_PHY_RATE_LORA_500K;
    if (esp_now_set_peer_rate_config(slaveAddress, &rateConfig) != ESP_OK) {
        sendLog("Failed to set peer rate config");
    }
    sendLog("Ready");
}

void forwardFrame() {
    uint8_t pkt[proto::MAX_PACKET];
    size_t len = proto::unframe(frameBuf, frameLen, pkt);
    if (len == 0) {
        cntBadFrame++;
        return;
    }
    esp_err_t r = esp_now_send(slaveAddress, pkt, len);
    if (r == ESP_OK) {
        cntTx++;
    } else if (r == ESP_ERR_ESPNOW_NO_MEM) {
        cntNoMem++;   // radio busy: drop it, the next 20 ms command replaces it
    } else {
        cntSendErr++;
        sendLog("Send error: %s", esp_err_to_name(r));
    }
}

void loop() {
    // PC -> robot
    while (Serial.available()) {
        uint8_t b = Serial.read();
        if (b == 0x00) {
            if (!frameOverflow && frameLen > 0) forwardFrame();
            frameLen = 0;
            frameOverflow = false;
        } else if (frameLen < sizeof(frameBuf)) {
            frameBuf[frameLen++] = b;
        } else if (!frameOverflow) {
            frameOverflow = true;
            cntBadFrame++;
        }
    }

    // robot -> PC
    RxPacket rx;
    while (xQueueReceive(rxQueue, &rx, 0) == pdTRUE) {
        cntRx++;
        writeFrame(rx.data, rx.len);
    }

    // once a second, only if something went wrong
    static unsigned long lastReport = 0;
    static uint32_t lastFail = 0, lastBad = 0, lastNoMem = 0, lastDrop = 0;
    if (millis() - lastReport >= 1000) {
        lastReport = millis();
        uint32_t fail = cntDeliveryFail, drop = cntRxDropped;
        if (fail != lastFail || cntBadFrame != lastBad || cntNoMem != lastNoMem || drop != lastDrop) {
            sendLog("master: tx=%lu deliveryFail=%lu noMem=%lu badFrame=%lu rx=%lu rxDropped=%lu",
                    (unsigned long)cntTx, (unsigned long)fail, (unsigned long)cntNoMem, (unsigned long)cntBadFrame,
                    (unsigned long)cntRx, (unsigned long)drop);
            lastFail = fail; lastBad = cntBadFrame; lastNoMem = cntNoMem; lastDrop = drop;
        }
    }
}

// --- ESP-NOW callbacks: Wi-Fi task, so no Serial here --- //

void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    if (status != ESP_NOW_SEND_SUCCESS) cntDeliveryFail++;
}

void OnDataReceive(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
    if (len <= 0 || len > (int)proto::MAX_PACKET || rxQueue == nullptr) {
        cntRxDropped++;
        return;
    }
    RxPacket rx;
    rx.len = (uint8_t)len;
    memcpy(rx.data, incomingData, len);
    if (xQueueSend(rxQueue, &rx, 0) != pdTRUE) cntRxDropped++;
}
