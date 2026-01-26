/**
 * esc_can.cpp - Simple ESC CAN Communication
 * 
 * Back to basics - no libcanard, just raw CAN.
 */

#include "esc_can.h"
#include "state_machine.h"
#include <Arduino.h>
#include "config.h"

ESCCan::ESCCan() : _can(CS_PIN) {}

ESCCan& ESCCan::instance() {
    static ESCCan esc;
    return esc;
}

bool ESCCan::begin() {    
    // Initialize pin to LOW and hold it
    pinMode(Config::Pins::PWM_PIN, OUTPUT);
    digitalWrite(Config::Pins::PWM_PIN, LOW);
    delayMicroseconds(500);  // Hold LOW for 500µs
    
    _can.begin(CAN_BAUDRATE);
    Serial.println("[CAN] Initialized - ESC should be armed");
    return true;
}

void ESCCan::process() {
    int size = _can.parsePacket();
    if (size <= 0 || !_can.packetExtended()) return;
    
    uint32_t id = _can.packetId();
    
    // Skip service messages
    if ((id >> 7) & 0x01) return;
    
    uint16_t msgType = (id >> 8) & 0xFFFF;
    
    uint8_t data[8];
    uint8_t len = 0;
    while (_can.available() && len < 8) {
        data[len++] = _can.read();
    }
    
    switch (msgType) {
        case Config::DroneCAN::MSG_HEARTBEAT:
            processHeartbeat(data, len);
            break;
        case Config::DroneCAN::MSG_INFO_1:
            processInfo1(data, len);
            break;
        case Config::DroneCAN::MSG_INFO_2:
            processInfo2(data, len);
            break;
    }
}

void ESCCan::sendThrottle(uint16_t pulseWidthMicros) {
    // Constrain to valid range (1020-1950µs)
    pulseWidthMicros = constrain(pulseWidthMicros, 1020, 1950);

    Serial.print("[CAN] Sending throttle: "); Serial.println(pulseWidthMicros);
    
    // Map 1020-1950µs to 0-2047 (ESC working range)
    int16_t throttle = (int32_t)(pulseWidthMicros - 1020) * 2047 / (1950 - 1020);
    
    // DSDL format for int14[<=20]:
    // - 5 bits: array length (1)
    // - 14 bits: throttle value (little-endian bit packing)
    // Total: 19 bits = 3 bytes payload + tail byte
    
    uint8_t data[4];
    
    // Pack: arrayLen(5 bits) + throttle(14 bits) = 19 bits
    // Byte 0: [throttle bits 2:0][arrayLen 4:0] = [thr2:0 (3 bits)][00001 (5 bits)]
    // Byte 1: [throttle bits 10:3]
    // Byte 2: [padding][throttle bits 13:11]
    
    data[0] = (1) | ((throttle & 0x07) << 5);      // arrayLen=1, throttle bits 0-2
    data[1] = (throttle >> 3) & 0xFF;              // throttle bits 3-10
    data[2] = (throttle >> 11) & 0x07;             // throttle bits 11-13
    data[3] = 0xC0 | (_transferId++ & 0x1F);       // tail byte
    
    uint32_t id = buildMessageId(Config::DroneCAN::MSG_ESC_CMD);
    
    _can.beginExtendedPacket(id);
    _can.write(data, 4);
    _can.endPacket();
    
    // Debug
    Serial.print("TX: "); Serial.print(pulseWidthMicros); 
    Serial.print("µs -> "); Serial.print(throttle);
    Serial.print(" ["); 
    for(int i=0; i<4; i++) { Serial.print(data[i], HEX); Serial.print(" "); }
    Serial.println("]");
}

void ESCCan::armServo() {
    // Attach servo only when armed, and if the POT is at 0
    if (!_escServo.attached() && SM().throttle() == 0) {
        _escServo.attach(Config::Pins::PWM_PIN, 950, 1950);  // 950µs min to 1950µs max
        _escServo.writeMicroseconds(1050);     // Start at min throttle
        Serial.println("[ESC] Servo attached - armed");
    }
}

void ESCCan::disarmServo() {
    // Detach servo so ESC beeps for user to know it is safe
    if (_escServo.attached()) {
        _escServo.writeMicroseconds(1020);
        _escServo.detach();
        Serial.println("[ESC] Servo detached - disarmed");
    }
}

void ESCCan::emergencyStop() {
    sendThrottle(950);
    disarmServo();
    Serial.println("[ESC] Emergency stop");
}

void ESCCan::sendHeartbeat() {
    uint8_t data[7] = {0};
    uint32_t uptime = millis() / 1000;
    data[0] = uptime & 0xFF;
    data[1] = (uptime >> 8) & 0xFF;
    data[2] = (uptime >> 16) & 0xFF;
    data[3] = (uptime >> 24) & 0xFF;
    data[4] = 0;  // health=OK, mode=OPERATIONAL
    
    uint32_t id = buildMessageId(Config::DroneCAN::MSG_HEARTBEAT);
    
    _can.beginExtendedPacket(id);
    _can.write(data, 7);
    _can.endPacket();
}

uint32_t ESCCan::buildMessageId(uint16_t msgType) const {
    return ((uint32_t)16 << 24) | 
           ((uint32_t)msgType << 8) | 
           Config::DroneCAN::NODE_ID;
}

void ESCCan::processHeartbeat(const uint8_t* data, uint8_t len) {
    if (len < 6) return;
    
    ESCTelemetry& esc = SM().esc();
    esc.uptime = data[0] | (data[1] << 8) | 
                ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    esc.mode = static_cast<ESCMode>((data[4] >> 2) & 0x07);
    esc.lastUpdate = millis();
}

void ESCCan::processInfo1(const uint8_t* data, uint8_t len) {
    if (len < 7) return;
    
    ESCTelemetry& esc = SM().esc();
    esc.speed   = data[0] | (data[1] << 8);
    esc.current = data[3];
    esc.status  = data[4] | (data[5] << 8);
    esc.lastUpdate = millis();
}

void ESCCan::processInfo2(const uint8_t* data, uint8_t len) {
    if (len < 7) return;
    
    ESCTelemetry& esc = SM().esc();
    esc.throttle  = data[0] | (data[1] << 8);
    esc.voltage   = (data[2] | (data[3] << 8)) / 10.0f;
    esc.tempMOS   = data[4] - 40;
    esc.tempCap   = data[5] - 40;
    esc.tempMotor = data[6] - 40;
    esc.lastUpdate = millis();
    
    // No debug - just update telemetry
}
