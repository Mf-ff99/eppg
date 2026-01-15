/**
 * esc_can.cpp - ESC CAN Communication Implementation
 */

#include "esc_can.h"
#include "state_machine.h"
#include <Arduino.h>

ESCCan::ESCCan() : _can(CS_PIN) {
    // CS_PIN comes from can.h
}

ESCCan& ESCCan::instance() {
    static ESCCan esc;
    return esc;
}

bool ESCCan::begin() {
    _can.begin(CAN_BAUDRATE);  // CAN_BAUDRATE from can.h
    return true;  // MCP2515 begin() returns void on this board
}

void ESCCan::process() {
    int size = _can.parsePacket();
    if (size <= 0 || !_can.packetExtended()) return;
    
    uint32_t id = _can.packetId();
    
    // Skip service messages (bit 7 of ID)
    if ((id >> 7) & 0x01) return;
    
    // Extract message type (bits 8-23)
    uint16_t msgType = (id >> 8) & 0xFFFF;
    
    // Read data
    uint8_t data[8];
    uint8_t len = 0;
    while (_can.available() && len < 8) {
        data[len++] = _can.read();
    }
    
    // Dispatch to handler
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

void ESCCan::sendThrottle(int16_t throttle) {
    uint32_t id = buildMessageId(Config::DroneCAN::MSG_ESC_CMD);
    
    // Scale 0-2048 to 14-bit DroneCAN range (0-8191)
    int16_t scaled = (int32_t)throttle * Config::Throttle::DRONECAN_MAX / Config::Throttle::MAX;
    
    uint8_t data[3] = {
        (uint8_t)(scaled & 0xFF),
        (uint8_t)((scaled >> 8) & 0x3F),
        (uint8_t)(0xC0 | (_transferId++ & 0x1F))
    };
    
    _can.beginExtendedPacket(id);
    _can.write(data, 3);
    _can.endPacket();
}

void ESCCan::emergencyStop() {
    sendThrottle(0);
    Serial.println("[CAN] Emergency stop sent");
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
    if (len < 8) return;
    
    ESCTelemetry& esc = SM().esc();
    esc.throttle  = data[0] | (data[1] << 8);
    esc.voltage   = (data[2] | (data[3] << 8)) / 10.0f;
    esc.tempMOS   = data[4] - 40;
    esc.tempCap   = data[5] - 40;
    esc.tempMotor = data[6] - 40;
    esc.lastUpdate = millis();
}
