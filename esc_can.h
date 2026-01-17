/**
 * esc_can.h - ESC CAN Communication
 * 
 * Simple DroneCAN protocol for XC ESC communication.
 * No libcanard - just raw CAN with proper message format.
 */

#pragma once
#include "types.h"
#include "config.h"
#include "can.h"
#include <Servo.h>

class ESCCan {
public:
    static ESCCan& instance();
    
    bool begin();
    void process();
    
    // Send throttle via PWM microseconds (1200-2000µs range)
    void sendThrottle(uint16_t pulseWidthMicros);
    
    // Arm/disarm ESC servo
    void armServo();
    void disarmServo();
    
    void sendHeartbeat();
    void emergencyStop();
    
    Adafruit_MCP2515& can() { return _can; }

private:
    ESCCan();
    
    void processHeartbeat(const uint8_t* data, uint8_t len);
    void processInfo1(const uint8_t* data, uint8_t len);
    void processInfo2(const uint8_t* data, uint8_t len);
    
    uint32_t buildMessageId(uint16_t msgType) const;
    
    Adafruit_MCP2515 _can;
    Servo _escServo;
    uint8_t _transferId = 0;
};

inline ESCCan& CAN() { return ESCCan::instance(); }
