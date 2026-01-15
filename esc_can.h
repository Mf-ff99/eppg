/**
 * esc_can.h - ESC CAN Communication
 * 
 * Handles DroneCAN protocol for XC ESC communication.
 */

#pragma once
#include "types.h"
#include "config.h"
#include "can.h"  // Hardware CAN definitions

class ESCCan {
public:
    // Get singleton instance
    static ESCCan& instance();
    
    // Initialize CAN bus
    bool begin();
    
    // Process incoming messages (call frequently)
    void process();
    
    // Send throttle command
    void sendThrottle(int16_t throttle);
    
    // Send zero throttle immediately (for emergency stop)
    void emergencyStop();
    
    // Get the underlying CAN controller for direct access if needed
    Adafruit_MCP2515& can() { return _can; }

private:
    ESCCan();
    
    // Message handlers
    void processHeartbeat(const uint8_t* data, uint8_t len);
    void processInfo1(const uint8_t* data, uint8_t len);
    void processInfo2(const uint8_t* data, uint8_t len);
    
    // Build CAN ID
    uint32_t buildMessageId(uint16_t msgType) const;
    
    Adafruit_MCP2515 _can;
    uint8_t _transferId = 0;
};

// Global accessor
inline ESCCan& CAN() { return ESCCan::instance(); }
