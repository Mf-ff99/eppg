/**
 * XC-DroneCAN Communication Protocol Driver Implementation
 * Based on XC-DroneCAN Communication Protocol V1.0.0
 */

#include "xc_dronecan.h"

XC_DroneCAN::XC_DroneCAN(Adafruit_MCP2515* canBus) 
    : _can(canBus)
    , _nodeId(1)
    , _priority(DRONECAN_PRIORITY_MEDIUM)
    , _transferId(0)
    , _hasNewStatus(false)
    , _statusCallback(nullptr)
{
    memset(&_lastStatus1, 0, sizeof(_lastStatus1));
    memset(&_lastStatus2, 0, sizeof(_lastStatus2));
    memset(&_lastNodeStatus, 0, sizeof(_lastNodeStatus));
}

bool XC_DroneCAN::begin(uint8_t nodeId, uint8_t priority) {
    _nodeId = nodeId;
    _priority = priority;
    _transferId = 0;
    return true;
}

void XC_DroneCAN::setNodeId(uint8_t nodeId) {
    _nodeId = nodeId & 0x7F; // 7 bits max
}

// ============================================================================
// CAN ID Building
// ============================================================================

uint32_t XC_DroneCAN::buildMessageId(uint16_t msgTypeId, uint8_t sourceNodeId) {
    // Message Frame Format:
    // Bits 28-24: Priority (5 bits)
    // Bits 23-8:  Message Type ID (16 bits)
    // Bit 7:      Service not message = 0
    // Bits 6-0:   Source Node ID (7 bits)
    
    uint32_t canId = 0;
    canId |= ((uint32_t)(_priority & 0x1F)) << 24;  // Priority
    canId |= ((uint32_t)(msgTypeId & 0xFFFF)) << 8; // Message Type ID
    canId |= 0 << 7;                                  // Service not message = 0
    canId |= (sourceNodeId & 0x7F);                   // Source Node ID
    
    return canId;
}

uint32_t XC_DroneCAN::buildServiceId(uint8_t svcTypeId, uint8_t destNodeId, uint8_t sourceNodeId, bool isRequest) {
    // Service Frame Format:
    // Bits 28-24: Priority (5 bits)
    // Bits 23-16: Service Type ID (8 bits)
    // Bit 15:     Request not response
    // Bits 14-8:  Destination Node ID (7 bits)
    // Bit 7:      Service not message = 1
    // Bits 6-0:   Source Node ID (7 bits)
    
    uint32_t canId = 0;
    canId |= ((uint32_t)(_priority & 0x1F)) << 24;    // Priority
    canId |= ((uint32_t)(svcTypeId & 0xFF)) << 16;    // Service Type ID
    canId |= ((uint32_t)(isRequest ? 1 : 0)) << 15;   // Request/Response
    canId |= ((uint32_t)(destNodeId & 0x7F)) << 8;    // Destination Node ID
    canId |= 1 << 7;                                   // Service not message = 1
    canId |= (sourceNodeId & 0x7F);                    // Source Node ID
    
    return canId;
}

void XC_DroneCAN::parseCanId(uint32_t canId, uint8_t* priority, uint16_t* typeId, 
                              uint8_t* sourceNodeId, bool* isService) {
    *priority = (canId >> 24) & 0x1F;
    *isService = (canId >> 7) & 0x01;
    *sourceNodeId = canId & 0x7F;
    
    if (*isService) {
        *typeId = (canId >> 16) & 0xFF;
    } else {
        *typeId = (canId >> 8) & 0xFFFF;
    }
}

uint8_t XC_DroneCAN::buildTailByte(bool startOfTransfer, bool endOfTransfer, uint8_t transferId) {
    uint8_t tail = transferId & 0x1F;
    if (endOfTransfer) tail |= 0x20;
    if (startOfTransfer) tail |= 0x40;
    if (startOfTransfer) tail |= 0x80; // Start of transfer bit
    return tail;
}

bool XC_DroneCAN::sendExtendedPacket(uint32_t canId, const uint8_t* data, uint8_t len) {
    _can->beginExtendedPacket(canId);
    for (uint8_t i = 0; i < len; i++) {
        _can->write(data[i]);
    }
    return _can->endPacket();
}

// ============================================================================
// Throttle Commands
// ============================================================================

bool XC_DroneCAN::sendThrottle(uint8_t escNum, uint16_t throttle) {
    if (escNum < 1 || escNum > 32) return false;
    
    // Determine which group this ESC belongs to
    uint8_t group = (escNum - 1) / 4;
    uint8_t index = (escNum - 1) % 4;
    
    // Create throttle array with only this ESC set
    uint16_t throttles[4] = {0, 0, 0, 0};
    throttles[index] = constrainThrottle(throttle);
    
    return sendThrottleGroup(group, throttles[0], throttles[1], throttles[2], throttles[3]);
}

bool XC_DroneCAN::sendThrottleGroup(uint8_t group, uint16_t t1, uint16_t t2, uint16_t t3, uint16_t t4) {
    if (group > 7) return false; // Max 8 groups (32 ESCs)
    
    // Select message type based on group
    uint16_t msgType = MSG_TYPE_THROTTLE_1_4 + group;
    
    // Build CAN ID
    uint32_t canId = buildMessageId(msgType, _nodeId);
    
    // Build data payload (4 x uint16_t = 8 bytes, but we need tail byte)
    // DroneCAN uses 14-bit throttle values packed
    // For simplicity, we'll send as 4 x uint16 LE with tail byte
    
    // Constrain throttle values
    t1 = constrainThrottle(t1);
    t2 = constrainThrottle(t2);
    t3 = constrainThrottle(t3);
    t4 = constrainThrottle(t4);
    
    // Pack data: 4 throttle values (14-bit each) + tail byte
    // Total: 7 bytes of throttle data + 1 tail byte = 8 bytes
    uint8_t data[8];
    
    // Pack 4 x 14-bit values into 7 bytes
    // Using little-endian, 14 bits per value
    data[0] = t1 & 0xFF;
    data[1] = ((t1 >> 8) & 0x3F) | ((t2 << 6) & 0xC0);
    data[2] = (t2 >> 2) & 0xFF;
    data[3] = ((t2 >> 10) & 0x0F) | ((t3 << 4) & 0xF0);
    data[4] = (t3 >> 4) & 0xFF;
    data[5] = ((t3 >> 12) & 0x03) | ((t4 << 2) & 0xFC);
    data[6] = (t4 >> 6) & 0xFF;
    
    // Tail byte (single frame transfer)
    data[7] = buildTailByte(true, true, _transferId);
    nextTransferId();
    
    return sendExtendedPacket(canId, data, 8);
}

bool XC_DroneCAN::sendAllThrottles(uint16_t* throttles, uint8_t count) {
    if (count > 32) count = 32;
    
    bool success = true;
    uint8_t numGroups = (count + 3) / 4;
    
    for (uint8_t g = 0; g < numGroups; g++) {
        uint8_t base = g * 4;
        uint16_t t1 = (base + 0 < count) ? throttles[base + 0] : 0;
        uint16_t t2 = (base + 1 < count) ? throttles[base + 1] : 0;
        uint16_t t3 = (base + 2 < count) ? throttles[base + 2] : 0;
        uint16_t t4 = (base + 3 < count) ? throttles[base + 3] : 0;
        
        if (!sendThrottleGroup(g, t1, t2, t3, t4)) {
            success = false;
        }
    }
    
    return success;
}

// ============================================================================
// Register Access
// ============================================================================

bool XC_DroneCAN::readRegister(uint8_t destNodeId, uint16_t regAddr, uint16_t* value, uint32_t timeoutMs) {
    // Build service request CAN ID
    uint32_t canId = buildServiceId(SVC_TYPE_REGISTER_RW, destNodeId, _nodeId, true);
    
    // Data format for register read:
    // Byte 0-1: Register address (uint16 LE)
    // Byte 2: Read flag (0x01 for read)
    // Byte 3: Tail byte
    uint8_t data[4];
    data[0] = regAddr & 0xFF;
    data[1] = (regAddr >> 8) & 0xFF;
    data[2] = 0x01; // Read operation
    data[3] = buildTailByte(true, true, _transferId);
    nextTransferId();
    
    if (!sendExtendedPacket(canId, data, 4)) {
        return false;
    }
    
    // Wait for response
    uint32_t startTime = millis();
    while (millis() - startTime < timeoutMs) {
        int packetSize = _can->parsePacket();
        if (packetSize > 0 && _can->packetExtended()) {
            uint32_t rxId = _can->packetId();
            
            // Check if this is a response from the target node
            uint8_t priority, srcNode;
            uint16_t typeId;
            bool isService;
            parseCanId(rxId, &priority, &typeId, &srcNode, &isService);
            
            if (isService && typeId == SVC_TYPE_REGISTER_RW && srcNode == destNodeId) {
                // Read response data
                if (packetSize >= 4) {
                    uint8_t rxData[8];
                    for (int i = 0; i < packetSize && i < 8; i++) {
                        rxData[i] = _can->read();
                    }
                    // Response format: addr (2) + value (2) + tail (1)
                    *value = rxData[2] | (rxData[3] << 8);
                    return true;
                }
            }
        }
    }
    
    return false;
}

bool XC_DroneCAN::writeRegister(uint8_t destNodeId, uint16_t regAddr, uint16_t value, uint32_t timeoutMs) {
    // Build service request CAN ID
    uint32_t canId = buildServiceId(SVC_TYPE_REGISTER_RW, destNodeId, _nodeId, true);
    
    // Data format for register write:
    // Byte 0-1: Register address (uint16 LE)
    // Byte 2-3: Value (uint16 LE)
    // Byte 4: Write flag (0x00 for write)
    // Byte 5: Tail byte
    uint8_t data[6];
    data[0] = regAddr & 0xFF;
    data[1] = (regAddr >> 8) & 0xFF;
    data[2] = value & 0xFF;
    data[3] = (value >> 8) & 0xFF;
    data[4] = 0x00; // Write operation
    data[5] = buildTailByte(true, true, _transferId);
    nextTransferId();
    
    if (!sendExtendedPacket(canId, data, 6)) {
        return false;
    }
    
    // Wait for acknowledgment (optional)
    uint32_t startTime = millis();
    while (millis() - startTime < timeoutMs) {
        int packetSize = _can->parsePacket();
        if (packetSize > 0 && _can->packetExtended()) {
            uint32_t rxId = _can->packetId();
            
            uint8_t priority, srcNode;
            uint16_t typeId;
            bool isService;
            parseCanId(rxId, &priority, &typeId, &srcNode, &isService);
            
            if (isService && typeId == SVC_TYPE_REGISTER_RW && srcNode == destNodeId) {
                return true; // Got acknowledgment
            }
        }
    }
    
    return true; // Write sent, even without ack
}

// ============================================================================
// Node Commands
// ============================================================================

bool XC_DroneCAN::restartNode(uint8_t destNodeId, uint32_t timeoutMs) {
    uint32_t canId = buildServiceId(SVC_TYPE_NODE_COMMAND, destNodeId, _nodeId, true);
    
    // Command: restart (0xFFFF)
    uint8_t data[3];
    data[0] = NODE_CMD_RESTART & 0xFF;
    data[1] = (NODE_CMD_RESTART >> 8) & 0xFF;
    data[2] = buildTailByte(true, true, _transferId);
    nextTransferId();
    
    return sendExtendedPacket(canId, data, 3);
}

bool XC_DroneCAN::requestNodeInfo(uint8_t destNodeId, uint32_t timeoutMs) {
    uint32_t canId = buildServiceId(SVC_TYPE_NODE_INFO, destNodeId, _nodeId, true);
    
    uint8_t data[1];
    data[0] = buildTailByte(true, true, _transferId);
    nextTransferId();
    
    return sendExtendedPacket(canId, data, 1);
}

// ============================================================================
// Message Processing
// ============================================================================

bool XC_DroneCAN::processMessages() {
    int packetSize = _can->parsePacket();
    
    if (packetSize <= 0) return false;
    if (!_can->packetExtended()) return false; // Only process extended frames
    
    uint32_t canId = _can->packetId();
    
    // Parse CAN ID
    uint8_t priority, srcNode;
    uint16_t typeId;
    bool isService;
    parseCanId(canId, &priority, &typeId, &srcNode, &isService);
    
    if (isService) {
        // Service frame - handle responses
        return false;
    }
    
    // Read data
    uint8_t data[8];
    uint8_t len = 0;
    while (_can->available() && len < 8) {
        data[len++] = _can->read();
    }
    
    // Process based on message type
    switch (typeId) {
        case MSG_TYPE_INFO_UPLOAD_1:
            parseInfoUpload1(data, len);
            _lastStatus1.escIndex = srcNode;
            _hasNewStatus = true;
            if (_statusCallback) {
                _statusCallback(srcNode, &_lastStatus1);
            }
            return true;
            
        case MSG_TYPE_INFO_UPLOAD_2:
            parseInfoUpload2(data, len);
            _lastStatus2.escIndex = srcNode;
            return true;
            
        case MSG_TYPE_STATUS_HEARTBEAT:
            parseHeartbeat(data, len, srcNode);
            return true;
            
        default:
            return false;
    }
}

void XC_DroneCAN::parseInfoUpload1(const uint8_t* data, uint8_t len) {
    if (len < 7) return;
    
    // Info upload 1 format (20130):
    // Contains: error code, voltage, current, temperature, RPM
    // Packed format based on DroneCAN ESC status
    
    _lastStatus1.errorCode = data[0] | (data[1] << 8);
    _lastStatus1.voltage = data[2] | (data[3] << 8);
    _lastStatus1.current = (int16_t)(data[4] | (data[5] << 8));
    _lastStatus1.temperature = data[6];
    
    if (len >= 8) {
        // RPM in higher bytes if available
        // Note: actual format may vary, adjust as needed
    }
}

void XC_DroneCAN::parseInfoUpload2(const uint8_t* data, uint8_t len) {
    if (len < 5) return;
    
    _lastStatus2.powerPct = data[0] | (data[1] << 8);
    _lastStatus2.throttleOut = data[2] | (data[3] << 8);
}

void XC_DroneCAN::parseHeartbeat(const uint8_t* data, uint8_t len, uint8_t sourceNode) {
    if (len < 7) return;
    
    // Heartbeat format (341):
    // Bytes 0-3: Uptime in seconds (uint32)
    // Byte 4: Health (2 bits) + Mode (3 bits) + sub_mode (3 bits)
    // Byte 5: Vendor specific status code
    
    _lastNodeStatus.uptimeSec = data[0] | (data[1] << 8) | 
                                 ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    _lastNodeStatus.health = data[4] & 0x03;
    _lastNodeStatus.mode = (data[4] >> 2) & 0x07;
    _lastNodeStatus.vendorStatus = data[5];
}
