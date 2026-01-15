/**
 * XC-DroneCAN Communication Protocol Driver
 * Based on XC-DroneCAN Communication Protocol V1.0.0
 * 
 * CAN2.0B Extended Frame Format (29-bit identifier)
 * Default baud rate: 1000K, Sampling point: 75%
 */

#ifndef XC_DRONECAN_H
#define XC_DRONECAN_H

#include <Arduino.h>
#include <Adafruit_MCP2515.h>

// ============================================================================
// CAN-ID Structure (DroneCAN Standard)
// ============================================================================
// Message Frame:
//   Bits 28-24: Priority (5 bits)
//   Bits 23-8:  Message Type ID (16 bits)
//   Bit 7:      Service not message (0 for message frames)
//   Bits 6-0:   Source Node ID (7 bits, 1-127)
//
// Service Frame:
//   Bits 28-24: Priority (5 bits)
//   Bits 23-16: Service Type ID (8 bits)
//   Bit 15:     Request not response (1=request, 0=response)
//   Bits 14-8:  Destination Node ID (7 bits)
//   Bit 7:      Service not message (1 for service frames)
//   Bits 6-0:   Source Node ID (7 bits)
// ============================================================================

// Priority levels (5 bits, 0-31, lower = higher priority)
#define DRONECAN_PRIORITY_HIGHEST    0
#define DRONECAN_PRIORITY_HIGH       8
#define DRONECAN_PRIORITY_MEDIUM     16
#define DRONECAN_PRIORITY_LOW        24
#define DRONECAN_PRIORITY_LOWEST     31

// Message Type IDs
#define MSG_TYPE_COMMAND_CONTROL     20110   // Command control
#define MSG_TYPE_DEVICE_ID_SET       20111   // Device ID address setting
#define MSG_TYPE_THROTTLE_1_4        20150   // Throttle for ESC 1-4
#define MSG_TYPE_THROTTLE_5_8        20151   // Throttle for ESC 5-8
#define MSG_TYPE_THROTTLE_9_12       20152   // Throttle for ESC 9-12
#define MSG_TYPE_THROTTLE_13_16      20153   // Throttle for ESC 13-16
#define MSG_TYPE_THROTTLE_17_20      20154   // Throttle for ESC 17-20
#define MSG_TYPE_THROTTLE_21_24      20155   // Throttle for ESC 21-24
#define MSG_TYPE_THROTTLE_25_28      20156   // Throttle for ESC 25-28
#define MSG_TYPE_THROTTLE_29_32      20157   // Throttle for ESC 29-32
#define MSG_TYPE_INFO_UPLOAD_1       20130   // Information upload 1
#define MSG_TYPE_INFO_UPLOAD_2       20131   // Information upload 2
#define MSG_TYPE_TEST_INFO           20132   // Test information upload
#define MSG_TYPE_STATUS_HEARTBEAT    341     // Status/heartbeat

// Service Type IDs
#define SVC_TYPE_REGISTER_RW         221     // Register read/write
#define SVC_TYPE_NODE_INFO           1       // Node information acquisition
#define SVC_TYPE_NODE_COMMAND        10      // Node command control

// Throttle value limits
#define THROTTLE_MIN                 0
#define THROTTLE_MAX                 2048
#define THROTTLE_FULL_SCALE          8191    // 14-bit max

// Node commands (for service type 10)
#define NODE_CMD_RESTART             65535   // Restart ESC
#define NODE_CMD_TRANSPORT_STATS     10      // Transport stats

// Health status values
#define HEALTH_OK                    0
#define HEALTH_WARNING               1
#define HEALTH_ERROR                 2
#define HEALTH_CRITICAL              3

// Mode values
#define MODE_OPERATIONAL             0
#define MODE_INITIALIZATION          1
#define MODE_MAINTENANCE             2
#define MODE_SOFTWARE_UPDATE         3

// ============================================================================
// Register Addresses (Appendix 3)
// ============================================================================
#define REG_PR_VERSION               0x00    // Protocol version (R)
#define REG_HW_VERSION               0x01    // Hardware version (R)
#define REG_SF_VERSION               0x02    // Software version (R)
#define REG_UPLOAD_CTR_BIT           0x03    // Upload control bits (R/W)
#define REG_CAN_BAUDRATE             0x04    // CAN baud rate (R/W/E)
#define REG_UPDATER_PROC             0x05    // Upgrade progress (R)
#define REG_CAN_FORMAT               0x06    // CAN format type (R/W/E)
#define REG_EX_COMMAND               0x0C    // Node control (R)
#define REG_HB_HEALTH                0x0D    // Node health status (R)
#define REG_HB_MODE                  0x0E    // Node mode (R)
#define REG_HB_VENDOR_STA            0x0F    // Vendor status (R)
#define REG_THROT_SET                0x10    // Throttle setting (R/W)
#define REG_THROT_CRT_OUT            0x11    // Current throttle output (R)
#define REG_THROT_MODE               0x12    // Throttle mode: 0=CAN, 1=PWM (R/W)
#define REG_ELE_FREQUENCY            0x13    // Motor electrical freq, 0.1Hz (R)
#define REG_VOLT_BUS                 0x18    // Bus voltage, 0.1V (R)
#define REG_I_BUS                    0x20    // Bus current, 0.1A (R)
#define REG_MOS_TEMP                 0x30    // MOS temperature (R)
#define REG_CAP_TEMP                 0x31    // Capacitor temperature (R)
#define REG_MOT_TEMP                 0x32    // Motor temperature (R)
#define REG_RUN_STATUS               0x33    // Running status code (R)

// Upload control bits (REG_UPLOAD_CTR_BIT)
#define UPLOAD_BIT_HEARTBEAT         0x01    // Enable heartbeat 341
#define UPLOAD_BIT_INFO_1            0x02    // Enable info upload 20130
#define UPLOAD_BIT_INFO_2            0x04    // Enable info upload 20131

// CAN Baud rate values
#define BAUD_250K                    4
#define BAUD_500K                    5
#define BAUD_800K                    6
#define BAUD_1000K                   7

// ============================================================================
// Data Structures
// ============================================================================

// Tail byte structure (last byte of CAN data)
typedef struct {
    uint8_t transferId : 5;     // Transfer ID (0-31)
    uint8_t lastFrame : 1;      // 1 = last frame of transfer
    uint8_t firstFrame : 1;     // 1 = first frame of transfer
    uint8_t startOfTransfer : 1; // 1 = start of transfer
} TailByte;

// Throttle group (4 ESCs per message)
typedef struct {
    uint16_t throttle[4];       // Throttle values (0-8191 or 0-2048)
} ThrottleGroup;

// ESC Status from Info Upload 1 (20130)
typedef struct {
    uint8_t  escIndex;          // ESC index (0-31)
    uint16_t errorCode;         // Error code
    uint16_t voltage;           // Bus voltage (0.1V units)
    int16_t  current;           // Bus current (0.1A units)
    uint8_t  temperature;       // Temperature (subtract 40 for °C)
    int16_t  rpm;               // Motor RPM
} ESCStatus1;

// ESC Status from Info Upload 2 (20131)
typedef struct {
    uint8_t  escIndex;          // ESC index
    uint16_t powerPct;          // Power percentage
    uint16_t throttleOut;       // Throttle output value
} ESCStatus2;

// Heartbeat/Status (341)
typedef struct {
    uint32_t uptimeSec;         // Uptime in seconds
    uint8_t  health;            // Health status (0-3)
    uint8_t  mode;              // Operating mode (0-3)
    uint8_t  vendorStatus;      // Vendor-specific status
} NodeStatus;

// Register access result
typedef struct {
    uint8_t  nodeId;
    uint16_t regAddr;
    uint16_t value;
    bool     success;
} RegisterResult;

// ============================================================================
// XC_DroneCAN Class
// ============================================================================

class XC_DroneCAN {
public:
    XC_DroneCAN(Adafruit_MCP2515* canBus);
    
    // Initialize with node ID (1-127, 0 for anonymous)
    bool begin(uint8_t nodeId = 1, uint8_t priority = DRONECAN_PRIORITY_MEDIUM);
    
    // Set source node ID
    void setNodeId(uint8_t nodeId);
    uint8_t getNodeId() const { return _nodeId; }
    
    // ========== Throttle Commands ==========
    
    // Send throttle to a single ESC (1-32)
    bool sendThrottle(uint8_t escNum, uint16_t throttle);
    
    // Send throttle to group of 4 ESCs
    // group: 0 = ESC 1-4, 1 = ESC 5-8, etc.
    bool sendThrottleGroup(uint8_t group, uint16_t t1, uint16_t t2, uint16_t t3, uint16_t t4);
    
    // Send throttle to all ESCs (up to 32)
    // Pass array of throttle values, count = number of ESCs
    bool sendAllThrottles(uint16_t* throttles, uint8_t count);
    
    // ========== Register Access ==========
    
    // Read register from ESC (service request)
    bool readRegister(uint8_t destNodeId, uint16_t regAddr, uint16_t* value, uint32_t timeoutMs = 100);
    
    // Write register to ESC
    bool writeRegister(uint8_t destNodeId, uint16_t regAddr, uint16_t value, uint32_t timeoutMs = 100);
    
    // ========== Node Commands ==========
    
    // Restart an ESC
    bool restartNode(uint8_t destNodeId, uint32_t timeoutMs = 100);
    
    // Request node info
    bool requestNodeInfo(uint8_t destNodeId, uint32_t timeoutMs = 100);
    
    // ========== Status Reception ==========
    
    // Process incoming CAN messages (call in loop)
    // Returns true if a message was processed
    bool processMessages();
    
    // Check if new status is available
    bool hasNewStatus() const { return _hasNewStatus; }
    
    // Get last received ESC status
    ESCStatus1 getLastStatus1() const { _hasNewStatus = false; return _lastStatus1; }
    ESCStatus2 getLastStatus2() const { return _lastStatus2; }
    NodeStatus getLastNodeStatus() const { return _lastNodeStatus; }
    
    // Set callback for status updates
    typedef void (*StatusCallback)(uint8_t escIndex, const ESCStatus1* status);
    void setStatusCallback(StatusCallback cb) { _statusCallback = cb; }
    
    // ========== Utility Functions ==========
    
    // Convert raw temperature to Celsius (subtract 40)
    static int8_t rawToCelsius(uint8_t raw) { return (int8_t)raw - 40; }
    
    // Convert raw voltage to volts (divide by 10)
    static float rawToVolts(uint16_t raw) { return raw / 10.0f; }
    
    // Convert raw current to amps (divide by 10)
    static float rawToAmps(int16_t raw) { return raw / 10.0f; }
    
    // Constrain throttle to valid range
    static uint16_t constrainThrottle(uint16_t throttle) {
        return constrain(throttle, THROTTLE_MIN, THROTTLE_MAX);
    }
    
private:
    Adafruit_MCP2515* _can;
    uint8_t _nodeId;
    uint8_t _priority;
    uint8_t _transferId;
    
    mutable bool _hasNewStatus;
    ESCStatus1 _lastStatus1;
    ESCStatus2 _lastStatus2;
    NodeStatus _lastNodeStatus;
    
    StatusCallback _statusCallback;
    
    // Build CAN ID for message frame
    uint32_t buildMessageId(uint16_t msgTypeId, uint8_t sourceNodeId);
    
    // Build CAN ID for service frame
    uint32_t buildServiceId(uint8_t svcTypeId, uint8_t destNodeId, uint8_t sourceNodeId, bool isRequest);
    
    // Parse incoming CAN ID
    void parseCanId(uint32_t canId, uint8_t* priority, uint16_t* typeId, uint8_t* sourceNodeId, bool* isService);
    
    // Build tail byte
    uint8_t buildTailByte(bool startOfTransfer, bool endOfTransfer, uint8_t transferId);
    
    // Increment transfer ID
    void nextTransferId() { _transferId = (_transferId + 1) & 0x1F; }
    
    // Send raw extended packet
    bool sendExtendedPacket(uint32_t canId, const uint8_t* data, uint8_t len);
    
    // Parse status messages
    void parseInfoUpload1(const uint8_t* data, uint8_t len);
    void parseInfoUpload2(const uint8_t* data, uint8_t len);
    void parseHeartbeat(const uint8_t* data, uint8_t len, uint8_t sourceNode);
};

#endif // XC_DRONECAN_H
