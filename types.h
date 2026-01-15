/**
 * types.h - Icarus-II Data Types
 * 
 * All data structures, enums, and type definitions.
 */

#pragma once
#include <Arduino.h>

// =============================================================================
// SYSTEM STATES
// =============================================================================

enum class SystemState : uint8_t {
    INIT,       // System initializing
    DISARMED,   // Ready but not armed
    ARMED,      // Armed and ready to fly
    ERROR       // Critical error state
};

enum class FlightMode : uint8_t {
    MANUAL,     // Direct throttle control
    CRUISE,     // Maintain current throttle
    ALT_HOLD,   // Maintain altitude (future)
    RTH         // Return to home (future)
};

enum class ESCMode : uint8_t {
    INIT        = 0,
    MAINTENANCE = 1,
    SOFTWARE_UPDATE = 2,
    OPERATIONAL = 3
};

// =============================================================================
// ESC TELEMETRY
// =============================================================================

struct ESCTelemetry {
    // Heartbeat data
    uint32_t uptime     = 0;      // Seconds
    ESCMode  mode       = ESCMode::INIT;
    
    // Electrical data
    float    voltage    = 0.0f;   // Volts
    uint8_t  current    = 0;      // 0.1A units (divide by 10 for amps)
    
    // Mechanical data
    uint16_t speed      = 0;      // eRPM
    uint16_t throttle   = 0;      // ESC's reported throttle
    
    // Status
    uint16_t status     = 0;      // Status flags
    
    // Temperatures (Celsius)
    int8_t   tempMOS    = 0;
    int8_t   tempCap    = 0;
    int8_t   tempMotor  = 0;
    
    // Timestamp of last update
    uint32_t lastUpdate = 0;
    
    // Check if data is fresh
    bool isFresh(uint32_t timeoutMs = 2000) const {
        return (millis() - lastUpdate) < timeoutMs;
    }
};

// =============================================================================
// CONTROL STATE
// =============================================================================

struct ControlState {
    SystemState system  = SystemState::INIT;
    FlightMode  mode    = FlightMode::MANUAL;
    int16_t     throttle = 0;
    
    bool isArmed() const { return system == SystemState::ARMED; }
    
    void arm() { 
        if (system == SystemState::DISARMED) {
            system = SystemState::ARMED;
        }
    }
    
    void disarm() {
        throttle = 0;
        system = SystemState::DISARMED;
    }
    
    void setError() {
        throttle = 0;
        system = SystemState::ERROR;
    }
};

// =============================================================================
// DISPLAY CACHE (for efficient partial updates)
// =============================================================================

struct DisplayCache {
    int16_t  throttle = -1;
    bool     armed    = false;
    float    voltage  = -1.0f;
    uint16_t speed    = 0xFFFF;
    uint8_t  current  = 0xFF;
    int8_t   tempMOS  = -99;
    FlightMode mode   = FlightMode::MANUAL;
    
    void invalidate() {
        throttle = -1;
        armed = false;
        voltage = -1.0f;
        speed = 0xFFFF;
        current = 0xFF;
        tempMOS = -99;
    }
};

// =============================================================================
// EVENT TYPES (for state machine)
// =============================================================================

enum class Event : uint8_t {
    NONE,
    ARM_REQUEST,
    DISARM_REQUEST,
    THROTTLE_CHANGE,
    MODE_CHANGE,
    ESC_TIMEOUT,
    ESC_ERROR,
    LOW_VOLTAGE,
    OVERHEAT
};
