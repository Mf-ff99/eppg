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
    ALT_HOLD,   // Maintain altitude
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
    OVERHEAT,
    HIGH_THROTTLE,
};

// =============================================================================
// WARNINGS
// =============================================================================

enum class Warning : uint8_t {
    NONE            = 0,
    LOW_VOLTAGE     = (1 << 0),  // Battery voltage below threshold
    HIGH_THROTTLE   = (1 << 2),  // Throttle is too high to arm
    CRITICAL_VOLTAGE= (1 << 3),  // Battery critically low
    OVERHEAT_MOS    = (1 << 4),  // MOSFET overheating
    OVERHEAT_MOTOR  = (1 << 5),  // Motor overheating
    ESC_COMM_LOST   = (1 << 6),  // ESC communication lost
    LOW_BATTERY_SOC = (1 << 7),  // Battery SOC low
};

struct Warnings {
    uint8_t flags = 0;
    
    void set(Warning w)   { flags |= static_cast<uint8_t>(w); }
    void clear(Warning w) { flags &= ~static_cast<uint8_t>(w); }
    void clearAll()       { flags = 0; }
    bool has(Warning w) const { return flags & static_cast<uint8_t>(w); }
    bool any() const      { return flags != 0; }
    
    // Get highest priority warning message
    const char* getMessage() const {
        if (has(Warning::CRITICAL_VOLTAGE)) return "!! LAND NOW !!";
        if (has(Warning::ESC_COMM_LOST))    return "! ESC D/C !";
        if (has(Warning::LOW_VOLTAGE))      return "!LOW VOLTAGE !";
        if (has(Warning::OVERHEAT_MOS))     return "! ESC OVERHEAT !";
        if (has(Warning::OVERHEAT_MOTOR))   return "!! MOTOR OVER TEMP !!";
        if (has(Warning::LOW_BATTERY_SOC))  return "! LOW BATT MAH !";
        if (has(Warning::HIGH_THROTTLE))    return "! ARMING DENIED !";
        return nullptr;
    }
};
