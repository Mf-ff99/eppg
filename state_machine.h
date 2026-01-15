/**
 * state_machine.h - Icarus-II State Machine
 * 
 * Manages system state transitions with safety checks.
 */

#pragma once
#include "types.h"
#include "config.h"

class StateMachine {
public:
    // Get singleton instance
    static StateMachine& instance();
    
    // State access
    ControlState& control() { return _control; }
    const ControlState& control() const { return _control; }
    
    ESCTelemetry& esc() { return _esc; }
    const ESCTelemetry& esc() const { return _esc; }
    
    // Event processing
    void processEvent(Event event);
    void update();  // Call in main loop for timeout checks
    
    // Convenience methods
    bool isArmed() const { return _control.isArmed(); }
    SystemState state() const { return _control.system; }
    FlightMode mode() const { return _control.mode; }
    int16_t throttle() const { return _control.throttle; }
    
    // Throttle control
    void setThrottle(int16_t value);
    void setThrottlePercent(int percent);
    void adjustThrottle(int delta);
    
    // Mode control
    void setMode(FlightMode mode);
    void cycleMode();
    
    // Debug
    const char* stateString() const;
    const char* modeString() const;

private:
    StateMachine() = default;
    
    // State transition handlers
    void onEnterState(SystemState newState);
    void onExitState(SystemState oldState);
    bool canTransition(SystemState from, SystemState to) const;
    
    // Safety checks
    bool safeToArm() const;
    void checkSafety();
    
    ControlState _control;
    ESCTelemetry _esc;
    uint32_t _lastSafetyCheck = 0;
};

// Global accessor for convenience
inline StateMachine& SM() { return StateMachine::instance(); }
