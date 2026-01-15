/**
 * state_machine.cpp - Icarus-II State Machine Implementation
 */

#include "state_machine.h"
#include <Arduino.h>

StateMachine& StateMachine::instance() {
    static StateMachine sm;
    return sm;
}

void StateMachine::processEvent(Event event) {
    switch (event) {
        case Event::ARM_REQUEST:
            if (safeToArm() && canTransition(_control.system, SystemState::ARMED)) {
                onExitState(_control.system);
                _control.system = SystemState::ARMED;
                onEnterState(SystemState::ARMED);
                Serial.println("[SM] >>> ARMED");
            } else {
                Serial.println("[SM] Cannot arm - safety check failed");
            }
            break;
            
        case Event::DISARM_REQUEST:
            if (canTransition(_control.system, SystemState::DISARMED)) {
                onExitState(_control.system);
                _control.disarm();
                onEnterState(SystemState::DISARMED);
                Serial.println("[SM] >>> DISARMED");
            }
            break;
            
        case Event::ESC_TIMEOUT:
        case Event::ESC_ERROR:
            Serial.println("[SM] ESC error - emergency disarm");
            _control.setError();
            break;
            
        case Event::OVERHEAT:
            Serial.println("[SM] Overheat detected!");
            // Could auto-reduce throttle here
            break;
            
        case Event::LOW_VOLTAGE:
            Serial.println("[SM] Low voltage warning!");
            break;
            
        default:
            break;
    }
}

void StateMachine::update() {
    uint32_t now = millis();
    
    // Periodic safety checks (every 500ms)
    if (now - _lastSafetyCheck >= 500) {
        _lastSafetyCheck = now;
        checkSafety();
    }
    
    // Auto-transition from INIT to DISARMED after ESC heartbeat
    if (_control.system == SystemState::INIT && _esc.isFresh()) {
        _control.system = SystemState::DISARMED;
        Serial.print("[SM] ESC detected - mode=");
        Serial.print(static_cast<uint8_t>(_esc.mode));
        Serial.print(" voltage=");
        Serial.print(_esc.voltage);
        Serial.println("V - ready");
    }
}

void StateMachine::setThrottle(int16_t value) {
    if (!isArmed()) return;
    _control.throttle = constrain(value, Config::Throttle::MIN, Config::Throttle::MAX);
}

void StateMachine::setThrottlePercent(int percent) {
    setThrottle(Config::Throttle::MAX * percent / 100);
    Serial.print("[SM] Throttle: "); Serial.print(percent); Serial.println("%");
}

void StateMachine::adjustThrottle(int delta) {
    setThrottle(_control.throttle + delta);
    Serial.print("[SM] Throttle: "); Serial.println(_control.throttle);
}

void StateMachine::setMode(FlightMode mode) {
    _control.mode = mode;
    Serial.print("[SM] Mode: "); Serial.println(modeString());
}

void StateMachine::cycleMode() {
    uint8_t next = (static_cast<uint8_t>(_control.mode) + 1) % 4;
    setMode(static_cast<FlightMode>(next));
}

bool StateMachine::safeToArm() const {
    // Check throttle is at zero
    if (_control.throttle != 0) {
        Serial.println("[SM] Cannot arm - throttle not zero");
        return false;
    }
    
    // Check ESC is responding (getting telemetry)
    if (!_esc.isFresh()) {
        Serial.println("[SM] Cannot arm - no ESC data");
        return false;
    }
    
    // Check temperature (if we have temp data)
    if (_esc.tempMOS > 80) {
        Serial.println("[SM] Cannot arm - ESC overheated");
        return false;
    }
    
    // All checks passed
    return true;
}

void StateMachine::checkSafety() {
    if (!isArmed()) return;
    
    // Check for ESC timeout
    if (!_esc.isFresh(Config::Timing::HEARTBEAT_TIMEOUT)) {
        processEvent(Event::ESC_TIMEOUT);
        return;
    }
    
    // Check temperature
    if (_esc.tempMOS > 90) {
        processEvent(Event::OVERHEAT);
    }
    
    // Check voltage (assuming 20S max = 84V nominal, warn at 75V)
    if (_esc.voltage > 10 && _esc.voltage < 75) {
        processEvent(Event::LOW_VOLTAGE);
    }
}

bool StateMachine::canTransition(SystemState from, SystemState to) const {
    // Define valid transitions
    switch (from) {
        case SystemState::INIT:
            return to == SystemState::DISARMED || to == SystemState::ERROR;
        case SystemState::DISARMED:
            return to == SystemState::ARMED || to == SystemState::ERROR;
        case SystemState::ARMED:
            return to == SystemState::DISARMED || to == SystemState::ERROR;
        case SystemState::ERROR:
            return to == SystemState::DISARMED;  // Can recover from error
    }
    return false;
}

void StateMachine::onEnterState(SystemState newState) {
    switch (newState) {
        case SystemState::ARMED:
            // Could trigger arming sound/LED here
            break;
        case SystemState::DISARMED:
            _control.throttle = 0;
            break;
        case SystemState::ERROR:
            _control.throttle = 0;
            break;
        default:
            break;
    }
}

void StateMachine::onExitState(SystemState oldState) {
    // Cleanup when leaving a state if needed
    (void)oldState;
}

const char* StateMachine::stateString() const {
    switch (_control.system) {
        case SystemState::INIT:     return "INIT";
        case SystemState::DISARMED: return "DISARMED";
        case SystemState::ARMED:    return "ARMED";
        case SystemState::ERROR:    return "ERROR";
    }
    return "???";
}

const char* StateMachine::modeString() const {
    switch (_control.mode) {
        case FlightMode::MANUAL:   return "MANUAL";
        case FlightMode::CRUISE:   return "CRUISE";
        case FlightMode::ALT_HOLD: return "ALT HOLD";
        case FlightMode::RTH:      return "RTH";
    }
    return "???";
}
