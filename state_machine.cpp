/**
 * state_machine.cpp - Icarus-II State Machine Implementation
 */

#include "state_machine.h"
#include "esc_can.h"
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
            // Could auto-reduce throttle here or do other safety things
            break;
            
        case Event::LOW_VOLTAGE:
            Serial.println("[SM] Low voltage warning!");
            break;
            
        case Event::HIGH_THROTTLE:
            Serial.println("[SM] High throttle warning!");
            break;
            
        default:
            break;
    }
}

void StateMachine::update() {
    uint32_t now = millis();
    
    // Update battery coulomb counting
    updateBattery();
    
    // Update warnings (every loop for responsiveness)
    updateWarnings();
    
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

void StateMachine:: setThrottlePercent(int percent) {
    setThrottle(Config::Throttle::MAX * percent / 100);
    Serial.print("[SM] Throttle: "); Serial.print(percent); Serial.println("%");
}

void StateMachine::adjustThrottle(int delta) {
    setThrottle(_control.throttle + delta);
    Serial.print("[SM] Throttle: "); Serial.println(_control.throttle);
    Serial.print("Throttle: "); Serial.println(_esc.throttle);
}

void StateMachine::setMode(FlightMode mode) {
    _control.mode = mode;
    Serial.print("[SM] Mode: "); Serial.println(modeString());
}

void StateMachine::cycleMode() {
    uint8_t next = (static_cast<uint8_t>(_control.mode) + 1) % 3;
    setMode(static_cast<FlightMode>(next));
}

bool StateMachine::safeToArm() const {
    // Check throttle is at zero, this only works for serial control mode
    if (_control.throttle != 0 && !isArmed()) {
        Serial.println("[SM] Cannot arm - throttle not zero");
        return false;
    }

    // // if pot is greater than 40 and we are unarmed, return false
    // if (_potValue > 40 && !isArmed()) {
    //     Serial.println("[SM] Cannot arm - pot value is too high");
    //     return false;
    // }
    
    // Check potentiometer is near zero (if pot control is enabled)
    if (Config::Throttle::POT_ENABLE) {
        Serial.print("[SM] Pot value: "); Serial.println(_potValue);
        if (_potValue > 50) {  // Allow small noise margin
            Serial.println("[SM] Cannot arm - move throttle to zero");
            return false;
        }
    }
    
    // Check ESC is responding (getting telemetry)
    // @mark: !important! disabled for debugging purposes, enable when read to fly.
    if (!_esc.isFresh() && !isArmed()) {
        Serial.println("[SM] Cannot arm - no ESC data");
        return false;
    }
    
    // Check temperature (if we have temp data)
    // @mark: !important! disabled for debugging purposes, enable when read to fly.
    if (_esc.tempMOS > 80 && !isArmed()) {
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

void StateMachine::updateWarnings() {
    using namespace Config::Battery;
    
    // Only check warnings if we have valid ESC data
    if (!_esc.isFresh()) {
        _warnings.set(Warning::ESC_COMM_LOST);
    } else {
        _warnings.clear(Warning::ESC_COMM_LOST);
        
        // Voltage warnings
        if (_esc.voltage > 40) {  // Only check if we have valid voltage
            if (_esc.voltage <= VOLTAGE_EMPTY) {
                _warnings.set(Warning::CRITICAL_VOLTAGE);
                _warnings.set(Warning::LOW_VOLTAGE);
            } else if (_esc.voltage <= VOLTAGE_WARNING) {  // 93V warning threshold
                _warnings.clear(Warning::CRITICAL_VOLTAGE);
                _warnings.set(Warning::LOW_VOLTAGE);
            } else {
                _warnings.clear(Warning::CRITICAL_VOLTAGE);
                _warnings.clear(Warning::LOW_VOLTAGE);
            }
        }
        
        // Temperature warnings
        if (_esc.tempMOS > 80) {
            _warnings.set(Warning::OVERHEAT_MOS);
        } else if (_esc.tempMOS < 75) {  // Hysteresis
            _warnings.clear(Warning::OVERHEAT_MOS);
        }
        
        if (_esc.tempMotor > 100) {
            _warnings.set(Warning::OVERHEAT_MOTOR);
        } else if (_esc.tempMotor < 90) {
            _warnings.clear(Warning::OVERHEAT_MOTOR);
        }
        
        // Battery SOC warning
        float soc = batterySOC();
        if (soc < 15) {
            _warnings.set(Warning::LOW_BATTERY_SOC);
        } else if (soc > 20) {
            _warnings.clear(Warning::LOW_BATTERY_SOC);
        }

        // ESC d/c loss warning
        if (!_esc.isFresh()) {
            _warnings.set(Warning::ESC_COMM_LOST);
        } else {
            _warnings.clear(Warning::ESC_COMM_LOST);
        }

        // high throttle warning if throttle is greater than 40 and user tries to arm
        if (!isArmed() && _potValue > 40) {
            _warnings.set(Warning::HIGH_THROTTLE);
            Serial.println("[SM] High throttle warning!");
            // print the throttle value
            Serial.print("[SM] Throttle at throttle warning: "); Serial.println(_control.throttle);
        } else {
            _warnings.clear(Warning::HIGH_THROTTLE);
        }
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
            // Attach servo when armed
            CAN().armServo();
            break;
        case SystemState::DISARMED:
            // Detach servo when disarmed
            CAN().disarmServo();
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
    }
    return "???";
}

// =============================================================================
// BATTERY TRACKING
// =============================================================================

void StateMachine::updateBattery() {
    uint32_t now = millis();
    
    // First call - initialize timestamp
    if (_lastBatteryUpdate == 0) {
        _lastBatteryUpdate = now;
        return;
    }
    
    // Calculate time delta in hours
    uint32_t deltaMs = now - _lastBatteryUpdate;
    _lastBatteryUpdate = now;
    
    // Only accumulate if we have valid current data and ESC is responding
    if (!_esc.isFresh()) return;
    
    // Current is in 0.1A units, convert to Amps
    float currentAmps = _esc.current / 10.0f;
    
    // mAh = Amps * hours * 1000
    // deltaMs / 3600000 = hours
    float mahDelta = currentAmps * (deltaMs / 3600000.0f) * 1000.0f;
    _mahConsumed += mahDelta;
}

float StateMachine::batterySOC() const {
    // Combine voltage-based and coulomb counting estimates
    // Weight: 30% voltage, 70% coulomb counting (coulomb is more accurate during use)
    
    using namespace Config::Battery;
    
    // Voltage-based SOC (0-100)
    float voltageSoc = 0.0f;
    if (_esc.voltage >= VOLTAGE_FULL) {
        voltageSoc = 100.0f;
    } else if (_esc.voltage <= VOLTAGE_EMPTY) {
        voltageSoc = 0.0f;
    } else {
        voltageSoc = ((_esc.voltage - VOLTAGE_EMPTY) / VOLTAGE_RANGE) * 100.0f;
    }
    
    // Coulomb counting SOC (0-100)
    float coulombSoc = ((CAPACITY_MAH - _mahConsumed) / CAPACITY_MAH) * 100.0f;
    coulombSoc = constrain(coulombSoc, 0.0f, 100.0f);
    
    // If we haven't used much power yet, rely more on voltage
    // As we use more power, rely more on coulomb counting
    float usageRatio = _mahConsumed / CAPACITY_MAH;  // 0 to 1
    float voltageWeight = 0.7f - (usageRatio * 0.5f);  // 0.7 -> 0.2 as battery depletes
    voltageWeight = constrain(voltageWeight, 0.2f, 0.7f);
    
    float soc = (voltageSoc * voltageWeight) + (coulombSoc * (1.0f - voltageWeight));
    return constrain(soc, 0.0f, 100.0f);
}

float StateMachine::batteryMAhRemaining() const {
    float remaining = Config::Battery::CAPACITY_MAH - _mahConsumed;
    return max(0.0f, remaining);
}

void StateMachine::resetBatteryTracking() {
    _mahConsumed = 0.0f;
    _lastBatteryUpdate = millis();
    Serial.println("[SM] Battery tracking reset");
}
