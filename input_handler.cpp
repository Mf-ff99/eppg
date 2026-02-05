/**
 * input_handler.cpp - Icarus-II Input Handler Implementation
 */

#include "input_handler.h"
#include "state_machine.h"
#include "esc_can.h"
#include <Arduino.h>

using namespace Config;

InputHandler& InputHandler::instance() {
    static InputHandler handler;
    return handler;
}

void InputHandler::begin() {
    // Setup arm button with internal pull-up (button connects to GND)
    pinMode(Pins::BTN_ARM, INPUT_PULLUP);
}

void InputHandler::process() {
    processSerial();
    processButtons();
    if (Throttle::POT_ENABLE) {
        processPotentiometer();
    }
}

void InputHandler::processSerial() {
    if (!Serial.available()) return;
    
    char c = Serial.read();
    
    switch (c) {
        // Arm/Disarm
        case ' ':
            if (SM().isArmed()) {
                SM().processEvent(Event::DISARM_REQUEST);
                CAN().emergencyStop();
            } else {
                SM().processEvent(Event::ARM_REQUEST);
            }
            break;
            
        // Throttle presets
        case '0': SM().setThrottlePercent(0);  break;
        case '1': SM().setThrottlePercent(10); break;
        case '2': SM().setThrottlePercent(20); break;
        case '3': SM().setThrottlePercent(30); break;
        case '4': SM().setThrottlePercent(40); break;
        case '5': SM().setThrottlePercent(50); break;
        case '6': SM().setThrottlePercent(60); break;
        case '7': SM().setThrottlePercent(70); break;
        case '8': SM().setThrottlePercent(80); break;
        case '9': SM().setThrottlePercent(90); break;
        
        // Throttle adjustment
        case '+': case '=':
            SM().adjustThrottle(+Throttle::STEP);
            break;
        case '-': case '_':
            SM().adjustThrottle(-Throttle::STEP);
            break;
            
        // Mode cycling
        case 'm': case 'M':
            SM().cycleMode();
            break;
            
        // Toggle potentiometer
        // case 'p': case 'P':
        //     _potEnabled = !_potEnabled;
        //     Serial.print("[Input] Pot control: ");
        //     Serial.println(_potEnabled ? "ON" : "OFF");
        //     break;
            
        // Reset battery tracking (use after recharge)
        case 'b': case 'B':
            SM().resetBatteryTracking();
            break;
            
        // Debug info
        case '?':
            Serial.println("\n=== Status ===");
            Serial.print("State: "); Serial.println(SM().stateString());
            Serial.print("Mode: "); Serial.println(SM().modeString());
            Serial.print("Throttle: "); Serial.println(SM().throttle());
            Serial.print("Voltage: "); Serial.println(SM().esc().voltage);
            Serial.print("Current: "); Serial.print(SM().esc().current / 10.0f); Serial.println("A");
            Serial.print("RPM: "); Serial.println(SM().esc().speed);
            Serial.print("Temp: "); Serial.println(SM().esc().tempMOS);
            Serial.print("Battery SOC: "); Serial.print(SM().batterySOC()); Serial.println("%");
            Serial.print("mAh Used: "); Serial.println(SM().batteryMAhUsed());
            Serial.print("mAh Remaining: "); Serial.println(SM().batteryMAhRemaining());
            break;
    }
}

void InputHandler::processButtons() {
    uint32_t now = millis();
    bool buttonPressed = (digitalRead(Pins::BTN_ARM) == LOW);
    
    // Debounce: ignore rapid changes
    bool stateChanged = (buttonPressed != _lastButtonState);
    if (stateChanged && (now - _lastButtonChange < DEBOUNCE_MS)) {
        return;  // Ignore bouncing
    }
    
    // DISARM: Single press when armed (quick safety disarm)
    if (SM().isArmed()) {
        if (stateChanged && buttonPressed) {
            SM().processEvent(Event::DISARM_REQUEST);
            CAN().emergencyStop();
            Serial.println("[BTN] Disarmed");
        }
        if (stateChanged) {
            _lastButtonChange = now;
            _lastButtonState = buttonPressed;
        }
        _armState = ArmState::IDLE;
        return;
    }
    
    // ARM: Double press with hold sequence
    switch (_armState) {
        case ArmState::IDLE:
            // Wait for first press to be released
            if (stateChanged && !buttonPressed) {
                // Button was just released - first press complete
                _firstPressTime = now;
                _armState = ArmState::WAIT_SECOND_PRESS;
                Serial.println("[BTN] First press - press again and hold to arm");
            }
            break;
            
        case ArmState::WAIT_SECOND_PRESS:
            // Timeout: window expired
            if (now - _firstPressTime > SECOND_PRESS_WINDOW) {
                _armState = ArmState::IDLE;
                Serial.println("[BTN] Arm cancelled - timeout");
                break;
            }
            // Second press started
            if (stateChanged && buttonPressed) {
                _holdStartTime = now;
                _armState = ArmState::HOLDING;
                Serial.println("[BTN] Hold for 500ms to arm...");
            }
            break;
            
        case ArmState::HOLDING:
            // Released before hold time - cancel
            if (stateChanged && !buttonPressed) {
                _armState = ArmState::IDLE;
                Serial.println("[BTN] Arm cancelled - released too early");
                break;
            }
            // Held long enough - attempt to arm!
            if (now - _holdStartTime >= ARM_HOLD_MS) {
                SM().processEvent(Event::ARM_REQUEST);
                Serial.println("[BTN] ARMED!");
                _armState = ArmState::IDLE;
            }
            break;
    }
    
    // Update state tracking
    if (stateChanged) {
        _lastButtonChange = now;
        _lastButtonState = buttonPressed;
    }
}

void InputHandler::processPotentiometer() {
    // Read and smooth potentiometer (always, for safety checks)
    int raw = analogRead(Pins::POT);
    
    // Add to circular buffer
    _potBuffer[_potIndex] = raw;
    _potIndex = (_potIndex + 1) % POT_SAMPLES;
    
    // Calculate average
    int32_t sum = 0;
    for (int i = 0; i < POT_SAMPLES; i++) {
        sum += _potBuffer[i];
    }
    int16_t avg = sum / POT_SAMPLES;
    
    // set global pot value for global safeties
    SM().setPotValue(avg);
    _potValue = avg;
    
    // Only send throttle commands when armed
    if (!SM().isArmed()) return;
    
    // Deadband at low end to prevent motor twitching at idle
    const int16_t DEADBAND = 20;  // ~2% of pot range
    
    // Three-point calibration for non-linear pot
    const int16_t POT_50_ADC = 57;       // ADC at physical 50%
    const int16_t POT_85_ADC = 236;      // ADC at physical 85%
    const int16_t POT_MAX_ADC = 1015;    // ADC at physical 100%
    
    uint16_t pulseWidth;
    uint16_t throttlePercent;
    
    if (_potValue < DEADBAND) {
        // Below deadband = true zero
        pulseWidth = 1020;
        throttlePercent = 0;
    } else {
        int16_t linearized;
        
        if (_potValue <= POT_50_ADC) {
            // Segment 1: ADC DEADBAND-POT_50_ADC → 0-50%
            linearized = ((_potValue - DEADBAND) * 50) / (POT_50_ADC - DEADBAND);
        } else if (_potValue <= POT_85_ADC) {
            // Segment 2: ADC POT_50_ADC-POT_85_ADC → 50-85%
            linearized = 50 + ((_potValue - POT_50_ADC) * 35) / (POT_85_ADC - POT_50_ADC);
        } else {
            // Segment 3: ADC POT_85_ADC-POT_MAX_ADC → 85-100%
            linearized = 85 + ((_potValue - POT_85_ADC) * 15) / (POT_MAX_ADC - POT_85_ADC);
        }
        
        // Clamp to 0-100
        if (linearized < 0) linearized = 0;
        if (linearized > 100) linearized = 100;
        
        throttlePercent = linearized;
        
        // Map to pulse width 1040-1475µs
        pulseWidth = 1040 + (throttlePercent * 435 / 100);
    }
    
    // @mark: this is technically wrong, we should be sending the pulse width to the state machine and let it handle sending to the ESCs
    CAN().sendThrottle(pulseWidth);
    
    // Update throttle state
    SM().setThrottlePercent(throttlePercent);

    Serial.print("ADC: "); Serial.print(_potValue);
    Serial.print(" -> "); Serial.print(throttlePercent);
    Serial.println("%");
}
