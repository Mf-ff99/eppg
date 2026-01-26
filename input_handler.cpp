/**
 * input_handler.cpp - Icarus-II Input Handler Implementation
 */

#include "input_handler.h"
#include "state_machine.h"
#include "esc_can.h"
#include <Arduino.h>
#include "config.h"

using namespace Config;
using namespace Config::Throttle;

InputHandler& InputHandler::instance() {
    static InputHandler handler;
    return handler;
}

void InputHandler::begin() {
    // Setup button pins (future)
    // pinMode(Pins::BTN_ARM, INPUT_PULLUP);
    // pinMode(Pins::BTN_MODE, INPUT_PULLUP);
    
    // Setup potentiometer
    // pinMode(Pins::POT, INPUT);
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
    
    // Debounce check
    if (now - _lastButtonPress < Timing::INPUT_DEBOUNCE) return;
    
    // button handling
    // if (digitalRead(Pins::BTN_ARM) == LOW) {
    //     _lastButtonPress = now;
    //     if (SM().isArmed()) {
    //         SM().processEvent(Event::DISARM_REQUEST);
    //     } else {
    //         SM().processEvent(Event::ARM_REQUEST);
    //     }
    // }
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
    const int16_t DEADBAND = PWM_DEADBAND;  // ~2% of pot range
    
    uint16_t pulseWidth;
    
    uint16_t throttlePercent;
    
    if (_potValue < DEADBAND) {
        // Below deadband = true zero
        throttlePercent = 0;
    } else {
        // Map DEADBAND-1023 to 0-100%
        throttlePercent = ((_potValue - DEADBAND) * 100) / (1023 - DEADBAND);
    }
    
    // Update state machine - main loop handles sending to CAN
    SM().setThrottlePercent(throttlePercent);

    Serial.println("Throttle percent in pot processing: "); Serial.println(throttlePercent);
}
