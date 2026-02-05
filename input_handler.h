/**
 * input_handler.h - Icarus-II Input Handler
 * 
 * Processes serial commands, buttons, and potentiometer input.
 */

#pragma once
#include "types.h"
#include "config.h"

class InputHandler {
public:
    // Get singleton instance
    static InputHandler& instance();
    
    // Initialize inputs (buttons, pot)
    void begin();
    
    // Process all inputs (call in main loop)
    void process();
    
    // Enable/disable potentiometer control
    void setPotEnabled(bool enabled) { /* Use Config::Throttle::POT_ENABLE instead */ }
    bool isPotEnabled() const { return Config::Throttle::POT_ENABLE; }

private:
    InputHandler() = default;
    
    // Input processors
    void processSerial();
    void processButtons();
    void processPotentiometer();
    
    // Arm button sequence: press once, then press+hold 500ms
    enum class ArmState { IDLE, WAIT_SECOND_PRESS, HOLDING };
    ArmState _armState = ArmState::IDLE;
    uint32_t _firstPressTime = 0;    // When first press was released
    uint32_t _holdStartTime = 0;     // When second press started
    bool _lastButtonState = HIGH;    // Previous button reading
    
    // Button debounce
    uint32_t _lastButtonChange = 0;
    static constexpr uint32_t DEBOUNCE_MS = 30;
    static constexpr uint32_t ARM_HOLD_MS = 500;      // Hold time to arm
    static constexpr uint32_t SECOND_PRESS_WINDOW = 1000;  // Time window for second press
    
    // Potentiometer smoothing
    int16_t _potValue = 0;
    static constexpr int POT_SAMPLES = 3;
    int16_t _potBuffer[POT_SAMPLES] = {0};
    uint8_t _potIndex = 0;
};

// Global accessor
inline InputHandler& Input() { return InputHandler::instance(); }
