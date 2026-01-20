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
    
    // Button state
    uint32_t _lastButtonPress = 0;
    
    // Potentiometer smoothing
    int16_t _potValue = 0;
    static constexpr int POT_SAMPLES = 3;
    int16_t _potBuffer[POT_SAMPLES] = {0};
    uint8_t _potIndex = 0;
};

// Global accessor
inline InputHandler& Input() { return InputHandler::instance(); }
