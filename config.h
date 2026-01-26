/**
 * config.h - Icarus-II Configuration
 * 
 * All hardware pins, timing, and protocol constants in one place.
 */

#pragma once
#include <Arduino.h>

namespace Config {

// =============================================================================
// HARDWARE PINS
// =============================================================================

namespace Pins {
    // Display (software SPI to avoid CAN conflict)
    constexpr uint8_t TFT_CS   = 13;
    constexpr uint8_t TFT_DC   = 9;
    constexpr uint8_t TFT_MOSI = 11;
    constexpr uint8_t TFT_SCK  = 6;
    constexpr int8_t  TFT_RST  = -1;
    
    // Potentiometer
    constexpr uint8_t POT      = 26;  // A0 on RP2040
    constexpr uint8_t PWM_PIN  = 27;
    
    // Buttons
    constexpr uint8_t BTN_ARM  = 24;
    constexpr uint8_t BTN_MODE = 25;
}

// =============================================================================
// DRONECAN PROTOCOL
// =============================================================================

namespace DroneCAN {
    constexpr uint8_t  NODE_ID       = 10;
    
    // Message types
    constexpr uint16_t MSG_HEARTBEAT = 341;
    constexpr uint16_t MSG_ESC_CMD   = 1030;
    constexpr uint16_t MSG_ESC_STATUS = 1034;
    constexpr uint16_t MSG_INFO_1    = 20130;  // XC: Speed, current, status
    constexpr uint16_t MSG_INFO_2    = 20131;  // XC: Voltage, throttle, temps
}

// =============================================================================
// THROTTLE
// =============================================================================

namespace Throttle {
    constexpr int16_t MIN          = 0;
    constexpr int16_t MAX          = 100;    // 0-100% throttle
    constexpr int16_t STEP         = 1;      // 1% step
    constexpr bool POT_ENABLE      = true;

    // pwm
    constexpr int16_t PWM_MIN          = 1020;
    constexpr int16_t PWM_MAX          = 1950;
    constexpr int16_t PWM_DEADBAND     = 20;
}

// =============================================================================
// TIMING (milliseconds)
// =============================================================================

namespace Timing {
    constexpr uint32_t THROTTLE_SEND   = 10;   // 100Hz throttle commands
    constexpr uint32_t DISPLAY_UPDATE  = 200;  // 5Hz display refresh
    constexpr uint32_t HEARTBEAT_TIMEOUT = 2000; // ESC heartbeat timeout
    constexpr uint32_t INPUT_DEBOUNCE  = 50;   // Button debounce
}

// =============================================================================
// DISPLAY LAYOUT
// =============================================================================

namespace Layout {
    constexpr int SCREEN_W   = 320;
    constexpr int SCREEN_H   = 240;
    
    constexpr int BAR_H      = 40;    // Throttle bar height
    constexpr int BAR_TEXT_W = 75;    // Width reserved for % text
    
    constexpr int MAIN_Y     = BAR_H; // Main data area start
    constexpr int MAIN_H     = 150;   // Main data area height
    
    constexpr int BOTTOM_Y   = 190;   // Bottom row start
    constexpr int BOTTOM_H   = 50;    // Bottom row height
}

// =============================================================================
// BATTERY
// =============================================================================

namespace Battery {
    constexpr float CAPACITY_MAH    = 30000.0f;  // 30Ah battery
    constexpr float VOLTAGE_FULL    = 104.4f;    // 100% SoC
    constexpr float VOLTAGE_EMPTY   = 84.0f;     // 0% SoC
    constexpr float VOLTAGE_RANGE   = VOLTAGE_FULL - VOLTAGE_EMPTY;
    constexpr float VOLTAGE_WARNING = 90.0f;
}

// =============================================================================
// COLORS (RGB565)
// =============================================================================

namespace Colors {
    constexpr uint16_t BG     = 0xFFFF;  // White
    constexpr uint16_t TEXT   = 0x0000;  // Black
    constexpr uint16_t GRAY   = 0x7BEF;
    constexpr uint16_t RED    = 0xF800;
    constexpr uint16_t GREEN  = 0x07E0;
    constexpr uint16_t ORANGE = 0xFD20;
    constexpr uint16_t YELLOW = 0xFFE0;
    constexpr uint16_t CYAN   = 0x07FF;
    constexpr uint16_t BLUE   = 0x001F;
}

} // namespace Config
