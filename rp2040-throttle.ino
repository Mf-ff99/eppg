/**
 * Icarus-II ESC Controller
 * 
 * Hardware: Adafruit Feather RP2040 CAN + ST7789 Display
 * Protocol: XC-DroneCAN
 * 
 * Architecture:
 *   - StateMachine: Central state management with safety checks
 *   - ESCCan: DroneCAN protocol handler
 *   - Display: ST7789 TFT rendering
 *   - InputHandler: Serial, buttons, and potentiometer
 * 
 * Display wiring:
 *   CS=13, DC=9, MOSI=11, SCK=6, RST=-1
 *   NOTE: MOSI must be pin 11 (not 15) to avoid CAN SPI conflict
 */

#include <Arduino.h>
#include "config.h"
#include "types.h"
#include "state_machine.h"
#include "esc_can.h"
#include "display.h"
#include "input_handler.h"

// =============================================================================
// TIMING
// =============================================================================

namespace {
    uint32_t lastThrottleSend = 0;
    uint32_t lastDisplayUpdate = 0;
}

// =============================================================================
// SETUP
// =============================================================================

void setup() {
    Serial.begin(115200);
    delay(500);
    
    Serial.println("\n========================================");
    Serial.println("       EPPG     ");
    Serial.println("========================================\n");
    
    // Initialize CAN first (before display to avoid SPI conflicts)
    Serial.print("[INIT] CAN bus... ");
    CAN().begin();
    Serial.println("OK");
    
    // Initialize display
    Serial.print("[INIT] Display... ");
    LCD().begin();
    Serial.println("OK");
    
    // Initialize input handler
    Serial.print("[INIT] Inputs... ");
    Input().begin();
    Serial.println("OK");
    
    Serial.println("\n[READY] Controls:");
    Serial.println("  SPACE = arm/disarm");
    Serial.println("  0-9   = throttle preset");
    Serial.println("  +/-   = adjust throttle");
    Serial.println("  M     = cycle flight mode");
    Serial.println("  P     = toggle pot control");
    Serial.println("  ?     = status\n");
}

// =============================================================================
// MAIN LOOP
// =============================================================================

void loop() {
    uint32_t now = millis();
    
    // Always process incoming CAN messages
    CAN().process();
    
    // Update state machine (safety checks, auto-transitions)
    SM().update();
    
    // Process user input
    Input().process();
    
    // Send throttle at 50Hz when armed
    if (SM().isArmed() && (now - lastThrottleSend >= Config::Timing::THROTTLE_SEND)) {
        lastThrottleSend = now;
        CAN().sendThrottle(SM().throttle());
    }
    
    // Update display at 5Hz
    if (now - lastDisplayUpdate >= Config::Timing::DISPLAY_UPDATE) {
        lastDisplayUpdate = now;
        LCD().update();
    }
}
