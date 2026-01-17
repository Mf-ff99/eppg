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
    uint32_t lastHeartbeat = 0;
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
    
    Serial.print("[INIT] CAN bus... ");
    CAN().begin();
    Serial.println("OK");
    
    Serial.print("[INIT] Display... ");
    LCD().begin();
    Serial.println("OK");
    
    Serial.print("[INIT] Inputs... ");
    Input().begin();
    Serial.println("OK");
    
    Serial.println("\n[READY] Controls:");
    Serial.println("  SPACE = arm/disarm");
    Serial.println("  0-9   = throttle preset");
    Serial.println("  +/-   = adjust throttle");
    Serial.println("  M     = cycle flight mode");
    Serial.println("  P     = toggle pot control");
    Serial.println("  B     = reset battery tracking");
    Serial.println("  ?     = status\n");
}

// =============================================================================
// MAIN LOOP
// =============================================================================

void loop() {
    uint32_t now = millis();
    
    // Always process incoming CAN messages
    CAN().process();
    
    // Send our heartbeat at 1Hz to announce presence on bus
    // This triggers ESC to start broadcasting telemetry
   //  if (now - lastHeartbeat >= 1000) {
   //      lastHeartbeat = now;
   //      CAN().sendHeartbeat();
   //  }
    
    // Update state machine (safety checks, auto-transitions)
    SM().update();
    
    // Process user input
    Input().process();
    
    // Send throttle commands
    // When armed: 100hz with actual throttle value
    // When disarmed: 10Hz with zero throttle (keeps ESC awake for telemetry)
    // NOTE: Skip if pot is enabled (pot sends directly via input handler)
    uint32_t throttleInterval = SM().isArmed() ? Config::Timing::THROTTLE_SEND : 100;
    if (!Input().isPotEnabled() && (now - lastThrottleSend >= throttleInterval)) {
        lastThrottleSend = now;
        // Send throttle as PWM value
        uint16_t pwmValue = SM().isArmed() ? (1050 + (SM().throttle() * 900 / 100)) : 950;
        CAN().sendThrottle(pwmValue);
    }
    
    // Update display at 5Hz
    if (now - lastDisplayUpdate >= Config::Timing::DISPLAY_UPDATE) {
        lastDisplayUpdate = now;
        LCD().update();
    }
}
