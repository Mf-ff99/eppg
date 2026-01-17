/**
 * display.cpp - Icarus-II Display Implementation
 */

#include "display.h"
#include "config.h"
#include "state_machine.h"
#include <cstring>

using namespace Config;
using namespace Config::Layout;
using namespace Config::Colors;

Display::Display() 
    : _tft(Pins::TFT_CS, Pins::TFT_DC, Pins::TFT_MOSI, Pins::TFT_SCK, Pins::TFT_RST) {
}

Display& Display::instance() {
    static Display display;
    return display;
}

void Display::begin() {
    _tft.init(240, 320);
    _tft.setRotation(1);
    drawStatic();
}

void Display::drawStatic() {
    // White background
    _tft.fillScreen(BG);
    
    // Throttle bar background (gray)
    _tft.fillRect(0, 0, SCREEN_W, BAR_H, GRAY);
    
    // Divider line under throttle bar
    _tft.drawFastHLine(0, BAR_H, SCREEN_W, TEXT);
    
    // Vertical divider in main area (voltage | rpm/amps)
    _tft.drawFastVLine(SCREEN_W/2, MAIN_Y, MAIN_H, GRAY);
    
    // Bottom row dividers
    _tft.drawFastHLine(0, BOTTOM_Y, SCREEN_W, TEXT);
    _tft.drawFastVLine(107, BOTTOM_Y, BOTTOM_H, GRAY);
    _tft.drawFastVLine(214, BOTTOM_Y, BOTTOM_H, GRAY);
    
    // Static labels in bottom row
    _tft.setTextColor(GRAY);
    _tft.setTextSize(1);
    _tft.setCursor(5, BOTTOM_Y + 5);
    _tft.print("TEMP");
    _tft.setCursor(112, BOTTOM_Y + 5);
    _tft.print("ALT");
    _tft.setCursor(219, BOTTOM_Y + 5);
    _tft.print("MODE");
    
    // Altitude placeholder
    _tft.setTextColor(TEXT, BG);
    _tft.setTextSize(2);
    _tft.setCursor(112, BOTTOM_Y + 22);
    _tft.print("---m");
    
    // Invalidate cache to force full update
    _cache.invalidate();
}

void Display::refresh() {
    _cache.invalidate();
    drawStatic();
    update();
}

void Display::update() {
    updateThrottleBar();
    updateWarnings();
    updateVoltage();
    updateBattery();
    updateRpmAmps();
    updateTemp();
    updateMode();
    updateArmed();
}

void Display::updateThrottleBar() {
    const ControlState& ctrl = SM().control();
    
    bool throttleChanged = ctrl.throttle != _cache.throttle;
    bool armedChanged = ctrl.isArmed() != _cache.armed;
    
    if (!throttleChanged && !armedChanged) return;
    
    // Armed state = border color
    uint16_t borderColor = ctrl.isArmed() ? GREEN : RED;
    _tft.drawRect(0, 0, SCREEN_W, BAR_H, borderColor);
    _tft.drawRect(1, 1, SCREEN_W-2, BAR_H-2, borderColor);
    
    int pct = ctrl.throttle * 100 / Throttle::MAX;
    uint16_t fillColor = GREEN;
    
    // Bar width calculation
    int barW = map(ctrl.throttle, 0, Throttle::MAX, 0, SCREEN_W - 4);
    int oldW = map(_cache.throttle < 0 ? 0 : _cache.throttle, 0, Throttle::MAX, 0, SCREEN_W - 4);
    
    // Update bar incrementally
    if (barW > oldW) {
        _tft.fillRect(2 + oldW, 4, barW - oldW, BAR_H - 8, fillColor);
    } else if (barW < oldW) {
        _tft.fillRect(2 + barW, 4, oldW - barW, BAR_H - 8, GRAY);
    }
    
    // Text area handling
    bool textOnBar = barW >= BAR_TEXT_W;
    uint16_t textBg = textOnBar ? fillColor : GRAY;
    
    // Fill text area to clear old digits
    _tft.fillRect(2, 4, BAR_TEXT_W, BAR_H - 8, textBg);
    
    // If bar partially covers text area, draw green portion
    if (barW > 0 && barW < BAR_TEXT_W) {
        _tft.fillRect(2, 4, barW, BAR_H - 8, fillColor);
    }
    
    // Draw percentage
    _tft.setTextColor(TEXT);
    _tft.setTextSize(3);
    _tft.setCursor(8, 9);
    if (pct < 100) _tft.print(" ");
    if (pct < 10) _tft.print(" ");
    _tft.print(pct);
    _tft.print("%");
    
    _cache.throttle = ctrl.throttle;
    _cache.armed = ctrl.isArmed();
}

void Display::updateWarnings() {
    static const char* lastMsg = nullptr;
    static bool wasWarning = false;
    
    const char* msg = SM().warnings().getMessage();
    bool hasWarning = (msg != nullptr);
    
    // Only update if warning state changed
    if (msg == lastMsg && hasWarning == wasWarning) return;
    lastMsg = msg;
    wasWarning = hasWarning;
    
    // Warning area: below throttle bar, full width
    constexpr int WARNING_Y = BAR_H + 2;
    constexpr int WARNING_H = 24;
    
    if (hasWarning) {
        // Draw warning background (red for critical, orange for warning)
        bool critical = SM().warnings().has(Warning::CRITICAL_VOLTAGE);
        uint16_t bgColor = critical ? RED : ORANGE;
        
        _tft.fillRect(0, WARNING_Y, SCREEN_W, WARNING_H, bgColor);
        
        // Draw warning text centered
        _tft.setTextColor(critical ? Config::Colors::BG : TEXT, bgColor);
        _tft.setTextSize(2);
        
        // Center the text
        int textLen = strlen(msg);
        int textW = textLen * 12;  // Size 2 = 12px per char
        int textX = (SCREEN_W - textW) / 2;
        _tft.setCursor(textX, WARNING_Y + 4);
        _tft.print(msg);
    } else {
        // Clear warning area back to background
        _tft.fillRect(0, WARNING_Y, SCREEN_W, WARNING_H, BG);
        // Redraw the divider line
        _tft.drawFastHLine(0, BAR_H, SCREEN_W, TEXT);
    }
}

void Display::updateVoltage() {
    float voltage = SM().esc().voltage;
    if (abs(voltage - _cache.voltage) < 0.1f) return;
    
    _tft.setTextColor(TEXT, BG);
    _tft.setTextSize(4);
    _tft.setCursor(-5, MAIN_Y + 55);
    if (voltage < 100) _tft.print(" ");

    if (voltage < 10) {
        _tft.print(0.0f, 1);
    } else {
        _tft.print(voltage, 1);
    }
    _tft.print("V");
    
    _cache.voltage = voltage;
}

void Display::updateBattery() {
    static float lastSoc = -1.0f;
    float soc = SM().batterySOC();
    
    // Only update if changed by more than 0.5%
    if (abs(soc - lastSoc) < 0.5f && lastSoc >= 0) return;
    lastSoc = soc;
    
    // Left div is 160px wide, center everything in it
    constexpr int DIV_W = 160;
    constexpr int BAR_W = 140;  // Wider bar
    constexpr int BAR_H = 18;   // Taller bar
    constexpr int BAR_X = (DIV_W - BAR_W) / 2;  // Centered: (160-140)/2 = 10
    
    // Position below voltage
    int y = MAIN_Y + 95;
    
    // Clear area
    _tft.fillRect(0, y, DIV_W, 55, BG);
    
    // SOC percentage
    uint16_t socColor = soc > 50 ? GREEN : (soc > 20 ? YELLOW : RED);
    
    _tft.setTextColor(TEXT, BG);
    _tft.setTextSize(2);
    _tft.setCursor(5, y - 2);
    if ((int)soc < 100) _tft.print(" ");
    if ((int)soc < 10) _tft.print(" ");
    _tft.print((int)soc);
    _tft.print("%");
    
    // Draw battery bar centered
    int barY = y + 22;
    int fillW = (int)(BAR_W * soc / 100.0f);
    
    // Battery outline
    _tft.drawRect(BAR_X, barY, BAR_W, BAR_H, TEXT);
    _tft.fillRect(BAR_X + BAR_W, barY + 4, 4, BAR_H - 8, TEXT);  // Battery tip
    
    // Fill
    if (fillW > 0) {
        _tft.fillRect(BAR_X + 2, barY + 2, fillW - 4, BAR_H - 4, socColor);
    }
    // Clear unfilled portion
    if (fillW < BAR_W - 4) {
        _tft.fillRect(BAR_X + 2 + fillW, barY + 2, BAR_W - fillW - 4, BAR_H - 4, BG);
    }
}

void Display::updateArmed() {
    static bool lastArmed = false;
    bool armed = SM().isArmed();
    // if (armed == lastArmed) return;
    lastArmed = armed;
    
    _tft.fillCircle(20, MAIN_Y + 15, 10, armed ? GREEN : RED);
}

void Display::updateRpmAmps() {
    const ESCTelemetry& esc = SM().esc();
    
    bool rpmChanged = abs((int)esc.speed - (int)_cache.speed) > 5;
    bool ampsChanged = esc.current != _cache.current;
    
    if (!rpmChanged && !ampsChanged) return;
    
    // RPM
    if (rpmChanged) {
        _tft.setTextColor(TEXT, BG);
        _tft.setTextSize(2);
        _tft.setCursor(186, MAIN_Y + 50);
        if (esc.speed < 10000) _tft.print(" ");
        if (esc.speed < 1000) _tft.print(" ");
        if (esc.speed < 100) _tft.print(" ");
        if (esc.speed < 10) _tft.print(" ");
        _tft.print(esc.speed);
        _tft.print(" RPM");
        _cache.speed = esc.speed;
    }
    
    // Amps
    if (ampsChanged) {
        _tft.setTextColor(TEXT, BG);
        _tft.setTextSize(2);
        _tft.setCursor(198, MAIN_Y + 85);
        float curr = esc.current / 10.0f;
        if (curr < 100) _tft.print(" ");
        if (curr < 10) _tft.print(" ");
        _tft.print(curr, 1);
        _tft.print(" A");
        _cache.current = esc.current;
    }
}

void Display::updateTemp() {
    int8_t temp = SM().esc().tempMOS;
    if (temp == _cache.tempMOS) return;
    
    uint16_t tempColor = temp > 70 ? RED : (temp > 50 ? ORANGE : TEXT);
    
    _tft.setTextColor(tempColor, BG);
    _tft.setTextSize(2);
    _tft.setCursor(5, BOTTOM_Y + 22);
    if (temp < 100) _tft.print(" ");
    if (temp < 10) _tft.print(" ");
    _tft.print(temp);
    _tft.print((char)247);
    _tft.print("C");
    
    _cache.tempMOS = temp;
}

void Display::updateMode() {
    static bool firstDraw = true;
    FlightMode mode = SM().mode();
    
    if (!firstDraw && mode == _cache.mode) return;
    firstDraw = false;
    
    // Clear old mode text
    _tft.fillRect(219, BOTTOM_Y + 18, 100, 30, BG);
    
    _tft.setTextColor(TEXT, BG);
    _tft.setTextSize(2);
    _tft.setCursor(219, BOTTOM_Y + 22);
    _tft.print(SM().modeString());
    
    _cache.mode = mode;
}
