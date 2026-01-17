/**
 * display.h - Icarus-II Display
 * 
 * Handles ST7789 TFT display rendering with efficient partial updates.
 */

#pragma once
#include "types.h"
#include "config.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

class Display {
public:
    static Display& instance();
    
    void begin();
    
    void drawStatic();
    
    void update();
    
    void refresh();
    
    Adafruit_ST7789& tft() { return _tft; }

private:
    Display();
    
    // Individual update methods
    void updateThrottleBar();
    void updateWarnings();
    void updateVoltage();
    void updateBattery();
    void updateRpmAmps();
    void updateTemp();
    void updateMode();
    void updateArmed();
    
    // Helper template to check value changes
    template<typename T>
    bool changed(T& cached, T current, T threshold = 0) {
        if (abs(current - cached) > threshold) {
            cached = current;
            return true;
        }
        return false;
    }
    
    Adafruit_ST7789 _tft;
    DisplayCache _cache;
};

// Global accessor
inline Display& LCD() { return Display::instance(); }
