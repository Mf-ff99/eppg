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
    // Get singleton instance
    static Display& instance();
    
    // Initialize display
    void begin();
    
    // Full redraw of static elements
    void drawStatic();
    
    // Update dynamic elements (call at refresh rate)
    void update();
    
    // Force full refresh
    void refresh();
    
    // Get underlying display for custom drawing
    Adafruit_ST7789& tft() { return _tft; }

private:
    Display();
    
    // Individual update methods
    void updateThrottleBar();
    void updateVoltage();
    void updateRpmAmps();
    void updateTemp();
    void updateMode();
    
    // Helper to check if value changed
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
