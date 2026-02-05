#ifndef LOG_H
#define LOG_H

#include <Arduino.h>

// Set to 0 to disable all debug logging
#define DEBUG_ENABLED 1

#if DEBUG_ENABLED
    #define LOG(msg)            Serial.println(msg)
    #define LOG_VAL(msg, val)   do { Serial.print(msg); Serial.println(val); } while(0)
    #define LOG_HEX(msg, val)   do { Serial.print(msg); Serial.println(val, HEX); } while(0)
    #define LOG_INLINE(msg)     Serial.print(msg)
#else
    #define LOG(msg)
    #define LOG_VAL(msg, val)
    #define LOG_HEX(msg, val)
    #define LOG_INLINE(msg)
#endif

#endif // LOG_H
