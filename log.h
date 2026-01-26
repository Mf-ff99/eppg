class Log {
    Log();
    ~Log();

    void log(const char* message) {
        Serial.println(message);
    };
    void log(const char* message, int value) {
        Serial.println(message, value);
    };
    void log(const char* message, float value) {
        Serial.println(message, value);
    };
    void log(const char* message, double value) {
        Serial.println(message, value);
    };
    void log(const char* message, bool value) {
        Serial.println(message, value);
    };
};