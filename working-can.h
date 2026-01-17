/**
 * RP2040 XC-DroneCAN ESC Controller
 * 
 * Throttle range: 0-2048 (XC native)
 * Mapped to DroneCAN 14-bit with proper scaling
 */

 #include <Arduino.h>
 #include "can.h"
 
 Adafruit_MCP2515 mcp(CS_PIN);
 
 #define MY_NODE_ID          10
 #define MSG_HEARTBEAT       341
 #define MSG_ESC_RAW_CMD     1030
 #define MSG_INFO_1          20130   // Speed, current, status
 #define MSG_INFO_2          20131   // Voltage, throttle, temps
 
 // XC ESC uses 0-2048 range internally
 #define THROTTLE_MIN        0
 #define THROTTLE_MAX        2048
 
 // Telemetry
 struct {
     uint32_t uptime;
     uint8_t mode;
     
     // From MSG 20131
     float voltage;
     uint16_t throttleESC;
     int8_t tempMOS, tempCap, tempMotor;
     
     // From MSG 20130
     uint16_t speed;
     uint8_t current;        // Try single byte for current
     uint16_t status;
     
     // Raw for debugging
     uint8_t raw20130[7];
 } esc;
 
 uint8_t transferId = 0;
 bool armed = false;
 int16_t throttleCmd = 0;    // 0-2048 range
 bool showRaw = false;
 
 void setup() {
     Serial.begin(115200);
     while (!Serial) delay(10);
 
     Serial.println("\n╔══════════════════════════════════════╗");
     Serial.println("║    XC-DroneCAN ESC Controller        ║");
     Serial.println("║    Throttle: 0-2048 (1-100%)         ║");
     Serial.println("╚══════════════════════════════════════╝\n");
 
     if (!mcp.begin(CAN_BAUDRATE)) {
         Serial.println("ERROR: CAN init failed!");
         while (1) delay(10);
     }
     
     Serial.println("Controls:");
     Serial.println("  SPACE  = Arm/Disarm");
     Serial.println("  0-9    = Throttle % (1=10%, 9=90%)");
     Serial.println("  +/-    = Fine adjust ±20");
     Serial.println("  r      = Toggle raw debug");
     Serial.println();
 
     Serial.print("CS_PIN = "); Serial.println(CS_PIN);
     
     memset(&esc, 0, sizeof(esc));
 }
 
 void loop() {
     processCANMessages();
     
     // Send throttle at 100Hz when armed
     static uint32_t lastSend = 0;
     if (armed && millis() - lastSend >= 10) {
         lastSend = millis();
         sendThrottle(throttleCmd);
     }
     
     handleInput();
     
     // Update display at 2Hz
     static uint32_t lastDisp = 0;
     if (millis() - lastDisp >= 500) {
         lastDisp = millis();
         printTelemetry();
     }
 }
 
 void handleInput() {
     if (!Serial.available()) return;
     char c = Serial.read();
     
     switch (c) {
         case ' ':
             armed = !armed;
             if (!armed) throttleCmd = 0;
             Serial.println(armed ? "\n▶ ARMED" : "\n■ DISARMED");
             break;
             
         case '0':
             if (armed) {
                 throttleCmd = 0;
                 Serial.println("▶ Throttle 0%");
             }
             break;
             
         case '1': case '2': case '3': case '4': case '5':
         case '6': case '7': case '8': case '9':
             if (armed) {
                 int pct = (c - '0') * 10;
                 throttleCmd = THROTTLE_MAX * pct / 100;
                 Serial.print("▶ Throttle ");
                 Serial.print(pct);
                 Serial.print("% = ");
                 Serial.println(throttleCmd);
             }
             break;
             
         case '+': case '=':
             if (armed) {
                 throttleCmd = min(throttleCmd + 20, THROTTLE_MAX);
                 Serial.print("▶ ");
                 Serial.print(throttleCmd);
                 Serial.print(" (");
                 Serial.print(throttleCmd * 100 / THROTTLE_MAX);
                 Serial.println("%)");
             }
             break;
             
         case '-': case '_':
             if (armed) {
                 throttleCmd = max(throttleCmd - 20, THROTTLE_MIN);
                 Serial.print("▶ ");
                 Serial.print(throttleCmd);
                 Serial.print(" (");
                 Serial.print(throttleCmd * 100 / THROTTLE_MAX);
                 Serial.println("%)");
             }
             break;
             
         case 'r': case 'R':
             showRaw = !showRaw;
             Serial.print("▶ Raw debug: ");
             Serial.println(showRaw ? "ON" : "OFF");
             break;
     }
 }
 
//  void sendThrottle(int16_t value) {
//      // Build CAN ID for esc.RawCommand (1030)
//      uint32_t canId = ((uint32_t)16 << 24) | ((uint32_t)MSG_ESC_RAW_CMD << 8) | MY_NODE_ID;
     
//      // Scale 0-2048 to 14-bit range (0-8191) for DroneCAN
//      // This maps our 1% to actual motor movement
//      int16_t scaled = (int32_t)value * 8191 / 2048;
     
//      uint8_t data[3];
//      data[0] = scaled & 0xFF;
//      data[1] = (scaled >> 8) & 0x3F;
//      data[2] = 0xC0 | (transferId++ & 0x1F);
     
//      mcp.beginExtendedPacket(canId);
//      for (int i = 0; i < 3; i++) mcp.write(data[i]);
//      mcp.endPacket();
//  }

// Send 4 ESC throttle values (0-16383) in one group
void sendThrottle(int16_t value) {
    // Build CAN ID for esc.RawCommand (1030)
    throttle &= 0x3FFF;

    // DroneCAN expects 14-bit throttle in a 2-byte message (MSB first)
    uint8_t outBytes[2];
    outBytes[0] = (throttle >> 6) & 0xFF;  // high 8 bits
    outBytes[1] = ((throttle & 0x3F) << 2); // low 6 bits shifted to upper part of byte

    // --- DEBUG LOGGING ---
    Serial.print("[DBG] Throttle input: ");
    Serial.print(throttle);
    Serial.print(" => Bytes: ");
    for (int i = 0; i < 2; i++) {
        if (outBytes[i] < 16) Serial.print("0");
        Serial.print(outBytes[i], HEX);
        Serial.print(" ");
    }
    Serial.println();


    // Send CAN packet
    mcp.beginExtendedPacket(canId);
    for (int i = 0; i < 3; i++) mcp.write(data[i]);
    mcp.endPacket();

    // Log packet confirmation
    Serial.println("[DEBUG] CAN packet sent.");
}

 
 void processCANMessages() {
     int packetSize = mcp.parsePacket();
     if (packetSize <= 0 || !mcp.packetExtended()) return;
     
     uint32_t canId = mcp.packetId();
     if ((canId >> 7) & 0x01) return;
     
     uint16_t msgType = (canId >> 8) & 0xFFFF;
     
     uint8_t data[8], len = 0;
     while (mcp.available() && len < 8) data[len++] = mcp.read();
     
     switch (msgType) {
         case MSG_HEARTBEAT:
             if (len > 5) {
                 esc.uptime = data[0] | (data[1] << 8) | 
                              ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
                 esc.mode = (data[4] >> 2) & 0x07;
             }
             break;
             
         case MSG_INFO_1:
             // Store raw for analysis
             memcpy(esc.raw20130, data, min(7, (int)len));
             
             if (len > 6) {
                 // Bytes 0-1: Speed (eRPM)
                 esc.speed = data[0] | (data[1] << 8);
                 
                 // Try byte 3 alone as current (0.1A units)
                 esc.current = data[3];
                 
                 // Bytes 4-5: Status
                 esc.status = data[4] | (data[5] << 8);
             }
             break;
             
         case MSG_INFO_2:
             if (len > 7) {
                 esc.throttleESC = data[0] | (data[1] << 8);
                 esc.voltage = (data[2] | (data[3] << 8)) / 10.0;
                 esc.tempMOS = data[4] - 40;
                 esc.tempCap = data[5] - 40;
                 esc.tempMotor = data[6] - 40;
             }
             break;
     }
 }
 
 void printTelemetry() {
     const char* modeStr[] = {"OPER", "INIT", "MAINT", "SWUP"};
     
     Serial.println();
     Serial.println("┌────────────────────────────────────────┐");
     
     // Status bar
     Serial.print("│  ");
     Serial.print(armed ? "🟢 ARMED " : "⚫ OFF   ");
     Serial.print("│ ");
     Serial.print(modeStr[esc.mode & 3]);
     Serial.print(" │ ");
     Serial.print(esc.uptime);
     Serial.println("s              │");
     
     Serial.println("├────────────────────────────────────────┤");
     
     // Voltage & Current
     Serial.print("│  VOLTAGE:     ");
     Serial.print(esc.voltage, 1);
     Serial.println(" V                 │");
     
     Serial.print("│  CURRENT:     ");
     Serial.print(esc.current / 10.0, 1);
     Serial.println(" A                  │");
     
     // Speed
     Serial.print("│  SPEED:       ");
     Serial.print(esc.speed);
     Serial.println(" eRPM                │");
     
     // Throttle
     Serial.print("│  THROTTLE:    ");
     int pct = throttleCmd * 100 / THROTTLE_MAX;
     Serial.print(pct);
     Serial.print("% (");
     Serial.print(throttleCmd);
     Serial.print(") → ESC: ");
     Serial.print(esc.throttleESC);
     Serial.println("     │");
     
     Serial.println("├────────────────────────────────────────┤");
     
     // Temperatures
     Serial.print("│  TEMPS:       ");
     Serial.print(esc.tempMOS);
     Serial.print("°C / ");
     Serial.print(esc.tempCap);
     Serial.print("°C / ");
     Serial.print(esc.tempMotor);
     Serial.println("°C       │");
     
     // Raw debug
     if (showRaw) {
         Serial.println("├────────────────────────────────────────┤");
         Serial.print("│  RAW: ");
         for (int i = 0; i < 7; i++) {
             if (esc.raw20130[i] < 0x10) Serial.print("0");
             Serial.print(esc.raw20130[i], HEX);
             Serial.print(" ");
         }
         Serial.println("      │");
     }
     
     Serial.println("└────────────────────────────────────────┘");
 }
 