# Icarus-II EPPG Controller

Electric Paramotor throttle controller using DroneCAN protocol.

## Hardware

### Microcontroller
- **Adafruit RP2040 CANbus Feather** - Dual-core ARM Cortex-M0+ with built-in MCP2515 CAN transceiver

### Display
- **Adafruit 2.0" 320x240 IPS TFT** (ST7789)

### ESC
- **XC ESC CH-300** w/ DroneCAN

## Pins used on rp2040

### Display (Software SPI)
| Signal | Pin | Notes |
|--------|------|-------|
| CS     | 13   | Chip select
| DC     | 9    | Data/Command
| MOSI   | 11   | 
| SCK    | 6    | Clock
| 5v     | USB  | power
| GND    |gnd-y | gnd Y

### POT pinout
| Signal | Pin  | Notes |
|--------|------|-------|
| 3.3v   |3.3v  |       
| GND    |gnd-y | Gnd Y      
| Analog |A0(26)|

### BMP pinout (via STEMMA QT JST SH connector)
| Signal | Pin  | Notes |
|--------|------|-------|
| sda    | sda  | 
| scl    | scl  |
| 5v     | 5v   |
| gnd    | gnd  |

### CAN/Power Harness
| Signal | Pin    | Notes   |
|--------|--------|---------|
| CAN H  | canH   | rp->ESC |
| CAN L  | canL   | rp->ESC |
| GND    | gnd    | rp->ESC |
| GND    |vbat-gnd| rp->BEC |
| 5v     | batt   | rp->BEC | 

### CAN/Power Harness notes
 - Two servo harnesses, male side exposed around rubber boot to allow depinning to feed through boot
 - no need for Y harness adapter, will be tied to battery circuit and exposed ground for CAN

### Display and POT
 - GND tied together in Y, terminating in 2 solder joints: GND -> POT gnd and Display ground 