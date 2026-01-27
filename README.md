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

### CAN/Power Harness
| Signal | Pin  | Notes   |
|--------|------|---------|
| CAN H  | canH | rp->ESC |
| CAN L  | canL | rp->ESC |
| GND    | gnd  | rp->ESC |
| GND(y) | gnd-y| rp->BEC |
| 5v     | batt | rp->BEC | 