# Macro Keyboard V2 – QEM
### Quadrature Encoder Module

A dual rotary encoder module for **Macro Keyboard V2**, built around the STM32G0 microcontroller.

The module uses hardware timer-based quadrature decoding to track rotary encoder movements and communicates with the ESP32 master controller over I2C.

## Features
- Dual rotary encoder support
- Hardware quadrature decoding using STM32 timers
- Signed movement tracking (clockwise and anticlockwise)
- Interrupt-driven event notification
- I2C slave communication with register-based protocol
- ACK-based movement handling to prevent loss of unprocessed events

## Hardware
- **MCU:** STM32G030F6P6
- **Encoders:** 2 × incremental rotary encoders
- **Communication:** I2C
- **Master Controller:** ESP32

## Communication
The QEM operates as an I2C slave at address `0x30`.

| Register | Description |
|---|---|
| `0x00` | Attachment type |
| `0x01` | Number of inputs |
| `0x02` | Event flags |
| `0x03` | Acknowledgement flags |
| `0x10–0x11` | Encoder 1 movement |
| `0x12–0x13` | Encoder 2 movement |

Encoder movement is transmitted as signed 16-bit values, with positive values representing clockwise rotation and negative values representing anticlockwise rotation.

## Project Status
**Completed:** Dual encoder decoding, interrupt notification, I2C communication, and ACK-based event handling.

---

Part of the **Macro Keyboard V2** modular hardware project.