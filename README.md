# STM32 CAN-Based Vehicle Gas Monitoring and IoT System

## Project Overview

This project is a two-node embedded monitoring system developed using STM32F446RET6 microcontrollers. It monitors combustible gas levels, temperature and humidity inside a vehicle cabin and transfers sensor information between two controllers using the CAN bus.

The receiver node displays the received information on an OLED display and uses an ESP8266 Wi-Fi module to upload monitoring data to the ThingSpeak IoT platform.

## System Architecture

**Node 1 – Transmitter**
- STM32F446RET6 microcontroller
- MQ-6 gas sensor (analog output)
- AHT10 temperature and humidity sensor
- ADC-based gas-level monitoring
- I2C sensor communication
- CAN data transmission

**Node 2 – Receiver**
- STM32F446RET6 microcontroller
- CAN data reception
- SSD1306 OLED display
- ESP8266 Wi-Fi module
- ThingSpeak cloud data upload

## Hardware Components

| Component | Purpose |
|---|---|
| STM32F446RET6 (2 units) | Main controllers |
| MQ-6 | Combustible gas sensing |
| AHT10 | Temperature and humidity sensing |
| SN65HVD230 | CAN transceiver |
| SSD1306 OLED | Local data display |
| ESP8266 | Wi-Fi connectivity |
| CAN bus | Communication between nodes |

## Pin Configuration

### Node 1 – Transmitter

| Peripheral | STM32 Pin |
|---|---|
| AHT10 SCL | PB6 |
| AHT10 SDA | PB7 |
| MQ-6 Analog Output | PC1 |
| CAN RX | PB8 |
| CAN TX | PB9 |

### Node 2 – Receiver

| Peripheral | STM32 Pin |
|---|---|
| CAN RX | PB8 |
| CAN TX | PB9 |
| OLED SCL | PB10 |
| OLED SDA | PC12 |
| ESP8266 TX connection | PC11 (USART3 RX) |
| ESP8266 RX connection | PC10 (USART3 TX) |

## CAN Communication Protocol

- CAN Peripheral: CAN1
- Communication Speed: 500 kbps
- Standard CAN Identifier: 0x100
- Data Length Code: 8 bytes

### CAN Data Frame

| Byte | Description |
|---|---|
| 0–1 | Temperature × 10 (signed, big-endian) |
| 2–3 | Humidity × 10 (unsigned, big-endian) |
| 4 | Gas detection status |
| 5 | Sensor validity flags |
| 6–7 | Sequence number (big-endian) |

## Software and Development Tools

- STM32CubeIDE
- STM32 HAL Library
- Embedded C
- STM32CubeMX
- UART AT Commands
- ThingSpeak IoT Platform

## Working Principle

1. Node 1 reads temperature and humidity from the AHT10 sensor through I2C.
2. The MQ-6 sensor provides an analog signal that is sampled using the STM32 ADC.
3. The transmitter processes the sensor readings and packs them into an 8-byte CAN frame.
4. The CAN frame is transmitted to Node 2 through the CAN transceivers.
5. Node 2 receives and decodes the CAN data.
6. The OLED displays the sensor readings and gas status.
7. The ESP8266 connects to Wi-Fi and uploads valid temperature, humidity and gas-status data to ThingSpeak.

## Repository Contents

- `Node1_TX_main.c` – Transmitter firmware.
- `Node2_RX_main.c` – Receiver firmware.

**Build note:** These are the application source files. A complete STM32CubeIDE build also requires the corresponding generated project files, HAL drivers, startup files, linker script and configuration.

## Important Technical Note

The MQ-6 is designed to detect combustible gases such as LPG. It is not a carbon monoxide measurement sensor. This prototype must not be treated as a certified vehicle safety or CO alarm system.

## Future Improvements

- Add fault detection and CAN communication diagnostics.
- Improve gas-sensor calibration.
- Add a local independent audible warning.
- Improve IoT dashboard monitoring and data logging.
- Develop a complete hardware wiring and testing document.

## Author

**Ayoosh KJ**

MSc Electronics | Embedded Systems

Interests: STM32, Embedded C, CAN Bus, IoT and Automotive Electronics
