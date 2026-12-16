# STM32 Vehicle Black Box: Accident Detection and Alert System

An embedded "black box" built on the **STM32F401CCU6 Black Pill**. It reads acceleration from an MPU6050, detects a high-G impact, shows a warning on an OLED and logs the measured G-force to a Micro-SD card.

## Live demo

[![Watch the live demo](https://img.youtube.com/vi/jB5bIWoRv_o/hqdefault.jpg)](https://youtu.be/jB5bIWoRv_o)

**Video:** https://youtu.be/jB5bIWoRv_o

## Contents

- [Problem statement](#problem-statement)
- [Features](#features)
- [System architecture](#system-architecture)
- [Hardware](#hardware)
- [Wiring](#wiring)
- [How it works](#how-it-works)
- [Getting started](#getting-started)
- [Testing](#testing)
- [Troubleshooting](#troubleshooting)
- [Limitations](#limitations)
- [Future work](#future-work)

## Problem statement

After a vehicle accident, the motion just before and during the impact is difficult to reconstruct. This system monitors motion continuously, recognises a sudden high-acceleration event, gives an immediate local warning and keeps a record for later analysis.

## Features

- Continuous 3-axis acceleration reading
- Conversion of raw values to G and calculation of total magnitude
- Impact detection above **2.2 G**
- `KAZA ALGILANDI` ("ACCIDENT DETECTED" in Turkish) warning on the OLED
- Event logging to `LOG.TXT` using FatFS
- UART message on detection

## System architecture

```mermaid
flowchart LR
    A[MPU6050] -->|I2C| B[STM32F401CCU6]
    B --> C{Total G > 2.2?}
    C -->|No| A
    C -->|Yes| D[OLED warning]
    C -->|Yes| E[LOG.TXT on Micro-SD]
    C -->|Yes| F[UART message]
```

## Hardware

| Component | Role |
|---|---|
| STM32F401CCU6 Black Pill | Main controller and decision making |
| MPU6050 (or GY-87 board) | 3-axis accelerometer |
| SSD1306 OLED (I2C) | System, SD card and accident status |
| Micro-SD module and card | Stores the event log |
| HC-05 | Bluetooth serial link to a paired phone |
| GPS module | Location input (see [Future work](#future-work)) |
| HMC5883L | Magnetometer, not used by the current `main.c` |

## Wiring

| Module | Module pin | STM32 pin | Notes |
|---|---|---|---|
| MPU6050 | SCL / SDA | PB6 / PB7 | I2C1, 3.3 V |
| HMC5883L | SCL / SDA | PB6 / PB7 | Same bus, address 0x1E |
| OLED (I2C) | SCL / SDA | PB6 / PB7 | Same bus, address 0x3C |
| GPS | TX → | PA10 | USART1 RX |
| GPS | RX ← | PA9 | USART1 TX, 9600 baud |
| Bluetooth (HC-05) | TX → | PA3 | USART2 RX |
| Bluetooth (HC-05) | RX ← | PA2 | USART2 TX, 9600 baud |
| SD module | SCK | PB13 | SPI2 |
| SD module | MISO | PB14 | SPI2 |
| SD module | MOSI | PB15 | SPI2 |
| SD module | CS | PB12 | Chip select |

Connect all grounds together. Check the supply voltage each module needs before powering it.

> **OLED bus:** the table above puts the OLED on I2C1 (PB6/PB7). An alternative configuration uses I2C2 (SCL on PB10, SDA on PB3). The wiring must match the I2C handle used in the firmware.

## How it works

1. **Initialise:** GPIO, I2C, SPI2 and FatFS are set up, the SD card is mounted and the MPU6050 is woken.
2. **Read:** six bytes are read from the accelerometer output registers and combined into signed 16-bit X, Y and Z values.
3. **Convert:** each axis is divided by 16384 LSB/G.
4. **Calculate:** `Total G = √(ax² + ay² + az²)`
5. **Decide:** `main.c` checks the result.

```c
if (Sensor.ToplamKuvvet > 2.2 && kaza_durumu == 0)
```

6. **Respond:** the accident flag and time marker are set, the OLED shows the warning, the event is appended to `LOG.TXT` and a UART message is sent.

The calculation runs on the STM32. The MPU6050's Digital Motion Processor (DMP) is not used, and neither is its gyroscope.

Example log entry:

```text
KAZA! Kuvvet: 2.35 G
```

## Getting started

### Requirements

- STM32CubeIDE
- ST-Link programmer (or USB DFU)
- Micro-SD card formatted as FAT32

### Steps

1. Clone this repository.
2. Import the project into STM32CubeIDE.
3. Wire the modules as shown above.
4. Insert the SD card.
5. Build the project and flash the board.
6. Power up and check the status on the OLED.

## Testing

1. Keep the board still. The total should read about 1 G because of gravity.
2. Give the sensor a controlled jolt that exceeds 2.2 G.
3. Confirm that the OLED shows `KAZA ALGILANDI`.
4. Power off, remove the SD card and check `LOG.TXT`.

## Troubleshooting

| Problem | Check |
|---|---|
| Blank OLED | SDA/SCL pins, I2C handle and address `0x3C` |
| No sensor readings | 3.3 V, ground and I2C wiring |
| SD card does not mount | FAT32 format, SPI wiring, CS on PB12 and module voltage |
| No Bluetooth data | TX/RX crossed correctly and 9600 baud |

## Limitations

- Detection uses one fixed threshold, so potholes or a dropped unit could cause false alerts.
- Only acceleration is used, so a slow rollover may go undetected.
- The threshold has to be tuned for the vehicle and mounting position.
- This is a prototype and is not a certified automotive safety device.

## Future work

- GPS location in the log and alert
- GSM emergency SMS
- Gyroscope-based rollover detection
- Logging of the data just before and after an impact
- Timestamped records
