# Table of Contents

- [Overview](#overview)
- [Events and Alert Sequence](#events-and-alert-sequence)
  - [D7 CC_READY](#d7-cc_ready)
  - [D5 DEVICE_X](#d5-device_x)
  - [D4 OVRD_](#d4-ovrd_)
  - [D3 UV](#d3-uv)
  - [D2 OV](#d2-ov)
  - [D1/D0 SCD/OCD](#d1d0-scdocd)
- [Cell Balancing](#cell-balancing)
- [TESTING](#testing)
  - [Procedure](#procedure)
  - [STM32 and AD2](#stm32-and-ad2)
  - [STM32 and Arduino](#stm32-and-arduino)
    - [Arduino Testbench Configuration](#arduino-testbench-configuration)
    - [Debugging](#debugging)
- [Development Notes](#development-notes)
- [Quick Links](#quick-links)

---

## Overview

This page houses the firmware project responsible for communicating with the battery management system (BMS) and collecting battery cell information. The firmware runs on an STM32U5xx board using the I2C protocol to communicate with the BMS. The BMS is controlled by the **BQ76920** chip (more information can be found on the BMS page). Diagnostics and events are handled by the firmware and reported via CAN to the Raspberry Pi. Component overview can be found on the [BMS Research page](#).

**Note:** This project is a fork of **bq769x0** tailored for PLRS.

---

## Events and Alert Sequence

The BQ76920 features an **ALERT** signal driven by the `SYS_STAT` register. This signal is an OR of all bits in the `SYS_STAT` register. These conditions are mapped as follows:

| Addr  | D7        | D6       | D5             | D4         | D3 | D2 | D1 | D0 |
|-------|-----------|----------|----------------|------------|----|----|----|----|
| 0x00  | CC_READY  | RESERVED | DEVICE_XREADY  | OVRD_ALERT | UV | OV | SCD | OCD |

To clear the ALERT signal, the source bit in `SYS_STAT` must first be cleared by writing a `1` to that bit. This automatically clears the ALERT pin once all bits are cleared. The register updates and triggers the alert pin under the following conditions:

### D7 CC_READY
- Triggers on a new current reading becoming available (CC_EN in ALWAYS ON mode, reading every 250ms).
- `0` = Fresh CC reading not yet available or bit cleared by host.
- `1` = Fresh CC reading available, latched high until cleared by host.

### D5 DEVICE_X
- Internal chip fault indicator.
- `0` = Device OK.
- `1` = Internal chip fault detected, should be cleared by host after waiting a few seconds. Clears all CELLBAL control bits.

### D4 OVRD_
- External pull-up on ALERT pin indicator (active only if ALERT not driven high by AFE).
- `0` = No external override.
- `1` = External override detected, latched high until cleared by host.

### D3 UV
- Undervoltage (UV) fault indicator.
- `0` = No UV fault.
- `1` = UV fault detected, latched high until cleared. Discharging disabled until UV clears. UV count exists for SOH/debug.

### D2 OV
- Overvoltage (OV) fault indicator.
- `0` = No OV fault.
- `1` = OV fault detected, latched high until cleared. Charging disabled until OV clears. OV count exists for SOH/debug.

### D1/D0 SCD/OCD
- Short-circuit in discharge (SCD/OCD) fault indicator.
- `0` = No fault.
- `1` = Fault detected, latched high until cleared. Discharge stops immediately on trigger.

---

## Cell Balancing

The PLRS battery pack consists of 4 cells in a **4s2p** configuration (pairs of two cells, so BMS sees 4 cells). The BMS wiring:

| Pin  | Function |
|------|----------|
| 0x0  | Ground   |
| 0x1  | Cell 1   |
| 0x2  | Cell 2   |
| 0x3  | Cell 3   |
| 0x4  | Cell 3   |
| 0x5  | Cell 4   |

- Tiny differences in capacity, leakage, and self-discharge cause cell voltages to drift over time.
- BQ76920 passive internal cell balancing drivers distribute energy up to **50mA**.
- Multiple cells can balance simultaneously, but adjacent cells should not be balanced together.
- Total balancing duty cycle ≈ 70% per 250 ms.
- Balancing only occurs during **charging**.

Activating a cell balancing channel is done by setting the corresponding bit in `CELLBAL1`, `CELLBAL2`, or `CELLBAL3`.

Cell balancing control bits are automatically cleared on events such as:
- `DEVICE_XREADY` is set
- Entering **NORMAL** mode from **SHIP** mode

---

## TESTING

Testing has two main goals:
1. Test against a simulated testbench with known register values.
2. Perform quantitative testing with physical values.

See [BMS Testing Procedures](#) for more details.

### Procedure

1. Connect I2C SDA and SCL pins. BMS already has 10k pull-ups.
2. Connect common ground between BMS and STM.
3. Run firmware in debug mode. Values can be inspected by hovering over variables in CubeIDE.
4. Ensure `BMS` struct is defined after initialization. Check gain and offset members.

![image-20250322-205044](image-20250322-205044.png)
![image-20250322-205015](image-20250322-205015.png)

### STM32 and AD2

- AD2 used to spy on I2C signals from STM board.
- Ensures correct registers requested from BMS via protocol viewer.
- More info on AD2 [here](https://www.analog.com/en/products/analog-discovery-2.html).

### STM32 and Arduino

- Firmware tested against Arduino to emulate BMS register values.
- Target: **SAMD XIAO**, but compatible with other Arduinos.
- Arduino IDE used for serial monitor debugging.

#### Arduino Testbench Configuration

1. Configure pull-up resistor network.
2. Set SCL and SDA pins as per pinout.
3. Connect common ground.
4. Run and debug. Registers are stored in an array. Check serial monitor and CubeIDE console.

#### Debugging

- Arduino code logs I2C requests to serial monitor.
- AD device can also be used for protocol analysis.
- CubeIDE uses `sprintf` to store debug info in a buffer (no native protocol viewer).

---
