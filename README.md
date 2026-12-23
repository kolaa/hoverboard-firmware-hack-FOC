# hoverboard-firmware-hack-FOC
[![Build status](https://github.com/EFeru/hoverboard-firmware-hack-FOC/actions/workflows/build_on_commit.yml/badge.svg)](https://github.com/EFeru/hoverboard-firmware-hack-FOC/actions/workflows/build_on_commit.yml)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)
[![paypal](https://www.paypalobjects.com/en_US/i/btn/btn_donate_SM.gif)](https://www.paypal.com/cgi-bin/webscr?cmd=_donations&business=CU2SWN2XV9SCY&currency_code=EUR&source=url)

This repository implements Field Oriented Control (FOC) for stock hoverboards. Compared to the commutation method, this new FOC control method offers superior performance featuring:
 - reduced noise and vibrations 	
 - smooth torque output and improved motor efficiency. Thus, lower energy consumption
 - field weakening to increase maximum speed range

> **Fork scope:** this branch maintains only the `VARIANT_USART` firmware path for the STM32F103RC board (`BOARD_PROFILE_USART_ST_RC`) used with the ROS 2 `hoverboard_driver`. Legacy variants, LCD, legacy EEPROM, sideboards and PPM/PWM/Nunchuk/ADC inputs were removed. The Keil MDK-ARM project is kept in sync with the remaining sources.

Table of Contents
=======================

* **Wiki:** please check the wiki pages for [Getting Started](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki#getting-started) and for [Troubleshooting](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki#troubleshooting)
* [Hardware](#hardware)
* [Build and Configuration](#build-and-configuration)
* [FOC Firmware](#foc-firmware)
* [Supported Variants](#supported-variants)
* [Projects and Links](#projects-and-links)
* [Contributions](#contributions)

#### The hoverboards with mainboards also come with 2 sideboards(not [splitboards](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Firmware-Compatibility#split-boards)), check the following [wiki](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Sideboards) about this firmware

#### For the FOC controller design, see the following repository:
 - [bldc-motor-control-FOC](https://github.com/EFeru/bldc-motor-control-FOC)

#### Videos:
<table>
  <tr>
    <td><a href="https://youtu.be/IgHCcj0NgWQ" title="Hovercar" rel="noopener"><img src="/docs/pictures/videos_preview/hovercar_intro.png"></a></td>
    <td><a href="https://youtu.be/gtyqtc37r10" title="Cruise Control functionality" rel="noopener"><img src="/docs/pictures/videos_preview/cruise_control.png"></a></td>
    <td><a href="https://youtu.be/jadD0M1VBoc" title="Hovercar pedal functionality" rel="noopener"><img src="/docs/pictures/videos_preview/hovercar_pedals.png"></a></td>
  </tr>
  <tr>
    <td><a href="https://youtu.be/UnlbMrCkjnE" title="Commutation vs. FOC (constant speed)" rel="noopener"><img src="/docs/pictures/videos_preview/com_foc_const.png"></a></td> 
    <td><a href="https://youtu.be/V-_L2w10wZk" title="Commutation vs. FOC (variable speed)" rel="noopener"><img src="/docs/pictures/videos_preview/com_foc_var.png"></a></td>       
    <td><a href="https://youtu.be/tVj_lpsRirA" title="Reliable Serial Communication" rel="noopener"><img src="/docs/pictures/videos_preview/serial_com.png"></a></td>
  </tr>
</table>


---
## Hardware
 
![mainboard_pinout](/docs/pictures/mainboard_pinout.png)

The original Hardware supports two 4-pin cables that originally were connected to the two sideboards. They break out GND, 12/15V and USART2&3 of the Hoverboard mainboard. Both USART2 and USART3 can be used as UART control/feedback interfaces; USART2 is the default and USART3 can be selected in `Inc/config.h`. Other input functions available in the original hardware (PWM, PPM, iBUS, ADC, I2C) are not supported by this firmware. Note that while USART3 (right sideboard cable) is 5V tolerant, USART2 (left sideboard cable) is **not** 5V tolerant.

Typically, the mainboard brain is an [STM32F103RCT6](/docs/literature/[10]_STM32F103xC_datasheet.pdf). The current build profile is `USART_ST_RC` for STM32F103RC boards.

For the reverse-engineered schematics of the mainboard, see [20150722_hoverboard_sch.pdf](/docs/20150722_hoverboard_sch.pdf)

 
---
## Build and Configuration

### PlatformIO
- `pio run` builds the default `VARIANT_USART` environment.
- `pio run -e USART_ST_RC` builds the diagnostic image (`BOARD_DIAGNOSTIC_IMAGE=1`); propulsion remains inhibited.
- Host regression tests for the remaining pure modules and configuration gate: `pwsh ./test/run_host_tests.ps1` (run in CI as well).
- Keil project validation (targets, all `Src/*.c`, referenced paths, defines vs PlatformIO, include paths vs Makefile): `pwsh ./test/check_keil_project.ps1`.

### Keil MDK-ARM
- Project: `MDK-ARM/mainboard-hack.uvprojx`.
- Targets: `VARIANT_USART` and `USART_ST_RC`.
- Compile defines match PlatformIO: `USE_HAL_DRIVER, STM32F103xE, VARIANT_USART, BOARD_PROFILE_USART_ST_RC` (plus `BOARD_DIAGNOSTIC_IMAGE=1` for `USART_ST_RC`).

### UART selection (`Inc/config.h`)
- Control UART: `CONTROL_SERIAL_USART2 0` is the default. To move control to the right cable (USART3, PB10/PB11), uncomment `#define CONTROL_SERIAL_USART3 0`; the USART2 control default is then disabled automatically.
- Feedback defaults to the same UART as control. Override it with `FEEDBACK_SERIAL_USART2` and/or `FEEDBACK_SERIAL_USART3`.
- Debug output can be enabled with `DEBUG_SERIAL_USART2` or `DEBUG_SERIAL_USART3`. It must not share a UART with control or feedback.
- Compile-time checks in `Inc/config.h` reject: both control UARTs, no control UART, control priority other than `0`, debug/control conflicts, debug/feedback conflicts, and both debug UARTs enabled together.
- UART speed is configurable with `USART2_BAUD` / `USART3_BAUD` (default `115200`, 8N1).

### Safety and configuration storage
- `REQUIRE_EXPLICIT_ARM`: motors can run only after an explicit ARM command on the control UART and a confirmed neutral command.
- Motor limits and input calibration are loaded from new-format configuration snapshots (`Src/config_store.c`, `Src/config_snapshot.c`). The legacy EEPROM emulation path is removed.

### Provisioning and legacy migration
- This firmware is read-only for configuration: it does not erase or program the EEPROM pages. A valid `CFG4` snapshot must be provisioned externally (SWD/service tool) into page 0 or page 1 (`0x08010000` / `0x08020000`) with the current board binding (profile, board variant, USART variant code, schema and MCU UID).
- A blank board reports `CONFIG_STORE_STATUS_EMPTY`. Diagnostics and telemetry work, but ARM is rejected with `ARM_REASON_CONFIG` (8) and the power stage stays inhibited until a valid snapshot is present.
- A board with legacy EEPROM contents reports `CONFIG_STORE_STATUS_INVALID` and enters the terminal `configInvalidServiceLoop` (diagnostics and DISARM only). In-firmware legacy migration is not included in this branch; upgrading such a board requires erasing/replacing the legacy pages via SWD/service tooling.
- `USART_ST_RC` is a diagnostic image: propulsion stays inhibited regardless of the stored configuration.

---
## FOC Firmware
 
In this firmware 3 control types are available, it can be set in config.h file via CTRL_TYP_SEL parameter:
- Commutation (COM_CTRL)
- Sinusoidal (SIN_CTRL)
- Field Oriented Control (FOC_CTRL) with the following 3 control modes that can be set in config.h file with parameter CTRL_MOD_REQ:
  - **VOLTAGE MODE(VLT_MODE)**: in this mode the controller applies a constant Voltage to the motors. Recommended for robotics applications or applications where a fast motor response is required.
  - **SPEED MODE(SPD_MODE)**: in this mode a closed-loop controller realizes the input speed RPM target by rejecting any of the disturbance (resistive load) applied to the motor. Recommended for robotics applications or constant speed applications.
  - **TORQUE MODE(TRQ_MODE)**: in this mode the input torque target is realized. This mode enables motor "freewheeling" when the torque target is `0`. Recommended for most applications with a sitting human driver.

#### Comparison between different control methods

|Control method| Complexity | Efficiency | Smoothness | Field Weakening |
|--|--|--|--|--|
|Commutation| - | - | ++ | n.a. |
|Sinusoidal| + | ++ | ++ | +++ |
|FOC VOLTAGE| ++ | +++ | ++ | ++ |
|FOC SPEED| +++ | +++ | + | ++ |
|FOC TORQUE| +++ | +++ | +++ | ++ |

> The optional `ELECTRIC_BRAKE_ENABLE` and `STANDSTILL_HOLD_ENABLE` switches from upstream are not part of this cleaned firmware.

In all FOC control modes, the controller features maximum motor speed and maximum motor current protection. This brings great advantages to fulfil the needs of many robotic applications while maintaining safe operation.


### Field Weakening / Phase Advance

 - By default the Field weakening is disabled. You can enable it in config.h file by setting the FIELD_WEAK_ENA = 1 
 - The Field Weakening is a linear interpolation from 0 to FIELD_WEAK_MAX or PHASE_ADV_MAX (depeding if FOC or SIN is selected, respectively)
 - The Field Weakening starts engaging at FIELD_WEAK_LO and reaches the maximum value at FIELD_WEAK_HI
 - The figure below shows different possible calibrations for Field Weakening / Phase Advance
 ![Field Weakening](/docs/pictures/FieldWeakening.png)
 
 ⚠️ If you re-calibrate the Field Weakening please take all the safety measures! The motors can spin very fast!
 Power consumption will be highly increase and you can trigger the overvoltage protection of your BMS ⚠️


### Parameters
 - All the calibratable motor parameters can be found in the 'BLDC_controller_data.c'. I provided you with an already calibrated controller, but if you feel like fine tuning it feel free to do so 
 - The parameters are represented in Fixed-point data type for a more efficient code execution
 - For calibrating the fixed-point parameters use the [Fixed-Point Viewer](https://github.com/EFeru/FixedPointViewer) tool
 - The controller parameters are given in [this table](https://github.com/EFeru/bldc-motor-control-FOC/blob/master/02_Figures/paramTable.png)


### FOC Webview

To explore the controller without a Matlab/Simulink installation click on the link below:

[https://eferu.github.io/bldc-motor-control-FOC/](https://eferu.github.io/bldc-motor-control-FOC/)

---
## Supported Variants

- **VARIANT_USART**: serial control and feedback over USART2 or USART3 with explicit ARM (`REQUIRE_EXPLICIT_ARM`), new-format configuration snapshots and diagnostics frames. This is the only supported firmware variant.
- **USART_ST_RC**: diagnostic build profile of `VARIANT_USART` (`BOARD_DIAGNOSTIC_IMAGE=1`); the power stage stays inhibited until hardware acceptance is complete.

Legacy variants (`VARIANT_ADC`, `VARIANT_NUNCHUK`, `VARIANT_PPM`, `VARIANT_PWM`, `VARIANT_IBUS`, `VARIANT_HOVERCAR`, `VARIANT_HOVERBOARD`, `VARIANT_TRANSPOTTER`, `VARIANT_SKATEBOARD`), their inputs, LCD, sideboards and the legacy EEPROM path are no longer part of this firmware.

Of course the firmware can be further customized for other needs or projects.


---
## Projects and Links

- **Original firmware:** [https://github.com/lucysrausch/hoverboard-firmware-hack](https://github.com/lucysrausch/hoverboard-firmware-hack)
- **[Candas](https://github.com/Candas1/) Hoverboard Web Serial Control:** [https://github.com/Candas1/Hoverboard-Web-Serial-Control](https://github.com/Candas1/Hoverboard-Web-Serial-Control)
- **[RoboDurden's](https://github.com/RoboDurden) online compiler:** [https://pionierland.de/hoverhack/](https://pionierland.de/hoverhack/) 
- **Hoverboard hack for AT32F403RCT6 mainboards:** [https://github.com/cloidnerux/hoverboard-firmware-hack](https://github.com/cloidnerux/hoverboard-firmware-hack)
- **Hoverboard hack for split mainboards:** [https://github.com/flo199213/Hoverboard-Firmware-Hack-Gen2](https://github.com/flo199213/Hoverboard-Firmware-Hack-Gen2)
- **Hoverboard hack from BiPropellant:** [https://github.com/bipropellant](https://github.com/bipropellant)
- **Hoverboard breakout boards:** [https://github.com/Jana-Marie/hoverboard-breakout](https://github.com/Jana-Marie/hoverboard-breakout)

<a/>

- **Bobbycar** [https://github.com/larsmm/hoverboard-firmware-hack-FOC-bbcar](https://github.com/larsmm/hoverboard-firmware-hack-FOC-bbcar)
- **Wheel chair:** [https://github.com/Lahorde/steer_speed_ctrl](https://github.com/Lahorde/steer_speed_ctrl)
- **TranspOtterNG:** [https://github.com/Jan--Henrik/transpOtterNG](https://github.com/Jan--Henrik/transpOtterNG)
- **Hoverboard driver for ROS:** [https://github.com/alex-makarov/hoverboard-driver](https://github.com/alex-makarov/hoverboard-driver)
- **Ongoing OneWheel project:** [https://forum.esk8.news/t/yet-another-hoverboard-to-onewheel-project/60979/14](https://forum.esk8.news/t/yet-another-hoverboard-to-onewheel-project/60979/14)
- **ST Community:** [Custom FOC motor control](https://community.st.com/s/question/0D50X0000B28qTDSQY/custom-foc-control-current-measurement-dma-timer-interrupt-needs-review)
- **Android app for flashed hoverborad with remote control and interface** [Usb connection required](https://github.com/elioscordo/hoverdroid)
<a/>

- **Telegram Community:** The telegram group was closed by the owners, but no problem, we already launched a copy on matrix which is better than telegram anyways :)
- **Matrix Community:** [Join the new matrix group here](https://matrix.to/#/#hooover:brunner.ninja) (we imported all old telegram messages from the past 5+ years including pictures there)

---
## Stargazers

[![Stargazers over time](https://starchart.cc/EFeru/hoverboard-firmware-hack-FOC.svg)](https://starchart.cc/EFeru/hoverboard-firmware-hack-FOC)

---
## Contributions

Every contribution to this repository is highly appreciated! Feel free to create pull requests to improve this firmware as ultimately you are going to help everyone. 

If you want to donate to keep this firmware updated, please use the link below:

[![paypal](https://www.paypalobjects.com/en_US/NL/i/btn/btn_donateCC_LG.gif)](https://www.paypal.com/cgi-bin/webscr?cmd=_donations&business=CU2SWN2XV9SCY&currency_code=EUR&source=url)

---
