# IoT-Based Closed-Loop Speed Regulation and Stall Prediction of a DC Motor Using PID Control.

A combined simulation and hardware project exploring closed-loop DC motor speed regulation, current-based monitoring, and stall protection.

## Overview

DC motors experience speed deviations under changing mechanical loads and friction. A controller can regulate speed by measuring shaft rotation and adjusting the motor drive. A stall is a different condition: shaft speed approaches zero while motor current can rise significantly.

This project studies these behaviours through:
- Arduino UNO (microcontroller) based hardware for speed feedback and PWM actuation.
- A3144 Hall-effect sensing for RPM estimation.
- ACS712 current measurement for load/stall assessment.
- Threshold-and-persistence logic for motor shutdown on a detected fault.

## System Architecture


### Control and fault logic

```mermaid
flowchart TD
    A["Start / Initialize"] --> B["Calibrate ACS712 with motor OFF"]
    B --> C["Start motor at initial PWM"]
    C --> D["Measure Hall pulse interval → RPM"]
    C --> E["Sample ACS712 → Current"]
    D --> F["Compare measured RPM with target"]
    F --> G["Step-based PWM adjustment"]
    G --> H["Update L298N PWM output"]
    D --> I{"RPM below stall threshold\nand Hall pulse timeout?"}
    E --> I
    I -->|"Yes, current above limit"| J["Start persistence timer"]
    J --> K{"Condition persists\nfor confirmation interval?"}
    K -->|"Yes"| L["PWM = 0; latch fault"]
    K -->|"No"| D
    I -->|"No"| D
    E --> M{"No pulses after startup\nand current is not high?"}
    M -->|"Yes"| N["Hall sensor failure fault"]
    M -->|"No"| D
```


## Hardware Setup

### Physical Prototype

The assembled prototype uses an Arduino UNO R3, L298N motor driver, breadboard-mounted indicator LEDs and buzzer, Hall-effect sensor, ACS712 current sensor, and a DC geared motor.


### Wiring / Connection Table

The following pin mapping is based on the connection table provided for the project.

| Component | Pin / terminal | Arduino UNO |
|---|---|---|
| Hall-effect sensor | OUT / Signal | D2 |
| Hall-effect sensor | VCC | 5V* |
| Hall-effect sensor | GND | GND |
| ACS712 current sensor | OUT | A0 |
| ACS712 current sensor | VCC | 5V |
| ACS712 current sensor | GND | GND |
| L298N motor driver | ENA | D5 (PWM) |
| L298N motor driver | IN1 | D7 |
| L298N motor driver | IN2 | D8 |
| Running LED | Anode through 220–330 Ω resistor | D9 |
| Fault LED | Anode through 220–330 Ω resistor | D10 |
| Buzzer module | Signal | D11 |

*Confirm the Hall sensor module's voltage requirements and output compatibility before powering. Connect the Arduino, sensor grounds, and motor-driver logic ground to a common reference as appropriate for the modules. The motor itself connects to the L298N output terminals, while the motor supply connects to the driver's motor power input. Do not power the motor from an Arduino GPIO pin. Verify current-sensor placement and motor-driver jumper configuration on your actual module.*

## Firmware Behaviour

The provided sketch is located at [`firmware/dc_motor_step_control.ino`](firmware/dc_motor_step_control.ino).

### Speed feedback

- Target RPM is configured as `TARGET_RPM = 90.0`.
- RPM is calculated from the interval between Hall sensor pulses and configured `PULSES_PER_REV`.
- PWM is increased or decreased by a fixed `PWM_STEP` based on the speed error and an RPM tolerance.
- This is a step-based controller, **not PID**.

### Stall and sensor fault monitoring

The firmware checks for a possible stall using:
- Hall pulse timeout / no recent rotation,
- RPM below the configured stall threshold,
- current at or above a configured current limit,
- a confirmation/persistence duration after the startup grace period.

When a stall is confirmed, the firmware stops the motor by setting PWM to zero, activates the fault LED and buzzer, and latches the fault until the Arduino is reset. A no-pulse condition without high current is treated as a Hall sensor failure.

### Serial Monitor

- Baud rate: `9600`
- Periodic output includes target RPM, actual RPM, PWM, current, sensor status, and control mode.
- `S` / `s`: stop motor
- `R` / `r`: restart motor if no fault is latched

## Repository Structure

```text
dc-motor-speed-regulation-stall-prediction/
├── README.md
├── assets/
│   └── hardware_setup.webp
└── firmware/
    └── dc_motor_step_control.ino
```

## Getting Started

1. Assemble the hardware using the pin map and wiring notes.
2. Open `firmware/dc_motor_step_control.ino` in Arduino IDE.
3. Select **Arduino UNO** as the board and the correct serial port.
4. Upload the sketch.
5. Open Serial Monitor at **9600 baud**.
6. Ensure the motor is OFF during ACS712 zero-current calibration at startup.
7. Observe RPM, PWM, and current telemetry during normal operation.
8. Perform controlled load tests only with appropriate safety precautions.

## Limitations and Scope

- The supplied sketch does not include ESP32-to-cloud/dashboard telemetry.
- Stall/current thresholds and sensor offset/sensitivity require calibration against the actual setup.
- RPM measurement resolution depends on magnet count, pulse timing, and motor speed.

## Questions, Contact & Support

If you have any questions or queries regarding the project, feel free to reach out to me on LinkedIn:

[Connect with me on LinkedIn](https://www.linkedin.com/in/aayush-parekh-25764131a/)

If you find this project useful or interesting, **GitHub stars are appreciated!** ⭐

## License
MIT
