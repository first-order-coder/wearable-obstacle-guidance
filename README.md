# Wearable Obstacle Detection and Guidance

An ESP32-based wearable prototype that detects obstacles in front of the wearer and indicates their direction through vibration. The project combines embedded firmware, PCB design and experimental evaluation. It also includes an audio output for audible alerts.

**Bachelor’s thesis · Riga Technical University · In progress**

## How it works

A central VL53L5CX time-of-flight sensor measures distance across an 8 × 8 grid. Two VL53L1X sensors provide additional distance readings on the left and right. The ESP32 processes the sensor readings locally.

The directional feedback identifies where an obstacle was detected. A left-side obstacle activates the left vibration motor, a right-side obstacle activates the right motor, and a central obstacle activates both. Each motor has a DRV2605L haptic driver. A MAX98357A amplifier provides audio output over I²S.

## Hardware design

I designed the schematics and layouts for two PCBs in KiCad.

| Board | Purpose |
| --- | --- |
| Modular carrier PCB | Connects the ESP32 development board, sensor breakouts, feedback modules and power regulators. The removable modules let me bring up and troubleshoot each subsystem on the bench. |
| Custom integrated PCB | Incorporates the sensing, haptic and audio circuits directly on the board. This design gave me control over component placement, sensor orientation and power routing. |

I brought up the assembled carrier PCB using a bench supply and verified its 3.3 V and 5 V rails. During power-supply development, I measured ripple on the MT3608 boost converter with an Analog Discovery oscilloscope. That measurement informed my decision to use a Pololu U3V70F5 boost regulator in the carrier design.

## Firmware

- Acquires distance readings from the central multizone sensor and the side sensors.
- Checks measurement validity before using readings for obstacle detection.
- Evaluates nearby zones and confirms the detected direction across consecutive frames before activating the motors.
- Outputs serial data for bench testing and analysis in MATLAB and Excel.

## Experimental evaluation

| Test | What I evaluated |
| --- | --- |
| Distance accuracy | Compared sensor readings with known reference distances and calculated measurement error and the proportion of accepted readings. |
| Spatial response | Placed a target at successive positions across the field of view and generated heatmaps of median distance and detection frequency. |
| Target material | Compared the accuracy and availability of valid readings across different surfaces, including metal, fabric and transparent glass. |
| Sensor update rate | Measured the interval between valid readings with sensors operating individually and together. |
| Feedback and power | Bench-tested directional vibration and audio output, checked the supply rails and examined converter ripple. |

In the spatial-response test, the target was approximately 1 m from the sensor. Across the recorded positions, the near-distance response shifted from column 0 with the target at the far left to column 7 with the target at the far right. This experiment shows how the sensor grid can distinguish the side on which an obstacle appears.

## Current status

The carrier prototype has been powered and bench-tested. Sensor measurements, directional vibration and audio output have been tested during development. The custom integrated PCB design is complete. The evaluation reported here covers bench experiments, and the thesis is in progress.

![Assembled carrier PCB showing the ESP32, time-of-flight sensors and feedback modules](docs/images/carrier_pcb.jfif)
![Assembled carrier PCB and Final Wearable Prototype](docs/images/wearable_final.jpg)
![Assembled carrier PCB and Final Wearable Prototype](docs/images/03_Harness_3218.jpg)

**Thesis title:** Design and Experimental Evaluation of a Wearable Obstacle-Detection and Guidance System for Visually Impaired Users
