## Overview

Project developing a 2-axis gimbal stabilizer utilizing an IMU and two high-torque servos to stabilize walking-level disturances in real time. Focusing on learning Zephyr and formal testing/verification.

## Development and Hardware

MCU - STM32 Nucleo STM32F446RE

IMU - ICM-20948 (SPI)

Environemnt - VSCode + WSL + Zephyr

## State Machine

INIT - setting up hardware peripherals, loading kconfig parameters

CALIBRATE - sampling gyro offsets, moving servos to initial position

RUNNING - active servo control, monitoring for errors

FAULT - triggered by SPI timouts, sensor saturation; disable servos and log issue

## RTOS Task Separation

Sensor Thread (producer)
- Samples from IMU
- Interrupt-driven (as opposed to delays)
- High priority

Control Thead (consumer)
- Runes the filter and PID math
- Periodic using hardware timer
- Updates PWM frequency for servos
- Mid priority

Supervisor Thread (manager)
- Logic for state transitions (error checking)
- Low priority

## Dataflow (inter-thread communication)

k_msgq (message queue) for miminum latency

Sensor Thread -> Message Queue -> Control Thread

k_event for state transitions

Supervisor Thread -> Sensor Thread & Control Thread

## Debugging, Testing, Verification

Initial Verification
- cppcheck for memory leaks or buffer overflows
- ztest + twister for unit testing

Hardware Debugging
- SystemView for recording every behavior
- logic analyzer for SPI pins
- zephyr shell and logging

System-Wide Testing
- HIL using Python scripts
- Fault injections like NaN or cable disconnections 

## File Organization

```
boards/
    nucleo_f446re.overlay
src/
    drivers/
        icm20948/
            icm20948.c
            icm20948.h
        servos/
            servos.c
            servos.h
    include/
        app_events.h
        globals.h
    threads/
        control_thread.c
        sensor_thread.c
        supervisor_thread.c
    utils/
        math_helpers.h
        pid.c
tests/
    (ztest and twister files here)
CMakeLists.txt
prj.conf
```

## How to flash

(assuming you start at ~/zepyyrproject/apps/gimbal)

source ~/zephyrproject/.venv/bin/activate
west build -b nucleo_f446re
west flash -r openocd (after attaching udbipd)