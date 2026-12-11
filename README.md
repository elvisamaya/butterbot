# ButterBot

EE 186 (Intro to Embedded Systems) final project at Stanford, by Dorian Duron and Elvis Amaya.

ButterBot is a 3D-printed tracked robot that finds a target with an AI camera, drives up to it, stops before hitting it, and lifts a stick of butter with its arms.

## Hardware

| Part | Job | Connection |
|---|---|---|
| NUCLEO-L4R5ZI-P (STM32L4R5) | runs everything, 32 MHz | |
| Seeed XIAO ESP32S3 Sense | camera + on-board AI (SenseCraft firmware) | USART3, PD8/PD9, 921600 baud |
| VL53L1X | laser distance sensor | I2C1, PB8/PB9 |
| LSM303AGR | accelerometer (tip-over check) | I2C1, PB8/PB9 |
| DRV8833 | drives the two track motors | TIM1 CH1-3 (PE9/PE11/PE13) + TIM4 CH4 (PD15) |
| Servo | lifts both arms (2.5:1 gears) | TIM3 CH1, PA6 |
| B1 user button | start / emergency stop | PC13, EXTI |
| LD1/LD2/LD3 | status LEDs | PC7, PB7, PB14 |

## How it works

TIM6 interrupts at 50 Hz and the main loop runs one step of the state machine each tick:

```
IDLE -> SEARCH -> APPROACH -> STOP -> CREEP -> LIFT -> DONE
```

- **SEARCH**: spin a little, then pause so the camera (~3 fps) can look
- **APPROACH**: steer toward the box center, slow down as the box gets bigger
- **STOP**: ToF < 30 cm or box big enough. If it's not the target, back up and search again
- **CREEP**: arms are down, drive forward slowly to get the hands under the butter
- **LIFT**: raise the arms slowly

The ToF stop is checked first every tick. Pressing the button while moving is an emergency stop. If the accelerometer says the robot tipped, it goes to FAULT.

Camera bytes come in on a USART3 interrupt into a ring buffer and get parsed in the main loop.

## Files

```
Core/Inc/robot.h       all the tuning numbers + prototypes
Core/Src/main.c        CubeMX setup, TIM6 tick, button interrupt
Core/Src/behavior.c    state machine + LEDs
Core/Src/motors.c      track PWM + arm servo
Core/Src/sensors.c     VL53L1X + accelerometer
Core/Src/camera.c      USART3 interrupt + box parsing
Core/Src/vl53l1x_mini.c  small VL53L1X driver (based on ST's ULD, BSD-3)
```

## Building

1. Open `ButterBot_Auto.ioc` in STM32CubeMX and click **Generate Code** (this adds the `Drivers/` folder with the HAL, which isn't in the repo).
2. In STM32CubeIDE: File -> Import -> Existing Projects into Workspace -> pick this folder.
3. Build and run with the Nucleo plugged in (JP6 on STLK). Serial console is 115200.

## Before running it on the floor

Lift the robot so the tracks are off the table and check these in `robot.h`:

- `ARMS_DOWN_US` / `ARMS_UP_US`: servo pulses for arms down/up (still need to be calibrated)
- `INVERT_LEFT` / `INVERT_RIGHT`: so both tracks go forward
- `MIN_PWM`: lowest duty that actually moves the tracks
- `STEER_SIGN`: flip if it turns away from the target
- `NEAR_BOX_W`, `GRAB_MM`: measure with the real target
