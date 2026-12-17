# Autonomous Racetrack Navigation

**Niketh Nallamolu & Arjun Govindarajan · ENGR-2350 Embedded Control · C / TI MSPM0**

An RPI-RSLK robot follows a configurable barrier without a stored route. It curves left until a bumper detects contact, then uses wheel encoders to reverse, pivot right and clear the obstacle. In one recorded test, the robot resumed cruising **2.56 seconds after contact**.

<p align="center"><img src="figures/robot.png" width="570" alt="Robot with labeled wheel encoders, MSPM0 controller, motors and front bumper switches"></p>

[Read the firmware](main.c) · [System architecture](figures/architecture.png) · [State diagram](figures/states.png)

## Why use contact sensing?

Gaps in the plastic track barriers made ultrasonic readings unreliable. Moving the ranger from the left side to a forward-left angle still left the robot vulnerable to recesses. The team switched to six bumper inputs. The ranger and compass visible in the photo are inactive in the final controller.

The tradeoff is speed. Each correction requires physical contact and a recovery maneuver. A future design could use range measurements to slow down before contact while retaining the bumpers as a fallback.

## Inside the controller

| Phase | Motor command | Transition |
| --- | --- | --- |
| Cruise | Ramp toward left and right PWM targets of 240 − bias and 240 + bias out of 800 | Bumper contact triggers braking |
| Brake | Stop both motors | Wait for the braking interval |
| Back up | Reverse both wheels | Start at 200 encoder counts, adding 40 per retry. Stop on fault if contact persists at the target |
| Turn away | Left forward, right reverse | Start at 110 counts, adding 25 per retry |
| Clear | Drive forward for 110 counts | Resume the leftward arc |

During cruise, the bias grows from 12 to 45 as travel increases. The controller uses encoder feedback to measure travel and detect stalls. It does not regulate each wheel to a target speed. Recovery attempts and movement times are bounded.

## Bench and track evidence

| Motor PWM | Collision recovery |
| --- | --- |
| ![Oscilloscope capture of the PWM waveform](figures/pwm.png) | ![Serial trace of a bumper event and recovery](figures/recovery.png) |
| At 1 kHz, a 30% duty cycle predicts a 300 µs pulse. The scope measured 300.2 µs. | The report records contact at 4.933 s and a return to cruise at 7.496 s, a difference of 2.563 s. |

These figures come from the team's final report. The serial capture includes state logging absent from the submitted source. It documents one test. The project goal was three consecutive laps, and the report does not establish a completed lap count.

## Hardware and bring-up

The repository contains the submitted [C source](main.c) with student identifiers and seat information removed. Building it requires the course MSPM0 project, including `engr2350_mspm0.h`, board support, startup files and linker configuration. Those dependencies are external.

1. Use this file as the main translation unit in the matching course project. Verify the GPIO and timer assignments against the robot wiring.
2. Secure the chassis with wheels raised. Set `MODE` to `1`, build and flash. Check the serial bumper mask and both encoder counts by pressing each switch and rotating each wheel by hand.
3. For driving, restore `MODE` to `0` and rebuild. Use an enclosed test area with an accessible power switch. Press and release a bumper to start. After a safety stop, resolve the fault before resetting.
