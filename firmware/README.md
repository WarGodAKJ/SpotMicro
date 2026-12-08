# Firmware guide

Each sketch is a separate Arduino program. Open the `.ino` inside its matching
folder. Uploading a different sketch replaces the current program on the Teensy.

## What to build

| Sketch | Hardware use and status |
| --- | --- |
| [imu_readout](diagnostics/imu_readout/imu_readout.ino) | Sensor check with servo power off. Updated readout awaits retest. |
| [servo_sequence](diagnostics/servo_sequence/servo_sequence.ino) | Suspended harness test and calibrated home check. The sequence worked on the rewired robot. |
| [servo_calibration](tools/servo_calibration/servo_calibration.ino) | Adjust offsets after horn or servo changes. |
| [ik_calibration_poses](tools/ik_calibration_poses/ik_calibration_poses.ino) | Three suspended rear-left poses for measuring physical joint rotation. |
| [ik_balance](experiments/ik_balance/ik_balance.ino) | Working IK posture baseline with all four feet planted. |
| [push_ups](demos/push_ups/push_ups.ino) | Five push-ups. The remapped repository version awaits retest. |
| [Experiments and archived controllers](experiments/README.md) | IK bring-up, the untested crawl, earlier v3, and pitch-only sketches for old wiring. |

## Build and upload

1. Install Arduino IDE and Teensy board support using PJRC's Teensyduino
   installation instructions. Select **Teensy 4.0** and USB type **Serial**.
   [PJRC Teensyduino setup](https://www.pjrc.com/teensy/td_download.html)
2. In Library Manager, install **Adafruit PWM Servo Driver Library**, **Adafruit
   MPU6050**, **Adafruit Unified Sensor**, and **Adafruit BusIO**. The PWM-only
   tests use the PWM driver and BusIO. The legacy pitch-only v1/v2 sketches
   additionally require PID_v2. The upstream Nova snapshot has a separate
   dependency set.
3. Use **Verify** to build first. From the repository root, the equivalent CLI
   check with Teensy support installed is:

   ```sh
   arduino-cli compile --fqbn teensy:avr:teensy40 firmware/experiments/ik_balance
   ```

4. Disconnect battery power for USB upload. Check the board and unique COM
   port, then upload. For a powered run, follow the
   [power and startup procedure](../docs/handoff.md#reproduce-the-balance-baseline).
   Several motion sketches start automatically on power-up.

The IK sketches, IK photo poses, v3, and the servo sequence use **115200 baud**.
The offset calibration tool, push-up demo, IMU readout, and legacy pitch-only
v1/v2 use **19200**.

The IK sketches were built for Teensy 4.0 using Teensyduino 1.59.0 and
Arduino CLI 1.5.1. The installed library versions were PWM Servo Driver
3.0.2, MPU6050 2.2.9, Unified Sensor 1.1.15, and BusIO 1.17.4.

## Configuration changes

The installed channel and geometry records are in [robot.json](../config/robot.json)
and [hardware](../docs/hardware.md). Sketches embed a copy so they work on
their own. Update each current-wiring sketch you intend to run if you change
the physical build. A legacy or recorded baseline should keep its historical
settings. Run the repository checker after a change. Bench tests establish
whether the new calibration is suitable for the individual robot.
