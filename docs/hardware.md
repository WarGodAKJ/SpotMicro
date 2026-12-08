# Hardware and wiring

## Safety rules

- Keep hands, cables, and tools outside the leg workspace whenever servo power is enabled.
- Support the chassis on a rigid stand so no foot can catch on the bench during initial tests.
- Keep the LiPo battery accessible for immediate disconnection.
- Power off before changing any PCA9685, servo, Teensy, Nano, or IMU connection.
- Never power a servo from the Teensy USB or logic rail.
- Confirm polarity and rail voltage with a multimeter before reconnecting electronics.
- Treat a hot regulator, hot battery, missing status LED, unexpected reset, or burning smell as a fault. Disconnect power immediately.

The development history includes a short circuit and a failed servo driver. Do not bypass the staged checks in [testing.md](testing.md).

## Electrical architecture

The documented build uses an 11.1 V nominal 3S LiPo and separate regulated
rails. The voltages below describe the recorded build. Read the installed
regulator, servo and controller labels and measure the outputs before
adjusting either rail.

```text
3S LiPo
  +-- regulated servo rail (approximately 6.8 V) --> PCA9685 V+ --> 12 servos
  +-- regulated logic rail (approximately 5.4 V) --> controller electronics

Teensy 4.0 -- I2C/Wire --> PCA9685 logic (0x40)
Teensy 4.0 -- I2C/Wire1 --> MPU6050 (0x68, SDA 17, SCL 16)
```

All communicating devices share a ground. The PCA9685 logic supply and its
servo V+ terminal are separate. The high-current rail goes to V+ and the
servos. Verify the driver board's VCC, pull-up voltage, and connector polarity
on the installed hardware. On Teensy 4.0 the primary Wire pins are SDA 18
and SCL 19. The IMU uses the separate pins below.

### USB service mode

The robot previously used USB to power and program the Teensy while the battery independently powered the servo rail. The logic-rail lead to Teensy/Nano VIN was disconnected in that service configuration to avoid back-powering the laptop.

Do not copy this arrangement blindly: verify the exact PCB trace and Teensy VIN/VUSB isolation on the physical build before connecting USB and battery at the same time. If the power topology is uncertain, disconnect the battery and resolve it with a continuity test first.

## Servo channel map

This table applies to the IK sketches, the servo sequence, v3, and the
remapped push-up demo. V1/v2 retain legacy wiring.

| PCA9685 channel | Leg | Joint | Servo class | Final offset |
| ---: | --- | --- | --- | ---: |
| 0 | Rear left | Hip | 20 kg | -3 deg |
| 1 | Rear left | Thigh | 20 kg | +7 deg |
| 2 | Rear left | Knee | 35 kg | -4 deg |
| 3 | Rear right | Hip | 20 kg | +3 deg |
| 4 | Rear right | Thigh | 20 kg | -1 deg |
| 5 | Rear right | Knee | 35 kg | +3 deg |
| 6 | Front left | Hip | 20 kg | -3 deg |
| 7 | Front left | Thigh | 20 kg | -2 deg |
| 8 | Front left | Knee | 35 kg | -2 deg |
| 9 | Front right | Hip | 20 kg | +2 deg |
| 10 | Front right | Thigh | 20 kg | +4 deg |
| 11 | Front right | Knee | 35 kg | +7 deg |

The right-side thigh and knee servos are mechanically mirrored. A visually symmetric crouch therefore uses opposite angle directions on the left and right sides.

## Earlier harness

The previous project wiring ordered legs rear-left, front-left, rear-right, front-right.
The middle two connector groups were swapped. Offsets moved with the motors:
old 6-8 became new 3-5; old 3-5 became new 6-8. See [legacy firmware](../firmware/experiments/README.md).

## Installed MPU6050 wiring and axes

| Breakout pin | Connection |
| --- | --- |
| VIN | Teensy 3.3V |
| GND | Common ground |
| SCL | Teensy 16 |
| SDA | Teensy 17 |
| 3Vo, INT | Unused |

Configure SDA/SCL before starting Wire1, then set its clock to 400 kHz.
The PCA9685 remains on primary Wire at 0x40; the MPU is on Wire1 at 0x68.
Confirmed axes are +X rearward, +Y rightward, +Z upward.
Pitch uses atan2(ax, sqrt(ay*ay + az*az)); roll uses atan2(ay, az).
Gyro rates are -gyroY for pitch and +gyroX for roll.
Positive pitch means rear raised; positive roll means right raised.
The earlier build showed about 5° of mounting roll bias. The IK balance
sketch calibrates a gravity reference on startup, with the robot settled
on a level surface.

## Mechanical reference

| Measurement | Prototype value |
| --- | ---: |
| Thigh axis to knee axis | 105 mm |
| Knee axis to foot contact | 140 mm |
| Hip axis to thigh axis | 37 mm |
| Front to rear hip spacing | 285 mm |
| Left to right hip spacing | 135 mm |

Measure between pivot centers with the actual links installed. The knee
servo directly drives the lower leg. The model treats the 37 mm separation
as lateral. Remeasure before applying the same model to a rebuild. Mass
distribution and exact servo model numbers need an inventory at turnover.
[Calibration guide](calibration.md)

## Original Nova map

The unmodified Nova SM3 v4.2 reference uses the channel groups `0-2`, `4-6`, `8-10`, and `12-14`, and it assigns leg names differently. The project robot uses `0-11` continuously. Uploading upstream motion code without recalibration and remapping can actuate the wrong joints.
