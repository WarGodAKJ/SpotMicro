# Maintainer handoff

## First session

1. Inventory the physical robot before powering it. Find the chassis stand,
   battery disconnect, matching LiPo charger, USB data cable, and multimeter.
   Photograph the regulator labels, connectors, and both ends of the harness.
   Mark the robot's front and label the four servo groups at the driver.
2. Read the [hardware map](hardware.md) and confirm this chassis matches the
   rear-first revision. Check the hip, thigh, and knee connector order and the
   servo rail independently. Trace how the Teensy is powered before connecting
   USB. If the physical wiring disagrees with the guide, resolve it before
   energizing the servo rail.
3. Set up Arduino IDE and compile with **Teensy 4.0** selected. Open the
   [firmware guide](../firmware/README.md) for dependencies, board settings, and
   a build command. Each folder is a separate program.
4. With servo power disconnected, verify the Teensy USB port and run the IMU
   readout. Check that raising the rear increases pitch and raising the right
   side increases roll. Use the [troubleshooting table](#troubleshooting) if the
   device or serial output is missing.
5. Establish a reference pose and check the channel map. Run
   [servo_sequence](../firmware/diagnostics/servo_sequence/servo_sequence.ino)
   with the chassis on a stand and every foot clear. The range is nominal
   90° → 102° → 78° → 90°. Confirm the named joint moves and the remaining
   joints hold. The LED stays on when the sequence finishes. Recalibrate any
   replaced or reindexed servo before doing a loaded test.
6. Reproduce the [IK balance baseline](#reproduce-the-balance-baseline). A
   short, slow tilt in each direction is enough for an initial run. Record the
   hardware configuration, commit, observed response, and any faults.
7. Resume work at the [weight-transfer gate](testing.md#weight-transfer-and-walking).
   For the first experiment, keep all four feet on the ground.

## Reproduce the balance baseline

Open [ik_balance](../firmware/experiments/ik_balance/ik_balance.ino) and upload
over USB with the battery disconnected. Unplug USB before using the verified
standalone battery wiring. Use USB serial during powered tests only after
confirming the service wiring described in [hardware](hardware.md#usb-service-mode).

Start with the chassis supported and legs clear. The controller checks the
modeled pose range, waits five seconds, then commands its crouch. That first
move can be abrupt. During the 30-second slow blink, position the robot on a
level, rigid board with all four feet planted. Keep a catch support close
beneath the chassis without carrying its weight. Clear hands and cables and
leave the board still as the IMU calibrates. Stabilization begins about
40 seconds after power-on. See the [test record](testing.md#repeat-the-ik-balance-test)
for directions, telemetry, and stop conditions.

On this sketch, a steady LED follows the placement window and remains on
during calibration and operation. A rapid blink and `HALTED:` indicate a
latched fault. The controller holds its last commanded pose. Remove servo
power with the chassis supported if motion, heating, or loss of posture makes
it unsafe to continue. Read the fault before resetting.

## Troubleshooting

| Symptom | Check first |
| --- | --- |
| Teensy missing at upload or serial blank | Confirm a USB data cable, Teensy 4.0, the actual Teensy COM port, and the sketch's baud rate. The earlier blank monitor was a Windows COM-port selection issue. Standalone sketches do not wait for a serial connection. |
| `PCA9685 not found` or no joints respond | Check primary Wire, 0x40, PCA9685 logic power and ground. Confirm the servo V+ rail separately. |
| `MPU6050 not found` or invalid readings | Verify VIN on 3.3 V, common ground, pins 17/16 on Wire1, and address 0x68. Rerun the readout with servo power disconnected. |
| Wrong leg or a joint hits a stop | Power down and trace the channel. Check horn indexing, offsets, and the mirrored-side convention. Recheck unloaded. |
| `Correction envelope exceeds IK limits` or gait preflight halt | Record the exact message and sketch revision. Check geometry, signs, and servo limits. Reduce the requested workspace and re-run the unloaded checks before changing limits. |
| Crouch looks uneven or balance reinforces tilt | Check foot heights, horn indexing, MPU mounting, and level startup calibration. Confirm the measured directions in the readout before touching controller signs. |
| Foot moves in the air but drags on the floor | Check weight transfer, planted-foot slip, linkage flex, and servo sag under load. Record chassis motion and rear-left contact separately. |
| Jerky movement or warm servos | Inspect fasteners, links, friction, regulator behavior and measured rail sag under load. Quantization and gear play can also affect small moves. |

## Transfer with the hardware

The repository contains the build's observed configuration, calibration,
firmware, and test history. At turnover, record the installed servo and
regulator model numbers, battery and charger labels, printed part revisions,
and condition of the horns and fasteners. Provide access to the physical
robot, test stand, spares, and any school-owned storage or CAD folders.
Capture a current wiring photo or schematic and identify which hardware
matches it. Those inventory details and local access arrangements still need
confirmation at the physical handoff.

For each change, record the revision, wiring/offsets, power arrangement, test
surface, support method, telemetry, video, observations, and stop reason. Keep
test media free of accounts and local paths before sharing. See the
[contribution guide](../CONTRIBUTING.md) for the repository checks.
