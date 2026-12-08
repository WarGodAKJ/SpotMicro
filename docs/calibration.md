# Servo calibration

Calibration aligns each mechanically installed servo with the software's 90-degree reference.

## Before starting

1. Read [hardware.md](hardware.md), especially the USB service-mode warning.
2. Support the chassis so all four legs can move freely.
3. Inspect every horn, fastener, extension cable, and PCA9685 connector.
4. Verify servo-rail voltage and polarity with a multimeter.
5. Keep the battery disconnect within reach.

## Procedure

1. Open `firmware/tools/servo_calibration/servo_calibration.ino` in Arduino IDE.
2. Select Teensy 4.0 and upload over USB with battery power disconnected.
3. Open Serial Monitor at `19200` baud.
4. Apply servo power using the verified service-mode wiring.
5. Adjust one channel at a time:

   - `0+` increases channel 0 by one degree.
   - `5-` decreases channel 5 by one degree.
   - `p` prints all offsets.
   - `r` resets all offsets to zero.
   - `h` prints help.

6. Center the hip axes and make the thigh/knee linkages visually symmetric without forcing a joint against a mechanical stop.
7. Copy the printed values to the configuration and current-wiring sketches
   being qualified. Save the original tested settings in version control.
   The checker pins this build's recorded offsets, so update the recorded
   expectation deliberately with evidence from the new calibration.
8. Run `python scripts/check_repository.py` to confirm the copies agree.

## Recorded calibration

The final values from the documented hardware session are:

```cpp
{-3, 7, -4, 3, -1, 3, -3, -2, -2, 2, 4, 7}
```

Offsets are specific to the installed horns and servos. Recalibrate after replacing a servo, moving a horn, changing linkage geometry, or rebuilding a leg.

These values follow the new order rear-left, rear-right, front-left, front-right.
The previous middle connector groups exchanged positions; their offsets moved with
the motors. This is a reordering of existing calibration, not a new calibration measurement.

## Check the IK angle model

Offsets center individual joints. The IK solver also needs a relationship
between a nominal command and the physical joint angle. On the rear-left
leg, the initial model was estimated from three suspended, side-on poses.

| Pose | Hip (ch 0) | Thigh (ch 1) | Knee (ch 2) |
| --- | ---: | ---: | ---: |
| A, nominal home | 90 | 90 | 90 |
| B, thigh moved | 90 | 110 | 90 |
| C, knee moved | 90 | 110 | 70 |

Use a fixed side camera and a scale in the plane of the leg. Mark the
joint centers and compare link angles from A to B and B to C. Take a second
reading approaching from the opposite direction to expose backlash.
The [calibration pose sketch](../firmware/tools/ik_calibration_poses/ik_calibration_poses.ino)
cycles through A, B, and C with the chassis suspended and all legs clear.
It holds each pose for about 45 seconds. Repeated groups of one, two, or
three LED flashes identify the pose. A steady LED marks the return to home.

The model uses thigh reference 0°, knee reference −10°, and 1.5° of
physical rotation per command unit. The hip uses the same approximate
scale. These are provisional parameters estimated from the prototype,
with the rear-left calibration used as a starting point for the other
legs. Record measurements per joint before changing them.

Validate the result with the [planar](../firmware/experiments/ik_planar/ik_planar.ino)
and [sideways](../firmware/experiments/ik_sideways/ik_sideways.ino) sketches
with all feet clear. Use a grid behind the foot, film from a fixed
position, and record movement in the requested and unintended axes plus
the return error. Recheck under load using the staged
[test procedure](testing.md).
