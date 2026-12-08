# Control architecture

## The current balance loop

```text
MPU6050 acceleration and angular rate
    → calibrated gravity estimate
    → filtered pitch and roll feedback
    → bounded body pose
    → transform fixed foot targets into the body frame
    → solve three joint commands per leg
    → apply offsets and write PCA9685 pulses
```

The [IK balance sketch](../firmware/experiments/ik_balance/ik_balance.ino)
averages acceleration and gyro samples while the robot stands still. The
average gravity vector defines up, and projecting the rear axis onto the
horizontal plane defines the calibrated frame. The gyro predicts how gravity
rotates in the sensor frame. The accelerometer corrects drift, weighted by
how closely the measured acceleration resembles gravity. The filter can
still mistake acceleration of the board for tilt.

The nominal update interval is 20 ms (50 Hz), with serial telemetry every
200 ms. Both axes use proportional gain 1.2 and rate gain 0.06. The angle and
rate deadbands are 0.35° and 0.8°/s. The controller enforces
`abs(pitch) + abs(roll) <= 5°`, so diagonal requests share one budget.
Each pose axis moves at up to 6°/s along the line toward the target. Telemetry
reports estimated attitude and commanded correction separately.

Before moving, startup checks a 0.5° grid over the pose envelope. An invalid
command, invalid IMU update, loop gap greater than 100 ms, or estimated
pitch/roll over 20° on either axis can latch a halt. It holds the last PWM
outputs and signals the fault by flashing the LED rapidly. The chassis
can still fall or the servos can remain under load.

## Geometry and command conventions

| Frame | Positive axes |
| --- | --- |
| Body and modeled world | X forward, Y left, Z up |
| Installed IMU | X rearward, Y rightward, Z up |
| Local leg target | Rearward, outward, down |

The solver uses the measured link lengths and hip spacing in [hardware](hardware.md#mechanical-reference).
It rotates the foot targets into the body frame, accounts for the hip
offset, then solves the two-link sagittal geometry with the bent-knee
branch. Left/right actuator commands are mirrored through the side-sign
arrays. The positive sensed rear-high or right-high error maps to a
front-up or left-up corrective body pose, respectively.

The neutral crouch uses common nominal thigh/knee commands of 115/65 with
hip at 90. The reference angles and 1.5° joint rotation per command unit are
provisional. The 37 mm axis separation is modeled as lateral. A calibration
offset is a separate per-servo quantity applied at the output.

The balance sketch checks nominal commands within 45–135 and calibrated
commands within 40–140. It checks narrower common-frame hip, thigh, and
knee bounds in the leg solver as well. The driver sends a PCA9685 pulse
derived from the calibrated command. The IK uses commanded pose and
nominal foot locations, with no measured joint angle or foot contact.
Flex, backlash, coarse PWM timing and slip can change the real pose.

## Walking experiment

The [crawl sketch](../firmware/experiments/ik_slow_crawl/ik_slow_crawl.ino)
checks reachability, command increments, and the distance of an assumed
center of mass to the edges of the three-foot support triangle. It shifts
weight, lifts, swings, lowers, and recenters for each foot. A small IMU
assist adjusts posture within joint limits. The model uses the chassis
center for its initial center-of-mass estimate.

The robot's physical center of mass and contact state are unmeasured.
The latest ground lift test found an unresolved load-transfer issue.
See [test record](testing.md#weight-transfer-and-walking) before working on
the gait.

## Earlier firmware

[V3](../firmware/experiments/pitch_roll_stabilization_v3/pitch_roll_stabilization_v3.ino)
uses filtered attitude and a direct four-corner thigh/knee mixer. It is
the earlier balancing baseline. It holds the hips at calibrated home and
mixes pitch and roll into compression commands around a 25° crouch.
Each corner is bounded to ±20° and slews up to 60°/s. It starts with
250 still samples, runs nominally at 50 Hz, and prints at 10 Hz.
Above 35° of estimated deviation it slews back toward the base crouch.
V3 resumes correction when the estimate returns within the threshold.
[Version and wiring history](../firmware/experiments/README.md)
