# Testing and results

These observations come from the prototype hardware sessions. Keep the
[handoff startup procedure](handoff.md) and [servo map](hardware.md#servo-channel-map)
open during bench work.

## Development record

| Stage | Reported outcome |
| --- | --- |
| Rewired actuator sequence | All twelve channels responded in numeric order. |
| MPU check | Sensor found on Wire1 at 0x68. A blank monitor was traced to COM-port selection. |
| V3 direct pitch/roll balance | Recovered from pitch, roll, and diagonal tilts. Increasing shake frequency eventually caused a tip-over. |
| Planar and sideways IK | Correct movement directions overall. Small unwanted motion, return error, and jerkiness were visible. Distances in the sketches are targets. |
| Body height and attitude | Body-height changes looked normal under load. Loaded pitch and roll tests worked by visual observation. |
| IK balance | Corrected slow inclines, including a board tilt estimated at roughly 20°, with no visible jitter. No logged chassis-angle accuracy or frequency limit. |
| Four-foot translation | Forward/right shift looked fine before lift. At 20 mm commanded forward and right, paper under the rear-left foot became at most slightly easier to move. |
| Rear-left lift | Visible while suspended. The chassis dipped toward the rear-left corner with the robot on the ground and that foot stayed down. |
| One-cycle crawl | Latest proposal. Hardware trial pending. |

The [earlier auto-balancing video](../Auto%20Balancing%20Video.mp4) shows the
pre-IK milestone. It was already in the repository when the IK work began.

For a v3 comparison run, use the same slow edge and diagonal sequence below.
Allow its startup centering and calibration to complete. At 115200 baud, record
`PitchTarget`, `RollTarget`, the pitch/roll estimates and errors, `Trust`,
and the applied `LR`, `RR`, `FL`, and `FR` corrections. The remapped push-up
demo and revised IMU readout still await a physical retest.

## Repeat the IK balance test

1. Follow the [startup sequence](handoff.md#reproduce-the-balance-baseline).
   Let the robot settle on a level board with the catch support in place.
2. Slowly incline the board by roughly 2–3° at one edge. Start with rear,
   then front, right, and left. Return to level between directions. Try
   a small diagonal only after the single-axis checks.
3. Observe the board angle, chassis angle, supporting feet, and whether
   correction settles when the board returns. Stop if the chassis moves
   farther into the tilt, begins to oscillate, or contacts the support.
   Keep high-frequency shaking out of routine acceptance tests.

Log telemetry at 115200 baud in verified USB service mode or film the LED and
motion together. `RearHigh` and `RightHigh` are the gravity-based tilt estimates
in degrees. `PitchCorrection` and `RollCorrection` are the commanded body
pose. `AccelTrust` indicates how strongly acceleration contributes to the
estimate. Use a separate inclinometer or a fixed camera to measure residual
chassis tilt. Record board and chassis angles separately.

## Weight transfer and walking

1. Open [ik_weight_shift](../firmware/experiments/ik_weight_shift/ik_weight_shift.ino)
   with `kEnableFootLift = false`. Mark the four foot positions on a flat,
   nonslip surface. Use a close catch support and film from a fixed, low
   diagonal view that shows all feet.
2. Compare neutral and forward/right shift. Track chassis translation,
   roll, foot slip, and flex. A paper pull test at the rear-left foot is
   a qualitative check. Position the paper before motion and pull it
   clear from outside the leg workspace. For a repeatable comparison,
   measure foot load with comparable supports at all four feet.
3. Proceed to the [rear-left lift](../firmware/experiments/ik_left_rear_lift/ik_left_rear_lift.ino)
   only after confirming the shift consistently unloads it. The imported
   sketch starts at a 15 mm forward/right shift and a 10 mm lift. Later
   tests tried 20 mm shifts. Retest suspended first. On the ground, verify
   the other three feet remain planted and the raised foot actually clears.
4. After a repeatable single-foot lift and stable touchdown, use the
   [crawl sketch](../firmware/experiments/ik_slow_crawl/ik_slow_crawl.ino)
   suspended to verify rear left → front left → rear right → front right.
   Its nominal targets are 20 mm clearance and 20 mm forward travel per
   foot. With a catch support, check clearance before swing and touchdown
   before recentering. Stop on dragging, slipping, dipping, or a halt.
   One cycle is commanded, followed by stance hold and small IMU assist.

## Record a run

Copy the fields below into a test note, issue, or pull request.

```text
Date / operator:
Commit / sketch / changes to constants:
Wiring, offsets, power mode and installed parts:
Surface, support, placement and calibration:
Commanded motion and separately measured motion:
Feet planted / clearance / slip / chassis deflection:
Telemetry, LED or exact fault message:
Outcome, stop reason and media reference:
```
