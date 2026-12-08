# Firmware experiments

All IK sketches use the current rear-first wiring and 115200 baud. They are
standalone Arduino sketches with the calibration and model used at that
stage. Use the [handoff runbook](../../docs/handoff.md) for power-up and setup.

| Sketch | Purpose and recorded status |
| --- | --- |
| [ik_planar](ik_planar/ik_planar.ino) | Suspended coordinated forward and up motion. Movement direction was demonstrated. The sketch requests 25 mm up and 50 mm forward. |
| [ik_body_height](ik_body_height/ik_body_height.ino) | Coordinated 5 mm body-height changes. Looked normal under load. |
| [ik_sideways](ik_sideways/ik_sideways.ino) | Suspended outward/inward motion, one leg at a time. Dominant lateral motion observed, with some jerkiness. |
| [ik_body_pose](ik_body_pose/ik_body_pose.ino) | Loaded pitch/roll poses with planted feet. Single-axis targets 5°, combined targets 3° per axis. Broadly correct by observation. |
| [ik_balance](ik_balance/ik_balance.ino) | Latest working balance baseline. IMU feedback requests a body pose through IK. |
| [ik_weight_shift](ik_weight_shift/ik_weight_shift.ino) | Four-foot translation first. Foot lift is disabled by default. |
| [ik_left_rear_lift](ik_left_rear_lift/ik_left_rear_lift.ino) | Automatic 10 mm lift attempt. Worked suspended, with clearance unresolved under load. |
| [ik_slow_crawl](ik_slow_crawl/ik_slow_crawl.ino) | One-cycle hardware-untested crawl proposal. Nominal reach and support checks use a model. |
| [pitch_roll_stabilization_v3](pitch_roll_stabilization_v3/pitch_roll_stabilization_v3.ino) | Earlier hardware-tested direct mixer for the current wiring. Original header calls it proof of concept v2. |
| [pitch_stabilization_v1](pitch_stabilization_v1/pitch_stabilization_v1.ino) | Early pitch-only hardware test for legacy wiring. |
| [pitch_stabilization_v2](pitch_stabilization_v2/pitch_stabilization_v2.ino) | Untested pitch-only proposal for legacy wiring. |

V1/v2 use rear-left, front-left, rear-right, front-right ordering. Current
wiring is rear-left, rear-right, front-left, front-right. The
[upstream Nova snapshot](../reference/nova_sm3_teensy_v4_2) has its own map.
Use [hardware](../../docs/hardware.md#servo-channel-map) to match the sketch to
the harness.

The IK source comes from the development sessions. Hardware test status is
based on the observations in the [test record](../../docs/testing.md).
