# Project case study

## Goal and ownership

SpotMicro is an experimental 12-servo quadruped built on the Nova SM3 mechanical
design. The goal was to get repeatable posture control on a real, low-cost
printed mechanism, then use it as the starting point for walking.

I'm Atharva Joshi, the maintainer of this build's repository. My contributions were the
actuator bring-up, rear-first channel rewire, calibration and geometry
measurements, and hands-on testing and iteration of the control sketches. I
used Codex for sketch drafting and iteration. The physical observations and
measurements below came from tests on this robot. Chris Locke authored the
Nova SM3 design and upstream reference firmware.

## How the design evolved

I first checked each actuator and verified the harness one channel at a time.
After rewiring, I moved the calibration offsets with the physical motors. I
then fused accelerometer and gyro readings and applied mirrored corrections
directly to opposing thighs and knees. That controller recovered from slow
tilts, including diagonals. A faster shake exposed a limit when the robot
overcorrected and tipped.

I measured the link lengths and used side-on photos of the rear-left leg to
estimate how much physical travel each servo command produced. I developed
the IK experiments in stages: planar movement, body height under load, lateral
leg movement, and chassis pitch and roll with the feet planted. The latest
controller takes an attitude error, requests a bounded chassis pose, and
solves for each joint from the nominal foot locations. This gives the control
loop a body-space target and a way to reject poses outside the modeled
workspace. [Control architecture](architecture.md)

## Evidence and unfinished work

| Test | Observation |
| --- | --- |
| Rewired servo sequence | All twelve channels activated in order. |
| Direct pitch/roll leveling | Corrected tilts and diagonals on the board. Faster shaking eventually caused a tip-over. |
| Loaded body height and attitude | Coordinated movement looked broadly correct under load. Joint motion showed some jerkiness across the IK bring-up tests. |
| IK-based balancing | Worked on small inclines and a roughly 20° board incline with no visible jitter. Residual body angle and repeatability were not instrumented. |
| Rear-left foot lift | The foot rose with the chassis supported. Under load, the chassis dipped and the foot stayed down. |
| One-cycle crawl | A sketch exists. Ground locomotion is unverified. |

The ground lift illustrates the distinction between commanding a foot position
and unloading that foot. The next useful measurement is load transfer at the
rear-left foot, alongside video of chassis translation and deflection. That
evidence will help determine whether to change the stance, measure the center
of mass, or repair a mechanical issue. [Test record](testing.md)

[Earlier balancing video](../Auto%20Balancing%20Video.mp4) · [Maintainer handoff](handoff.md) · [Original Nova SM3 project](https://github.com/cguweb-com/Arduino-Projects/tree/main/Nova-SM3)
