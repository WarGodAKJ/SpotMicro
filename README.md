# SpotMicro

A 3D-printed quadruped that uses a Teensy 4.0 and an IMU to correct its posture on
an inclined surface. The chassis is based on Chris Locke's Nova SM3. This
repository follows our build from servo bring-up to three-joint leg kinematics.

![SpotMicro prototype with its printed links, wiring, and servo driver exposed](docs/media/spotmicro.png)

[Watch the earlier balancing demo](Auto%20Balancing%20Video.mp4) · [Read the project case study](docs/project.md) · [Start the maintainer handoff](docs/handoff.md)

## Where the project stands

The latest balance sketch estimates pitch and roll from the MPU6050 and uses
inverse kinematics (IK) to coordinate all twelve servos. I observed smooth
correction with no visible jitter on slow inclines, including a board tilt of
roughly 20°. The controller requests up to 5° of combined body correction.
The board angle was an informal estimate, and residual chassis tilt was not
measured.

Walking is the next milestone. The left-rear foot lifted with the robot
suspended. Under its own weight, the chassis dipped toward that leg and the
foot stayed in contact. The one-cycle crawl sketch is an untested experiment.
The [test record](docs/testing.md) describes the observations and how to repeat
them.

## My role

I'm Atharva Joshi, the maintainer of this repository. My work on this build
covered actuator bring-up and rewiring, servo calibration, measuring the leg
geometry, and testing and iterating the balance and IK firmware on the robot.
The Nova SM3 chassis and reference firmware are credited to Chris Locke.
[Project scope and engineering decisions](docs/project.md)

## Find your way around

| If you need to… | Start here |
| --- | --- |
| Understand the project and my contribution | [Case study](docs/project.md) |
| Take over the robot and reproduce the working baseline | [Maintainer handoff](docs/handoff.md) |
| Trace power, pins, channels, and offsets | [Hardware](docs/hardware.md) · [Configuration](config/robot.json) |
| Choose, build, or upload a sketch | [Firmware guide](firmware/README.md) |
| Understand the estimator, IK, and motion checks | [Control architecture](docs/architecture.md) |
| Reproduce a test or pick the next experiment | [Test record](docs/testing.md) · [Roadmap](docs/roadmap.md) |

[Nova SM3 source and build material](https://github.com/cguweb-com/Arduino-Projects/tree/main/Nova-SM3) · [Third-party notices and license status](THIRD_PARTY_NOTICES.md)
