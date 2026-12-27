# Avarodhak Kinematic Follower

A vision-assisted human-following drone prototype built around a
Raspberry Pi 5, Hailo-8L AI accelerator, camera input, and an ArduPilot
flight controller communicating over MAVLink.

The system detects people using a YOLOv8-compatible Hailo model, tracks
a selected person across frames, estimates target range and bearing from
calibrated camera geometry and assumed human dimensions, and computes
velocity/yaw setpoints for the follower aircraft. It also provides a
live MJPEG dashboard and records command/flight-controller telemetry for
post-run analysis.

> **Project scope:** This repository contains the human-following
> implementation. It is not a drone-to-drone following implementation.
> Drone-to-drone following would require a separate leader telemetry and
> relative-position architecture.

## Main capabilities

-   Person detection using a Hailo-compatible YOLO model.
-   Persistent centroid-based tracking and target locking.
-   Camera-based range and bearing estimation using calibration
    parameters and human-size assumptions.
-   Follow setpoint generation with speed limits, smoothing, target-loss
    handling, and stale-command handling.
-   MAVLink telemetry monitoring and velocity setpoint transmission to
    ArduPilot.
-   Command gating based on flight-controller heartbeat, armed state,
    and GUIDED mode.
-   MJPEG camera stream and status dashboard.
-   CSV logging of transmitted commands and flight-controller-reported
    targets.
-   Optional ArduPilot DataFlash `.bin` log analysis for distance
    summaries.

## Hardware and software

### Hardware referenced by the implementation

-   Raspberry Pi 5
-   Hailo-8L AI accelerator / AI HAT
-   Camera supported by `rpicam-vid`
-   ArduPilot-compatible flight controller
-   Drone power system and telemetry/network link appropriate to the
    test setup

### Main software dependencies

-   Python 3
-   OpenCV (`cv2`)
-   NumPy
-   pymavlink
-   HailoRT Python API (`hailo_platform`)
-   Raspberry Pi camera tools (`rpicam-vid`)

The Hailo runtime, driver, model file, and Python package must be
installed and compatible with the Raspberry Pi and accelerator. Install
dependencies using the environment and package versions validated for
your device; a generic `pip install` is not sufficient to install the
Hailo runtime.

## Repository layout

``` text
PROJECT-JATAYU--GUARDIAN-DRONE/
├── README.md
└── human_following.py
```

Keep the model file and any calibration/configuration files in the
locations expected by the script, or update the corresponding constants
in the Python file.

## Configuration

Review the configuration section near the top of `human_following.py`
before running.

Important settings include:

  ------------------------------------------------------------------------------------------------------
  Setting                                                          Current default Purpose
  ------------------------------------ ------------------------------------------- ---------------------
  `HEF_PATH`                             `/usr/share/hailo-models/yolov8s_h8l.hef` Hailo model file

  Camera frame                                                         `640 × 480` Camera capture
                                                                                   dimensions

  Model input                                                          `640 × 640` Inference input
                                                                                   dimensions

  `CONF_THRESH`                                                             `0.45` Detection confidence
                                                                                   threshold

  Dashboard                                                         `0.0.0.0:8080` HTTP dashboard/stream
                                                                                   endpoint

  `UART_CONN`                                                `udpin:0.0.0.0:14553` MAVLink UDP input
                                                                                   endpoint

  `ENABLE_VELOCITY_TX`                                                      `True` Enables setpoint
                                                                                   transmission when the
                                                                                   safety gate permits
                                                                                   it

  `ALLOW_TX_WHEN_DISARMED_BENCH`                                           `False` Disarmed bench
                                                                                   transmission remains
                                                                                   disabled by default

  `REQUIRE_GUIDED_FOR_BENCH_PREVIEW`                                        `True` Keeps preview
                                                                                   behavior tied to the
                                                                                   configured
                                                                                   flight-mode gate
  ------------------------------------------------------------------------------------------------------

The source also contains camera calibration values, human-size
assumptions, follow-distance limits, velocity limits, and target-loss
timing parameters. These values must be validated for the actual camera
mounting, lens, aircraft, and test environment. In particular, range
estimates based on assumed human dimensions are approximate.

## Network and MAVLink setup

The default `UART_CONN` is `udpin:0.0.0.0:14553`, which expects MAVLink
packets to arrive at UDP port `14553`.

If using MAVProxy as the relay, configure its master connection for the
actual flight-controller connection and add the required UDP outputs for
the Raspberry Pi and ground station. The exact `--master` connection and
destination IP addresses depend on your wiring and network.

Example MAVProxy output commands (replace addresses to match the current
network):

``` text
output add 0.0.0.0:14553
output add <GROUND_STATION_IP>:14552
```

Do not copy example IP addresses blindly. Confirm the Raspberry Pi,
flight controller, and ground station network topology first. Avoid
running multiple MAVLink routers or forwarding loops on the same ports.

## Running

1.  Connect the camera and Hailo accelerator to the Raspberry Pi.
2.  Confirm the camera is detected and `rpicam-vid` can capture frames.
3.  Confirm the Hailo device is detected and the HEF file exists at
    `HEF_PATH`.
4.  Activate the Python environment containing the compatible OpenCV,
    NumPy, pymavlink, and HailoRT packages.
5.  Confirm the flight-controller MAVLink connection and UDP forwarding
    are correct.
6.  Review all configuration values and safety gates.
7.  Start the script:

``` bash
python3 human_following.py
```

The program prints the dashboard URL using the Raspberry Pi's detected
IP address. Open the displayed URL from a device on the same network,
typically:

``` text
http://<RASPBERRY_PI_IP>:8080/
```

The dashboard provides the camera stream and runtime status. The script
also creates run-specific CSV logs when command logging is enabled.

## Logging and analysis

The implementation supports CSV recording of transmitted setpoints and
flight-controller-reported target information. It also includes optional
analysis of ArduPilot DataFlash `.bin` logs.

Use the script's built-in command-line help to inspect the exact
analysis arguments supported by the current version:

``` bash
python3 human_following.py --help
```

Keep raw flight logs and generated CSV files in a separate data
directory rather than committing large run artifacts to Git.

## Safety notes

**This software can transmit movement setpoints to a real flight
controller. It is experimental and is not a certified flight-control or
collision-avoidance system.**

-   Begin with simulation, then stationary bench tests with propellers
    removed.
-   Verify the flight-controller mode, arming state, heartbeat,
    failsafes, geofence, and kill/disarm procedure independently of this
    application.
-   Keep `ALLOW_TX_WHEN_DISARMED_BENCH = False` except where a
    controlled bench test explicitly requires otherwise, with propellers
    removed.
-   Do not assume that a software gate replaces ArduPilot failsafes or a
    trained pilot's supervision.
-   Validate camera calibration, range estimates, velocity limits, and
    target-loss behavior before any controlled flight test.
-   Never test near people, vehicles, buildings, or other aircraft.
    Follow local aviation rules and obtain the required permissions.
-   Stop testing immediately if the aircraft behaves unexpectedly.

## Current limitations

-   Target range depends on camera calibration and assumed human
    dimensions, so it can be inaccurate when the person is partially
    occluded or not fully visible.
-   Visual tracking can lose identity when targets cross, become
    occluded, or leave the frame.
-   Performance depends on lighting, camera quality, model accuracy,
    Hailo runtime compatibility, and network/MAVLink reliability.
-   This repository version follows a human target. It does not yet
    implement leader-drone telemetry fusion or drone-to-drone formation
    following.

## Future development

Potential extensions include drone-specific detection, leader/follower
telemetry separation, relative NED position estimation, formation
control, stronger target identity management, and additional independent
failsafes. These are future development items, not capabilities claimed
by the current human-following code.

## License

Add the license and attribution terms applicable to this project before
distributing or reusing the code.
