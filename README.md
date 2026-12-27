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


## Mission Planner and ArduPilot configuration

For this implementation, the companion computer performs vision-based
tracking and sends velocity setpoints using
`SET_POSITION_TARGET_LOCAL_NED`. This is different from ArduPilot's
built-in GPS Follow-Me feature. Mission Planner is therefore used mainly
to configure and verify the flight-controller MAVLink connection,
GUIDED-mode behavior, telemetry, logging, and independent failsafes.
It does not tune the vision tracker’s camera geometry or software
control gains.

**Important:** ArduPilot parameter availability and behavior can vary
between vehicle types and firmware releases. Check every parameter in
Mission Planner against the documentation for the exact firmware running
on the aircraft. Do not blindly copy values from this README. Record the
actual values used on the test airframe.

### 1. Companion serial port and MAVLink

In Mission Planner, open **Config → Full Parameter List** and identify
the `SERIALx` port physically connected to the companion-computer
telemetry link. The `x` must match the actual flight-controller UART;
it is not a universal port number.

Review the following parameters where supported:

| Parameter | Configuration guidance |
|---|---|
| `SERIALx_PROTOCOL` | Set to `2` for MAVLink 2 on the UART used for the companion link. |
| `SERIALx_BAUD` | Select the baud rate used by the physical serial link. `115` commonly represents 115200 baud; `921` commonly represents 921600 baud. Both ends must match. |
| `BRD_SERx_RTSCTS` | If the board and UART use hardware flow control, configure it to match the actual wiring and companion configuration. Do not enable it unless the required RTS/CTS lines are connected and supported. |

The script's default `UART_CONN` is
`udpin:0.0.0.0:14553`, which is a **UDP endpoint**, not a direct
serial-device path. If MAVProxy or another MAVLink router bridges the
flight controller's serial connection to this UDP port, the
`SERIALx_BAUD` setting applies to the physical flight-controller-to-router
serial link. The router's UDP output must separately target the Raspberry
Pi's listening endpoint. A baud-rate setting does not configure UDP.

The script also defines `UART_BAUD` for its configured connection
workflow. Confirm how that value is used in the exact script version and
keep it consistent with the physical serial link if the script opens that
link directly. Do not assume it controls the `udpin` UDP socket.

### 2. GUIDED mode and companion setpoints

Review these parameters in the context of the installed Copter firmware:

| Parameter | Configuration guidance |
|---|---|
| `GUID_TIMEOUT` | Controls the timeout behavior when GUIDED movement commands stop arriving. Check the firmware's documented units and behavior. The timeout should be considered alongside the script's stale-command and target-loss handling, not chosen solely to create a “gentler” response. |
| `GUID_OPTIONS` | Review the supported bitmask options for the installed firmware. Preserve a usable RC pilot override during initial testing; do not set bits based on an example without checking their exact meanings. |
| `WPNAV_SPEED` | Navigation speed limit, commonly expressed in cm/s on ArduCopter. |
| `WPNAV_SPEED_UP` | Upward navigation speed limit, commonly expressed in cm/s. |
| `WPNAV_SPEED_DN` | Downward navigation speed limit, commonly expressed in cm/s. |

The script applies its own velocity limits before transmitting setpoints.
The ArduPilot navigation limits are additional flight-controller-side
constraints, not replacements for the script's limits. Verify the
applicable limits and units for the firmware version in use.

The script's command transmission gate expects a heartbeat and, under
normal operation, an armed flight controller in a mode listed by
`GUIDED_MODES` (currently `{"GUIDED"}`). Its configured
`ALLOW_TX_WHEN_DISARMED_BENCH` default is `False`. These software checks
do not replace the flight controller's own safety systems.

### 3. Telemetry rates and DataFlash logging

The companion application and its analysis tools need suitable telemetry
and log data. Review the telemetry stream-rate parameters for the
MAVLink channel actually used. Depending on the firmware and channel,
these may include `SRx_EXTRA1`, `SRx_EXTRA2`, and `SRx_EXTRA3`.
Alternatively, message intervals may be requested using
`MAV_CMD_SET_MESSAGE_INTERVAL` where supported and implemented.

Check that the messages needed by the companion workflow are available
at a useful rate, including:

- `ATTITUDE`
- `GLOBAL_POSITION_INT`
- `POSITION_TARGET_LOCAL_NED`, if required for setpoint monitoring

For post-flight DataFlash analysis, configure logging so the required
records are actually present. The script's optional `.bin` analyzer
looks for GPS, position/EKF, and rangefinder-related information where
available (including GPS, POS, and RFND records). Review `LOG_BITMASK`
and `LOG_DISARMED` as appropriate for the firmware and test plan.
A rangefinder record will only be available if a compatible rangefinder
is installed, configured, and producing data. Confirm the contents of a
sample DataFlash log before relying on the analysis.

The companion's CSV logs and the flight controller's DataFlash logs are
separate sources. Keep timestamps and test-run identifiers so they can
be correlated during analysis.

### 4. RC takeover, failsafes, and geofence

Before any propeller-on test, configure and independently test the
aircraft's safety behavior in Mission Planner. At minimum, review:

- **Flight Modes:** assign suitable pilot-selectable modes, such as
  `GUIDED`, `LOITER` or `ALT_HOLD`, and an appropriate recovery mode
  such as `RTL` or `LAND`, according to the aircraft, environment, and
  test plan.
- **RC failsafe:** review `FS_THR_ENABLE` and the related radio-failsafe
  settings. Verify the actual action on loss of RC input and ensure the
  pilot retains a reliable manual takeover path.
- **GCS/companion link failsafe:** review `FS_GCS_ENABLE` and
  `FS_OPTIONS` where supported. Determine how the aircraft behaves if
  MAVLink messages stop arriving. Do not assume a GCS failsafe will
  distinguish a companion-computer link from every other MAVLink link.
- **Geofence:** review `FENCE_ENABLE`, `FENCE_TYPE`, `FENCE_ALT_MAX`,
  and `FENCE_RADIUS` where supported. Configure conservative boundaries
  appropriate to the test site and verify the configured breach action.

Failsafe actions that are appropriate outdoors may be dangerous indoors
or near people. Choose and test the behavior for the actual operating
environment. Do not rely on parameter names alone: verify the resulting
behavior in simulation and controlled tests, with propellers removed
where practical. Keep an independent pilot-controlled disarm/kill
method available.

### 5. Native ArduPilot GPS Follow-Me is a separate feature

The current vision-following script does **not** use ArduPilot's native
GPS Follow-Me feature. It detects a person with the onboard camera and
sends GUIDED velocity setpoints from the companion computer.

If native GPS Follow-Me is evaluated as a separate mode or experiment,
the following parameters may be relevant on firmware that supports
them:

| Parameter | Purpose |
|---|---|
| `FOLL_ENABLE` | Enables the native Follow-Me feature. |
| `FOLL_TYPE` | Selects the Follow-Me target input type; verify the supported values for the firmware. |
| `FOLL_OFS_X`, `FOLL_OFS_Y`, `FOLL_OFS_Z` | Configure the target-relative offset, subject to the firmware's coordinate and sign conventions. |
| `FOLL_ALT_TYPE` | Selects the altitude-reference behavior; verify the available options for the firmware. |

Do not enable or configure native Follow-Me just to run this repository's
vision-based GUIDED controller. It is a separate control path and should
be tested independently.

### 6. Yaw, navigation source, and frame alignment

The script is configured with `USE_BODY_OFFSET_FRAME = False`. In this
configuration, its body-relative horizontal velocity components are
rotated into the local NED frame using the flight controller's yaw
estimate before transmission. Reliable yaw estimation is therefore
important. Calibrate and verify the compass, EKF, and yaw behavior using
the procedure appropriate to the aircraft and navigation setup before
testing movement commands.

The correct setup also depends on the aircraft's navigation source.
GPS/EKF navigation, optical flow, and visual-inertial odometry (VIO)
have different setup and operating requirements. Confirm that the
flight controller has a healthy position estimate suitable for the
selected GUIDED behavior before enabling setpoint transmission.

### 7. Airframe-specific configuration record

Complete this record for each aircraft and firmware build. These details
were not inferred from the Python script and must be confirmed on the
actual airframe.

| Item | Value to record |
|---|---|
| Vehicle type | `[e.g., ArduCopter]` |
| ArduPilot firmware version | `[e.g., Copter 4.5.x / 4.6.x]` |
| Flight-controller hardware | `[board and revision]` |
| Companion link | `[UART number or network/UDP bridge]` |
| Physical serial baud rate, if used | `[115200 / 921600 / other]` |
| MAVLink connection used by script | `udpin:0.0.0.0:14553` (current default) |
| Navigation source | `[GPS/EKF, optical flow, VIO, or other]` |
| GUIDED position estimate verified | `[yes/no; test notes]` |
| RC takeover and failsafes tested | `[yes/no; test notes]` |
| Geofence tested | `[yes/no; test notes]` |

Do not treat the example values in this section as a verified parameter
file for your aircraft. Save the actual Mission Planner parameter file
alongside the test records, but remove sensitive network details before
publishing it.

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
