# Hardware Architecture

How the physical components are wired and how they talk to each other. This is
the detailed companion to the top-level overview in [../hardware.md](../hardware.md).

Division of responsibility (the key idea): the **Pixhawk** owns low-level
flight — it fuses the sensors and runs the motor stabilization loops — while the
**Raspberry Pi 5** is the companion computer that does vision, mission logic,
and servo actuation. They are joined by a single **MAVLink** serial link.

## System block diagram

```
                    ┌───────────────────────────────────────────┐
                    │              RASPBERRY PI 5                 │
                    │              (companion computer)           │
                    │                                             │
   CSI ribbon  ───▶ │  Pi Camera (Picamera2)  ── BGR frames ──▶   │
   (down-facing)    │      src/vision/camera.py                   │
                    │                                             │
                    │  Vision ─▶ Mission ─▶ Drone (3-layer SW)     │
                    │      (see ARCHITECTURE.md)                   │
                    │                                             │
                    │  GPIO (BCM) PWM 50 Hz ──▶ 5× drop servos     │
                    │      src/hardware/servo.py                   │
                    │                                             │
                    │  Wi-Fi ──▶ Flask/Socket.IO web UI :5000      │
                    └───────────────┬─────────────────────────────┘
                                    │  UART  /dev/ttyAMA0 @ 115200
                                    │  (MAVLink, via DroneKit)
                    ┌───────────────┴─────────────────────────────┐
                    │                 PIXHAWK (ArduPilot)          │
                    │                                             │
                    │  EKF sensor fusion  +  attitude/rate PID  ──▶│──▶ ESC ─▶ Motors
                    │                                             │
                    │   ▲        ▲          ▲           ▲          │
                    │   │ IMU    │ Compass  │ Optical   │ Range-   │
                    │   │(gyro/  │ (heading)│ flow      │ finder   │
                    │   │ accel) │          │(velocity) │ (altitude)│
                    └───┴────────┴──────────┴───────────┴──────────┘
```

## Components

| Component | Connected to | Role |
|-----------|--------------|------|
| Raspberry Pi 5 | — | Companion computer: vision, mission decisions, servo control, web UI |
| Pi Camera (down-facing) | Pi 5 (CSI) | Ground target imaging; read via `Picamera2` ([camera.py](../src/vision/camera.py)) |
| 5× servos | Pi 5 GPIO (BCM) | Payload drops; PWM 50 Hz ([servo.py](../src/hardware/servo.py)) |
| Pixhawk (ArduPilot) | Pi 5 via UART | Flight controller: sensor fusion + motor stabilization |
| IMU (gyro/accel) | Pixhawk | Attitude/rate; feeds the EKF |
| Compass / magnetometer | Pixhawk | Heading source for the EKF/AHRS (critical in GPS-denied flight) |
| Optical flow sensor (down-facing) | Pixhawk | Horizontal velocity source; feeds the EKF |
| Rangefinder (down-facing) | Pixhawk | Primary altitude source |
| ESC + motors | Pixhawk | Driven by the firmware stabilization loop |

> Physical sensor models and power wiring are deployment-specific and not
> encoded in this repo; the table reflects the roles the **software** relies on.

## Communication: Pi 5 ↔ Pixhawk (MAVLink)

The only data link between the two computers is MAVLink over a serial port.
[vehicle.py](../src/drone/vehicle.py) connects with DroneKit to `/dev/ttyAMA0`
at `115200` baud (or a SITL endpoint in `--simulation`).

**Pi 5 → Pixhawk (commands the Pi sends):**
- `SET_POSITION_TARGET_LOCAL_NED` — body-frame velocity setpoints (the centering
  / search / hop commands), via `Vehicle.send_nav_velocity(...)`.
- Mode changes (GUIDED / LOITER / LAND), arm, `simple_takeoff`, yaw commands.

**Pixhawk → Pi 5 (telemetry the Pi reads, in [custom_vehicle.py](../src/drone/custom_vehicle.py)):**

| MAVLink message | Used for |
|-----------------|----------|
| `LOCAL_POSITION_NED` | EKF-fused velocity (vx/vy) → planner body velocity (optical-flow-derived) |
| `OPTICAL_FLOW` / `OPTICAL_FLOW_RAD` | optical-flow quality |
| `DISTANCE_SENSOR` | rangefinder distance → altitude |
| `EKF_STATUS_REPORT` | `predposhorizrel` flag → non-GPS armability readiness |
| attitude (`vehicle.attitude.yaw`) | fused heading (compass+gyro) → yaw-lock |

Important nuance: the Pi never reads raw compass / optical-flow / rangefinder
counts. Those sensors are wired to the **Pixhawk**, which fuses them in its EKF;
the Pi consumes the *fused* results (velocity, altitude, heading, readiness)
over MAVLink.

## Pi 5 GPIO — servos

[servo.py](../src/hardware/servo.py) uses `RPi.GPIO` in BCM mode, five output
pins at 50 Hz PWM, one channel per payload:

| Channel | BCM pin |
|---------|---------|
| Servo 1 | 23 |
| Servo 2 | 24 |
| Servo 3 | 13 |
| Servo 4 | 5  |
| Servo 5 | 6  |

`ServoController.run_next_servo()` fires the next servo and persists progress to
`servo_state.json`. The mission layer never touches GPIO directly — it sends a
`SERVO_DROP` `HighLevelCommand` through `DroneAPI`, which calls the controller's
servo. (Note: the legacy `SERVO_PIN`/`BUZZER_PIN` values in
[hardware/config.py](../src/hardware/config.py) are not used by `servo.py`,
which hard-codes the five pins above.)

## Two PID layers (do not confuse them)

- **Pixhawk firmware PID** (ArduPilot, not in this repo): the attitude/rate loop
  that stabilizes the airframe and drives the ESC/motors.
- **Companion PID** ([pid.py](../src/drone/pid.py)): a ROLL/PITCH/YAW PID on the
  Pi that converts the camera centering error (dx/dy %) into a body-frame
  **velocity** setpoint, which is then sent to the Pixhawk over MAVLink. It does
  **not** tune motors.

## Flight envelope assumptions

GPS-denied / indoor: horizontal hold relies on **optical flow**, altitude on the
**rangefinder**, heading on the **compass** — all fused by the Pixhawk EKF. The
custom armability check ([custom_vehicle.py](../src/drone/custom_vehicle.py))
refuses to arm until rangefinder data is valid and either ALTHOLD/LOITER is
active or the EKF reports relative-horizontal-position readiness.
