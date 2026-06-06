# Hardware — Overview

General block diagram of how the parts communicate. Detailed English
documentation: [markdown/HARDWARE.md](markdown/HARDWARE.md).

```
        ┌──────────────────────────────┐                 ┌──────────────────────────────┐
        │        RASPBERRY PI 5         │                 │      PIXHAWK (ArduPilot)     │
        │      (companion computer)     │                 │   (flight controller)        │
        │                              │   MAVLink over   │                              │
        │  • Pi Camera (CSI)            │   UART serial    │  • EKF sensor fusion          │
        │  • Vision → Mission → Drone   │ ◀──────────────▶ │  • attitude/rate PID          │
        │    (3-layer software)         │  /dev/ttyAMA0    │  • drives ESC → motors        │
        │  • 5× servos via GPIO PWM     │   @ 115200       │                              │
        │  • Flask web UI (Wi-Fi)       │                 │  Sensors (wired to Pixhawk):  │
        │                              │                 │   IMU · compass · optical     │
        │                              │                 │   flow · rangefinder          │
        └──────────────────────────────┘                 └──────────────────────────────┘

   Pi 5 sends  : body-frame velocity setpoints, mode/arm/takeoff/yaw  (SET_POSITION_TARGET_LOCAL_NED)
   Pi 5 reads  : fused velocity, altitude, heading, EKF readiness      (LOCAL_POSITION_NED, DISTANCE_SENSOR,
                                                                        OPTICAL_FLOW, EKF_STATUS_REPORT, attitude)
```

Key split:
- **Pixhawk** = stabilizes the airframe and fuses the sensors (optical flow →
  velocity, rangefinder → altitude, compass → heading) in its EKF.
- **Pi 5** = camera + mission decisions + 5 drop servos; sends velocity commands
  and reads fused telemetry over MAVLink.

See [markdown/HARDWARE.md](markdown/HARDWARE.md) for the full component table,
MAVLink message list, GPIO pin map, and the two-PID-layer explanation.
