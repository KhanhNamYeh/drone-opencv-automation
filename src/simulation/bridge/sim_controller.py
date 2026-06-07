"""SimController -- a controller for the production ``src.drone.api.DroneAPI``.

It exposes the method surface ``DroneAPI`` dispatches to (``arm_and_takeoff``,
``land``, ``_hover_locked``, ``_control_drone_locked``,
``apply_centering_velocity``/``apply_centering_stop``, ``servo.run_next_servo``,
``get_planner_body_velocity``, ``check_horizontal_movement_ready`` ...) but maps
each onto the simulator's ``Engine``:

  - body velocity (m/s) -> ``engine.step_move(dy=forward*dt, dx=right*dt)``
    (the engine applies the hidden heading bias, so "go straight" drifts and the
    planner must correct via the camera, exactly like real optical-flow flight),
  - ``servo.run_next_servo()`` -> drop the ball whose dropper is over a ring,
  - telemetry velocity decays to 0 shortly after the last move, so the planner's
    pre-detect "wait until stopped" gate works.

Tunables (``SPEED``, ``CENTER_GAIN``, ``HOVER_CAP``) make the demo watchable;
they do not affect the mission *logic*, only how fast the sim advances.
"""

from __future__ import annotations

import math
import time


class _SimServo:
    def __init__(self, engine):
        self._e = engine

    def run_next_servo(self):
        # Prefer a dropper currently over a ring (scores); else next with a ball.
        i = self._e.dropper_over_target()
        if i is None:
            for k, has in enumerate(self._e.drone.balls):
                if has:
                    i = k
                    break
        if i is None:
            return None
        return self._e.drop(i)


class SimController:
    # Pacing. Keep SPEED = 1.0 so distance-per-tick matches the planner's
    # TIME-based phases (e.g. the 7 s line-follow warmup, POST_CENTERING_HOLD):
    # raising SPEED moves farther per real second and will overshoot those
    # phases. (A 7.5 m line at 0.2 m/s takes ~37 s -- slow but faithful.)
    SPEED = 3.0          # multiplier on commanded body velocity -> engine step
    CENTER_GAIN = 0.6    # maps centering command units -> body velocity
    HOVER_CAP = 1.0      # cap real seconds spent in a single HOVER
    VEL_DECAY = 0.12     # s; reported velocity drops to 0 after this since last move
    MAX_DT = 0.2         # s; clamp per-tick dt

    def __init__(self, engine, speed=None, center_gain=None, hover_cap=None,
                 vel_decay=None, max_dt=None):
        self._e = engine
        self.running = True
        self.position_now = [0.0, 0.0]
        self.servo = _SimServo(engine)
        self.myCopter = None

        # Per-instance overrides from config/drone_params.json (fall back to the
        # class defaults above when a value is None).
        if speed is not None:
            self.SPEED = float(speed)
        if center_gain is not None:
            self.CENTER_GAIN = float(center_gain)
        if hover_cap is not None:
            self.HOVER_CAP = float(hover_cap)
        if vel_decay is not None:
            self.VEL_DECAY = float(vel_decay)
        if max_dt is not None:
            self.MAX_DT = float(max_dt)

        self._last_cmd_t = time.monotonic()
        self._last_vel = (0.0, 0.0)     # (right, forward)
        self._last_move_t = 0.0
        self._last_plain_vel = (0.0, 0.0)  # last executed non-centering velocity

    # --- internal ----------------------------------------------------------
    def _dt(self):
        now = time.monotonic()
        dt = min(self.MAX_DT, max(0.0, now - self._last_cmd_t))
        self._last_cmd_t = now
        return dt

    def _move(self, vx_right, vy_forward, dt):
        # engine.step_move(dy=forward, dx=right); applies hidden bias.
        self._e.step_move(vy_forward * dt * self.SPEED, vx_right * dt * self.SPEED)
        self._last_vel = (vx_right, vy_forward)
        self._last_move_t = time.monotonic()
        d = self._e.drone
        self.position_now = [d.x_m, d.y_m]

    # --- DroneAPI dispatch surface ----------------------------------------
    def arm_and_takeoff(self, altitude=None):
        self.running = True
        return True

    def land(self):
        self._last_vel = (0.0, 0.0)
        self.running = False

    def _hover_locked(self, duration_s):
        self._last_vel = (0.0, 0.0)
        self._last_move_t = 0.0
        try:
            time.sleep(min(self.HOVER_CAP, max(0.0, float(duration_s))))
        except (TypeError, ValueError):
            pass
        return True

    def _control_drone_locked(self, use_yaw_lock=True, vel_x=0.0, vel_y=0.0,
                              target=False, yaw=None, yaw_rate=None, **_):
        if target:
            # Centering handled via apply_centering_* ; bare target=True = hold.
            return True
        vx, vy = float(vel_x), float(vel_y)
        # The planner's TARGET_ACQUIRE "brake against inertia" sends a short
        # reverse burst (opposite + smaller than the preceding forward move) to
        # bleed off momentum. The sim has NO inertia, so executing it would push
        # the drone backward out of the camera's view right after acquiring a
        # ring -> centering then loses it. Treat such a brake as a no-op. Real
        # search / Mission-C reversals (equal/larger magnitude) still run.
        lpx, lpy = self._last_plain_vel
        if (vx * lpx + vy * lpy) < 0 and math.hypot(vx, vy) < math.hypot(lpx, lpy):
            return True
        self._move(vx, vy, self._dt())
        self._last_plain_vel = (vx, vy)
        return True

    def apply_centering_velocity(self, command_x, command_y, clear_history=False):
        dt = self._dt()
        self._move(float(command_x) * self.CENTER_GAIN,
                   float(command_y) * self.CENTER_GAIN, dt)
        return True

    def apply_centering_stop(self, clear_history=True):
        self._last_vel = (0.0, 0.0)
        self._last_move_t = 0.0
        return True

    def get_planner_body_velocity(self):
        if time.monotonic() - self._last_move_t > self.VEL_DECAY:
            return (0.0, 0.0)
        return self._last_vel

    def check_horizontal_movement_ready(self):
        return (True, "ready")

    def log_event(self, *args, **kwargs):
        pass
