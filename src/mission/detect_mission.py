"""Detect mission planner (Mission layer) -- gateway-based.

Three-phase Mission A -> B -> C flow. Talks ONLY to ``VisionAPI`` (target /
line / threshold reports + detector mode) and ``DroneAPI`` (HighLevelCommand +
Telemetry). No dronekit / picamera2 / controller / camera imports -- so the
whole planner is unit-testable on a PC with FakeVisionAPI / FakeDroneAPI.

Behavior is a faithful port of the previous controller-coupled planner:
  - Mission A: line-follow (use_line_guide) OR threshold-circle wait (default).
  - Mission B: simple per-color search+center+servo (centering.json) OR map
    matrix navigation between known stations (map_mission.json, see
    matrix_mission.py).
  - Mission C: backward line-follow return, optional H-pad centering, land once.
Rule: no landing between phases -- failures are logged and skipped; the only
authorised land is at the end of Mission C (or an explicit abort/failsafe).
"""

import math
import time

from src.mission.config import (
    CENTER_HOLD_LOST_RECOVERY_S,
    CENTER_HOLD_MAX_ATTEMPT_S,
    CENTERING_PREDETECT_MAX_WAIT_S,
    CENTERING_PREDETECT_SPEED_M_S,
    CENTERING_STOP_SPEED_M_S,
    CENTERING_STOP_MAX_WAIT_S,
    H_LAND_CENTERING_TIMEOUT_S,
    H_LAND_LAND_TRIGGER_PERCENT,
    LINE_END_RECENTER_RATIO,
    LINE_FOLLOW_BETA,
    LINE_FOLLOW_FAR_BOOST,
    LINE_FOLLOW_FAR_THRESHOLD_PERCENT,
    LINE_FOLLOW_WARMUP_S,
    LINE_UPPER_REGION_RATIO,
    LINE_VANISH_CONSECUTIVE_FRAMES,
    MISSION_A_RETURN_MAX_DISTANCE_M,
    MISSION_A_STABILIZE_MAX_WAIT_S,
    MISSION_B_F1_NO_MOVEMENT_TIMEOUT_S,
    MISSION_B_LINE_MAP_FIRST_SEARCH_DISTANCE_M,
    MISSION_C_BACKWARD_SPEED_M_S,
    MISSION_C_LINE_VANISH_FRAMES,
    MISSION_C_SEARCH_DISTANCE_M,
    NO_MEASURED_MOVEMENT_TIMEOUT_S,
    POST_CENTERING_HOLD_S,
    SEARCH_FORWARD_SPEED_M_S,
    SEARCH_SEGMENT_DISTANCE_M,
    STRATEGY2_TICK_S,
    TARGET_ACQUIRE_BRAKE_GAIN,
    TARGET_ACQUIRE_BRAKE_MIN_SPEED_M_S,
    TARGET_ACQUIRE_BRAKE_S,
    TARGET_ACQUIRE_BRAKE_TICK_S,
    TARGET_ACQUIRE_SETTLE_S,
    load_centering_threshold_percent,
    load_land_trigger_percent,
    load_map_mission_config,
    load_mission_circle,
    load_servo_drop_hover_s,
    normalize_mission_circle,
)
from src.mission import centering
from src.mission import matrix_mission
from src.mission.high_level_command import hover, land, move_body_velocity, servo_drop
from src.vision.api import TargetState


def line_follow_vel_x(dx_percent):
    """Lateral velocity command for the line-follow stages (Mission A, C).

    Faithful port of the old ``_line_follow_vel_x``: base ``BETA * dx`` with a
    linear far-zone boost above ``LINE_FOLLOW_FAR_THRESHOLD_PERCENT``.
    """
    dx = float(dx_percent)
    abs_dx = abs(dx)
    if abs_dx <= LINE_FOLLOW_FAR_THRESHOLD_PERCENT:
        scale = 1.0
    else:
        span = max(1e-6, 100.0 - LINE_FOLLOW_FAR_THRESHOLD_PERCENT)
        t = min(1.0, (abs_dx - LINE_FOLLOW_FAR_THRESHOLD_PERCENT) / span)
        scale = 1.0 + (LINE_FOLLOW_FAR_BOOST - 1.0) * t
    return float(LINE_FOLLOW_BETA) * scale * dx


class DetectMissionPlanner:
    """Sequential multi-color / map centering planner (gateway-based)."""

    def __init__(self, vision, drone, logger=None, mission_circle=None,
                 servo_drop_hover_s=None, use_line_guide=False,
                 land_trigger_percent=None, map_mode=False, map_config=None,
                 centroid_dis=None):
        self.vision = vision
        self.drone = drone
        self.logger = logger

        self.map_mode = bool(map_mode)
        if self.map_mode:
            self.map_config = map_config if map_config is not None else load_map_mission_config()
        else:
            self.map_config = None

        if mission_circle is None:
            if self.map_mode:
                mission_circle = self.map_config["mission_circle"]
            else:
                mission_circle = load_mission_circle()
        self.mission_circle = normalize_mission_circle(mission_circle)

        if land_trigger_percent is None:
            land_trigger_percent = load_land_trigger_percent()
        self.land_trigger_percent = dict(land_trigger_percent)

        self.use_line_guide = bool(use_line_guide)

        if servo_drop_hover_s is None:
            servo_drop_hover_s = load_servo_drop_hover_s()
        self.servo_drop_hover_s = float(servo_drop_hover_s)
        self.servo_drops_completed = 0

        if centroid_dis is None:
            centroid_dis = load_centering_threshold_percent()
        self._centroid_dis = centroid_dis

        # Mission-owned position estimate (replaces controller.position_now).
        self.position_now = [0.0, 0.0]

        # No-movement watchdog state.
        self._motion_last_time = None
        self._motion_last_progress = None
        self._motion_timeout = float(NO_MEASURED_MOVEMENT_TIMEOUT_S)

        self._action = ""

    # ==================================================================
    # Gateway helpers (the ONLY way this planner touches drone / vision)
    # ==================================================================
    def _running(self):
        return self.drone.is_running()

    def _telem(self):
        return self.drone.get_telemetry()

    def _has_frame(self):
        return self.vision.has_frame()

    def _log(self, event_type, message="", severity="INFO", data=None, snapshot=False):
        self.drone.log(event_type, message=message, severity=severity,
                       data=data, snapshot=snapshot)

    def _set_action(self, action):
        if action != self._action:
            self._action = action
            self._log("action", str(action), data={"action": action})

    def _require_horizontal_ready(self):
        telem = self._telem()
        if not telem.ready_for_horizontal:
            self._log(
                "horizontal_not_ready",
                f"Horizontal movement denied: {telem.readiness_reason}",
                severity="WARN",
                data={"reason": telem.readiness_reason},
                snapshot=True,
            )
            return False
        return True

    def _move(self, vel_x, vel_y):
        """Plain body-velocity command. Returns False on reject (mirrors the
        old ``controller._control_drone_locked(...) is False``)."""
        return self.drone.command(move_body_velocity(float(vel_x), float(vel_y)))

    def _hover(self, duration_s):
        return self.drone.command(hover(float(duration_s)))

    def _land(self):
        return self.drone.command(land())

    def _servo_drop(self):
        return self.drone.command(servo_drop())

    def _centering_velocity(self, command_x, command_y):
        return self.drone.command(
            move_body_velocity(command_x, command_y, target_centering=True)
        )

    def _centering_stop(self, clear_history=True):
        return self.drone.command(
            move_body_velocity(0.0, 0.0, target_centering=True, clear_history=clear_history)
        )

    # --- motion integration + no-movement watchdog (telemetry-driven) -----
    def _reset_motion(self, timeout_s=None):
        now = time.time()
        self._motion_last_time = now
        self._motion_last_progress = now
        self._motion_timeout = float(NO_MEASURED_MOVEMENT_TIMEOUT_S if timeout_s is None else timeout_s)

    def _integrate_after_command(self, commanded_vel_x, commanded_vel_y,
                                 min_directional_speed_m_s=0.03):
        """Integrate measured velocity into ``position_now``; enforce the
        no-movement watchdog. Returns (progressed, timeout_reason).

        Faithful port of MeasuredMotionTracker.integrate_after_command +
        DroneController.integrate_measured_motion, but reads velocity from
        Telemetry instead of the controller.
        """
        now = time.time()
        if self._motion_last_time is None:
            self._reset_motion()
            now = self._motion_last_time
        elapsed = max(0.0, now - self._motion_last_time)
        self._motion_last_time = now

        progressed = False
        telem = self._telem()
        vb = telem.velocity_body
        try:
            mx = float(vb[0])
            my = float(vb[1])
            cx = float(commanded_vel_x)
            cy = float(commanded_vel_y)
        except (TypeError, ValueError, IndexError):
            mx = my = cx = cy = float("nan")

        if all(math.isfinite(v) for v in (mx, my, cx, cy)):
            command_norm = math.hypot(cx, cy)
            if command_norm > 1e-6:
                directional_speed = (mx * cx + my * cy) / command_norm
                if directional_speed > float(min_directional_speed_m_s):
                    if not isinstance(self.position_now, list):
                        self.position_now = [float(self.position_now[0]), float(self.position_now[1])]
                    self.position_now[0] += mx * elapsed
                    self.position_now[1] += my * elapsed
                    progressed = True

        if progressed:
            self._motion_last_progress = now
            return (True, None)

        if self._motion_last_progress is None:
            self._motion_last_progress = now
        if now - self._motion_last_progress >= self._motion_timeout:
            return (False, f"no measured movement for {self._motion_timeout:.1f}s while command active")
        return (False, None)

    # --- velocity gates ----------------------------------------------------
    def _predetect_velocity_ready(self, speed_threshold_m_s=CENTERING_PREDETECT_SPEED_M_S,
                                  max_wait_s=CENTERING_PREDETECT_MAX_WAIT_S,
                                  poll_interval_s=0.05):
        deadline = time.time() + max(0.0, float(max_wait_s))
        while time.time() < deadline:
            speed = self._telem().velocity_speed_m_s
            if speed is None or speed < float(speed_threshold_m_s):
                return True
            time.sleep(poll_interval_s)
        return False

    def _wait_until_stopped(self, speed_threshold_m_s=CENTERING_STOP_SPEED_M_S,
                            max_wait_s=CENTERING_STOP_MAX_WAIT_S, poll_interval_s=0.05):
        deadline = time.time() + max(0.0, float(max_wait_s))
        while time.time() < deadline:
            speed = self._telem().velocity_speed_m_s
            if speed is not None and speed < float(speed_threshold_m_s):
                return True
            time.sleep(poll_interval_s)
        return False

    # --- target-acquire (brake + settle) ----------------------------------
    def _brake_against_inertia(self, brake_velocity, brake_s=TARGET_ACQUIRE_BRAKE_S,
                               brake_gain=TARGET_ACQUIRE_BRAKE_GAIN,
                               tick_s=TARGET_ACQUIRE_BRAKE_TICK_S,
                               min_speed_m_s=TARGET_ACQUIRE_BRAKE_MIN_SPEED_M_S):
        if brake_velocity is None or brake_s is None or brake_s <= 0:
            return False
        try:
            vx = float(brake_velocity[0])
            vy = float(brake_velocity[1])
        except (TypeError, ValueError, IndexError):
            return False
        if not (math.isfinite(vx) and math.isfinite(vy)):
            return False
        if math.hypot(vx, vy) < float(min_speed_m_s):
            return False
        gain = max(0.0, float(brake_gain))
        brake_vx = -gain * vx
        brake_vy = -gain * vy
        tick = max(0.01, float(tick_s))
        deadline = time.time() + float(brake_s)
        while time.time() < deadline:
            self._move(brake_vx, brake_vy)
            time.sleep(tick)
        return True

    def _stop_for_target_acquire(self, settle_s=TARGET_ACQUIRE_SETTLE_S, brake_velocity=None,
                                 brake_s=TARGET_ACQUIRE_BRAKE_S):
        self._centering_stop(clear_history=True)
        self._brake_against_inertia(brake_velocity, brake_s=brake_s)
        self._centering_stop(clear_history=True)
        if settle_s and settle_s > 0:
            self._hover(float(settle_s))

    # --- vision report readers --------------------------------------------
    def _target_offsets(self):
        r = self.vision.get_target_report()
        return (r.dx_percent, r.dy_percent, bool(r.was_tracked))

    def _has_target_color(self, color):
        r = self.vision.get_target_report()
        return r.state == TargetState.TRACKING and r.color == color

    # ==================================================================
    # Top-level run: Mission A -> B -> C
    # ==================================================================
    def run(self, scale=1.0):
        self.position_now = [0.0, 0.0]

        print(
            f"[DETECT] Start | scale={scale} | sequence={self.mission_circle} "
            f"| use_line_guide={self.use_line_guide} | map_mode={self.map_mode}"
        )
        self._log(
            "planner_start",
            "Detect mission planner started",
            data={
                "scale": scale,
                "mission_circle": list(self.mission_circle),
                "use_line_guide": self.use_line_guide,
                "map_mode": self.map_mode,
            },
        )
        self._set_action("detect: mission start")

        try:
            self._hover_after_takeoff()

            if not self._run_mission_a(scale):
                self._log(
                    "mission_a_failed_continue",
                    "Mission A did not complete; continuing into Mission B (no land)",
                    severity="WARN",
                    snapshot=True,
                )
                self._set_action("mission A failed -> continue")

            if self.map_mode:
                matrix_mission.run_mission_b_map(self)
                if self._running():
                    self._run_mission_c()
                else:
                    self._log(
                        "user_land_preempted",
                        "User-initiated landing detected before Mission C; skipping C",
                        severity="WARN",
                        snapshot=True,
                    )
                return

            for index, color in enumerate(self.mission_circle):
                if not self._running():
                    break

                position = "first" if index == 0 else "next"
                print(f"[DETECT] Searching {color.upper()} ({index + 1}/{len(self.mission_circle)})")
                self._log(
                    "detect_color_start",
                    f"Searching {color}",
                    data={"color": color, "index": index,
                          "count": len(self.mission_circle), "position": position},
                    snapshot=True,
                )

                centered = self._run_single_color_cycle(color, scale)
                if not centered:
                    print(f"[DETECT] {color.upper()} cycle failed -> skip color")
                    self._log(
                        "detect_color_failed_skip",
                        f"{color} cycle did not converge; skipping color (no land)",
                        severity="WARN",
                        data={"color": color, "index": index},
                        snapshot=True,
                    )
                    self._set_action(f"detect: {color} failed -> skip")
                    if self._running():
                        try:
                            self._hover(1.0)
                        except Exception:
                            pass
                    continue

                print(f"[DETECT] {color.upper()} centered")
                self._log(
                    "detect_color_complete",
                    f"{color} centered",
                    data={"color": color, "index": index},
                    snapshot=True,
                )

                # Centering success IS the drop trigger (one drop per color).
                self._set_action(f"detect: servo drop {color}")
                self._centering_stop(clear_history=True)
                if self.servo_drop_hover_s > 0:
                    self._hover(self.servo_drop_hover_s)
                self.servo_drops_completed += 1
                drop_number = self.servo_drops_completed
                self._log(
                    "servo_drop_requested",
                    f"Detect servo drop {drop_number} requested for {color}",
                    data={"color": color, "index": index, "drop_number": drop_number},
                    snapshot=True,
                )
                self._servo_drop()
                print(f"[DETECT DROP] {drop_number}/{len(self.mission_circle)} ({color})")
                self._log(
                    "servo_drop_complete",
                    f"Detect servo drop {drop_number} complete",
                    data={"color": color, "index": index, "drop_number": drop_number,
                          "total_targets": len(self.mission_circle)},
                    snapshot=True,
                )

            if self._running():
                self._run_mission_c()
            else:
                self._log(
                    "user_land_preempted",
                    "User-initiated landing detected before Mission C; skipping C",
                    severity="WARN",
                    snapshot=True,
                )

        except Exception as e:
            print(f"[ERROR] Detect planner loop: {e}")
            self._log(
                "planner_exception",
                "Detect planner raised an exception",
                severity="ERROR",
                data={"error": str(e)},
                snapshot=True,
            )
            if self._running():
                self._set_action("landing: detect planner error")
                self._land()
            else:
                self._log(
                    "planner_exception_user_land",
                    "Exception during user-initiated landing; not double-calling land()",
                    severity="WARN",
                    snapshot=True,
                )

    # ==================================================================
    # Per-color cycle (simple Mission B): SEARCH_FORWARD -> ACQUIRE -> CENTER
    # ==================================================================
    def _run_single_color_cycle(self, color, scale):
        try:
            self.vision.set_target_color(color)
        except Exception:
            pass

        if not self._require_horizontal_ready():
            return False

        self._reset_motion()
        last_command_velocity = (0.0, 0.0)

        segment_start_y = float(self.position_now[1])
        segment_target_y = segment_start_y + SEARCH_SEGMENT_DISTANCE_M * float(scale)
        search_forward_speed = SEARCH_FORWARD_SPEED_M_S

        # ---------------- SEARCH_FORWARD ----------------
        self._set_action(f"detect: search {color}")
        while self._running():
            if not self._has_frame():
                time.sleep(0.1)
                continue

            if self._has_target_color(color):
                print(f"[DETECT] {color.upper()} circle found -> TARGET_ACQUIRE")
                self._log("target_acquired", f"{color} circle found",
                          data={"color": color}, snapshot=True)
                break

            if self.position_now[1] >= segment_target_y:
                self._log(
                    "search_exhausted",
                    f"Search segment finished without {color}",
                    severity="WARN",
                    data={"color": color, "segment_start_y": segment_start_y,
                          "segment_target_y": segment_target_y},
                    snapshot=True,
                )
                return False

            remaining = max(0.0, segment_target_y - self.position_now[1])
            self._set_action(f"detect: search {color} ({remaining:.1f}m)")

            if not self._require_horizontal_ready():
                return False

            if self._move(0.0, search_forward_speed) is False:
                self._log("search_command_rejected",
                          f"{color} search command rejected; skipping color (no land)",
                          severity="WARN", data={"color": color}, snapshot=True)
                return False
            last_command_velocity = (0.0, float(search_forward_speed))

            _, timeout_reason = self._integrate_after_command(0.0, search_forward_speed)
            if timeout_reason is not None:
                self._log("search_motion_timeout",
                          f"{color} search motion timeout ({timeout_reason}); skipping color (no land)",
                          severity="WARN", data={"color": color, "reason": timeout_reason},
                          snapshot=True)
                return False

            time.sleep(0.1)

        # ---------------- TARGET_ACQUIRE ----------------
        self._set_action(f"detect: target acquire {color}")
        self._stop_for_target_acquire(settle_s=TARGET_ACQUIRE_SETTLE_S,
                                      brake_velocity=last_command_velocity)

        # ---------------- CENTERING ----------------
        return self._center_on_current_color(color)

    # ==================================================================
    # Centering inner loop (shared by simple + map). Streaming strategy 2.
    # ==================================================================
    def _center_on_current_color(self, color):
        threshold_percent = centering.center_threshold_percent(self._centroid_dis)
        land_trigger = float(self.land_trigger_percent[color])

        centering_start_time = time.time()
        lost_recovery_start_time = None
        centering_state = {"iter": 0, "consecutive_centered": 0, "tick_count": 0}
        self._set_action(f"detect: centering {color}")

        while self._running():
            if not self._has_frame():
                time.sleep(0.1)
                continue

            now = time.time()
            if now - centering_start_time > CENTER_HOLD_MAX_ATTEMPT_S:
                self._log("centering_failed", f"{color} centering timeout",
                          severity="WARN", data={"reason": "TIMEOUT", "color": color},
                          snapshot=True)
                self._centering_stop(clear_history=True)
                return False

            if not self._predetect_velocity_ready():
                time.sleep(0.05)
                continue

            dx, dy, was_tracked = self._target_offsets()
            if dx is None or dy is None:
                if lost_recovery_start_time is None:
                    lost_recovery_start_time = now
                self._centering_stop(clear_history=True)
                if now - lost_recovery_start_time > CENTER_HOLD_LOST_RECOVERY_S:
                    self._log("centering_failed", f"{color} lost target",
                              severity="WARN", data={"reason": "LOST TARGET", "color": color},
                              snapshot=True)
                    return False
                time.sleep(0.05)
                continue

            raw_x_percent = float(dx)
            raw_y_percent = float(dy)

            # FRESH edge frames pass through to streaming (it pulls them back);
            # tracked edge frames are stale -> recover/abort.
            if centering.is_edge_target(raw_x_percent, raw_y_percent) and was_tracked:
                if lost_recovery_start_time is None:
                    lost_recovery_start_time = now
                self._centering_stop(clear_history=True)
                if now - lost_recovery_start_time > CENTER_HOLD_LOST_RECOVERY_S:
                    self._log("centering_failed", f"{color} edge target",
                              severity="WARN", data={"reason": "EDGE TARGET", "color": color},
                              snapshot=True)
                    return False
                time.sleep(0.05)
                continue

            lost_recovery_start_time = None
            centering_state["iter"] += 1
            try:
                self.vision.log_centering_iteration(
                    extra={"phase": "centering_iter", "iter": centering_state["iter"],
                           "color": color, "mission": "detect"}
                )
            except Exception:
                pass

            decision = centering.streaming_step(
                raw_x_percent, raw_y_percent, was_tracked,
                threshold_percent, centering_state, land_trigger_percent=land_trigger,
            )
            action = decision["action"]

            if action == centering.ACT_LAND:
                self._log("centering_complete", f"Centered on {color} within {land_trigger}%",
                          data={"color": color, "dx_percent": round(raw_x_percent, 3),
                                "dy_percent": round(raw_y_percent, 3),
                                "land_trigger_percent": land_trigger},
                          snapshot=True)
                self._centering_stop(clear_history=True)
                return True

            if action == centering.ACT_ABORT_LAND:
                self._log("centering_failed", f"{color} strategy budget exhausted",
                          severity="WARN",
                          data={"reason": "STRATEGY_BUDGET_EXHAUSTED", "color": color},
                          snapshot=True)
                return False

            if action == centering.ACT_HOLD:
                self._centering_stop(clear_history=True)
                time.sleep(STRATEGY2_TICK_S)
            elif action == centering.ACT_CORRECT:
                cx, cy = decision["command"]
                self._centering_velocity(cx, cy)
                time.sleep(STRATEGY2_TICK_S)

            time.sleep(0.1)

        return False

    # ==================================================================
    # Mission A
    # ==================================================================
    def _hover_after_takeoff(self):
        self._set_action("detect: takeoff wait")
        self._log("planner_stage", "Detect planner takeoff wait",
                  data={"stage": "TAKEOFF_WAIT"}, snapshot=True)
        self._hover(2.0)

    def _run_mission_a(self, scale):
        if self.use_line_guide:
            return self._mission_a_line_follow(scale)
        return self._mission_a_threshold_circle_wait(scale)

    def _mission_a_line_follow(self, scale):
        first_color = self.mission_circle[0] if self.mission_circle else None

        try:
            self.vision.set_detection_mode("line")
        except Exception as exc:
            print(f"[DETECT][A-line] set_detection_mode failed: {exc}")
        if first_color is not None:
            try:
                self.vision.set_target_color(first_color)
            except Exception as exc:
                print(f"[DETECT][A-line] set_target_color({first_color}) failed: {exc}")

        self._set_action("mission A: line follow")
        self._log("planner_stage", "Mission A line follow start",
                  data={"stage": "MISSION_A_LINE_FOLLOW", "first_color": first_color},
                  snapshot=True)

        if not self._require_horizontal_ready():
            try:
                self.vision.set_line_parallel_color_detect(False)
                self.vision.set_detection_mode("circle")
            except Exception as exc:
                print(f"[DETECT][A-line] restore detection mode failed: {exc}")
            return True

        self._reset_motion()
        forward_speed = SEARCH_FORWARD_SPEED_M_S
        vanish_count = 0
        line_ended = False
        line_rep0 = self.vision.get_line_report()
        frame_height = int(line_rep0.frame_height or 0)
        upper_region_limit = frame_height * float(LINE_UPPER_REGION_RATIO)
        warmup_until = time.time() + float(LINE_FOLLOW_WARMUP_S)

        try:
            while self._running():
                if not self._has_frame():
                    time.sleep(0.1)
                    continue

                now = time.time()
                in_warmup = now < warmup_until

                self.vision.set_line_parallel_color_detect(
                    (not in_warmup) and first_color is not None and not self.map_mode
                )

                if (not in_warmup and not self.map_mode and first_color is not None
                        and self._has_target_color(first_color)):
                    r = self.vision.get_target_report()
                    self._log("mission_a_first_color_detected",
                              f"Mission A: first color {first_color} circle detected; handing off to Mission B",
                              data={"color": first_color, "dx": r.dx_percent, "dy": r.dy_percent},
                              snapshot=True)
                    break

                line_rep = self.vision.get_line_report()
                dx = line_rep.dx_percent
                mid_y = line_rep.mid_y_px

                if (not in_warmup and mid_y is not None and frame_height > 0
                        and mid_y > upper_region_limit):
                    vanish_count += 1
                    if vanish_count >= LINE_VANISH_CONSECUTIVE_FRAMES:
                        self._log("planner_stage",
                                  "Mission A line vanished from upper region (no first color seen)",
                                  data={"mid_y_px": mid_y, "upper_region_limit_px": upper_region_limit,
                                        "consecutive_frames": vanish_count},
                                  snapshot=True)
                        line_ended = True
                        break
                else:
                    vanish_count = 0

                vel_x = 0.0 if in_warmup else (line_follow_vel_x(dx) if dx is not None else 0.0)

                if not self._require_horizontal_ready():
                    self._log("mission_a_exit_no_land",
                              "Mission A line follow: horizontal not ready; exiting (no land)",
                              severity="WARN", snapshot=True)
                    break

                if self._move(vel_x, forward_speed) is False:
                    self._log("mission_a_exit_no_land",
                              "Mission A line follow command rejected; exiting (no land)",
                              severity="WARN", snapshot=True)
                    break

                _, timeout_reason = self._integrate_after_command(vel_x, forward_speed)
                if timeout_reason is not None:
                    self._log("mission_a_exit_no_land",
                              f"Mission A line follow motion timeout ({timeout_reason}); exiting (no land)",
                              severity="WARN", data={"reason": timeout_reason}, snapshot=True)
                    break

                time.sleep(0.1)

            if self.map_mode and line_ended and self._running():
                self._return_to_line_end_and_stabilize(first_color)
        finally:
            try:
                self.vision.set_line_parallel_color_detect(False)
            except Exception:
                pass
            try:
                self.vision.set_detection_mode("circle")
            except Exception as exc:
                print(f"[DETECT][A-line] restore detection mode failed: {exc}")

        return True

    def _return_to_line_end_and_stabilize(self, first_color):
        if not self._require_horizontal_ready():
            return

        line_rep0 = self.vision.get_line_report()
        frame_height = int(line_rep0.frame_height or 0)
        recenter_limit = frame_height * float(LINE_END_RECENTER_RATIO)
        backward_speed = -float(SEARCH_FORWARD_SPEED_M_S)

        self._reset_motion()
        start_y = float(self.position_now[1])

        self._set_action("mission A: return to line end")
        self._log("mission_a_return_to_line_end",
                  "Mission A: line ended; reversing to line endpoint before Mission B",
                  data={"recenter_limit_px": recenter_limit}, snapshot=True)

        while self._running():
            if not self._has_frame():
                time.sleep(0.1)
                continue

            line_rep = self.vision.get_line_report()
            dx = line_rep.dx_percent
            mid_y = line_rep.mid_y_px

            if mid_y is not None and frame_height > 0 and mid_y <= recenter_limit:
                self._log("mission_a_line_end_reached", "Mission A: line endpoint re-centered",
                          data={"mid_y_px": mid_y, "recenter_limit_px": recenter_limit},
                          snapshot=True)
                break

            traveled = abs(float(self.position_now[1]) - start_y)
            if traveled >= float(MISSION_A_RETURN_MAX_DISTANCE_M):
                self._log("mission_a_return_distance_cap",
                          f"Mission A: reverse distance cap {MISSION_A_RETURN_MAX_DISTANCE_M}m reached",
                          severity="WARN", data={"traveled_m": round(traveled, 3)}, snapshot=True)
                break

            if not self._require_horizontal_ready():
                break

            vel_x = line_follow_vel_x(dx) if dx is not None else 0.0
            if self._move(vel_x, backward_speed) is False:
                break

            _, timeout_reason = self._integrate_after_command(vel_x, backward_speed)
            if timeout_reason is not None:
                self._log("mission_a_return_motion_timeout",
                          f"Mission A: return-to-end motion timeout ({timeout_reason})",
                          severity="WARN", data={"reason": timeout_reason}, snapshot=True)
                break

            time.sleep(0.1)

        # STABILIZE
        self._set_action("mission A: stabilize before Mission B")
        self._centering_stop(clear_history=True)
        stabilize_deadline = time.time() + float(MISSION_A_STABILIZE_MAX_WAIT_S)
        stopped = False
        while self._running() and time.time() < stabilize_deadline:
            if self._wait_until_stopped(speed_threshold_m_s=CENTERING_STOP_SPEED_M_S):
                stopped = True
                break
            self._centering_stop(clear_history=True)
        self._log("mission_a_stabilized" if stopped else "mission_a_stabilize_timeout",
                  (f"Mission A: stabilized below {CENTERING_STOP_SPEED_M_S} m/s" if stopped
                   else f"Mission A: stabilize wait capped at {MISSION_A_STABILIZE_MAX_WAIT_S}s"),
                  severity="INFO" if stopped else "WARN", snapshot=True)

        # Switch to circle + masked stream so Mission B picks up.
        try:
            self.vision.set_line_parallel_color_detect(False)
            self.vision.set_detection_mode("circle")
            self.vision.set_web_stream_mode("masked")
            if first_color is not None:
                self.vision.set_target_color(first_color)
        except Exception as exc:
            print(f"[DETECT][A-line] switch to circle/masked failed: {exc}")

    def _mission_a_threshold_circle_wait(self, scale):
        if not self.mission_circle:
            self._log("planner_complete", "Mission A skipped: mission_circle is empty",
                      severity="WARN", snapshot=True)
            return False

        first_color = self.mission_circle[0]

        try:
            self.vision.set_detection_mode("threshold")
        except Exception as exc:
            print(f"[DETECT][A-threshold] set_detection_mode failed: {exc}")

        self._set_action("mission A: threshold wait")
        self._log("planner_stage", "Mission A threshold-wait start (no color detect)",
                  data={"stage": "MISSION_A_THRESHOLD_WAIT", "next_color": first_color},
                  snapshot=True)

        def _restore_circle():
            try:
                self.vision.set_detection_mode("circle")
            except Exception as exc:
                print(f"[DETECT][A-threshold] restore detection mode failed: {exc}")
            try:
                self.vision.set_target_color(first_color)
            except Exception as exc:
                print(f"[DETECT][A-threshold] set_target_color({first_color}) failed: {exc}")

        if not self._require_horizontal_ready():
            _restore_circle()
            return True

        self._reset_motion()
        forward_speed = SEARCH_FORWARD_SPEED_M_S
        segment_start_y = float(self.position_now[1])
        segment_target_y = segment_start_y + SEARCH_SEGMENT_DISTANCE_M * float(scale)

        try:
            while self._running():
                if not self._has_frame():
                    time.sleep(0.1)
                    continue

                threshold_rep = self.vision.get_threshold_report()
                if threshold_rep.found:
                    self._log("target_acquired",
                              "Mission A threshold-wait: circle detected -> Mission B",
                              data={"stage": "MISSION_A_THRESHOLD_WAIT", "next_color": first_color,
                                    "threshold_circle": list(threshold_rep.circle) if threshold_rep.circle else None},
                              snapshot=True)
                    return True

                if self.position_now[1] >= segment_target_y:
                    self._log("mission_a_exit_no_land",
                              "Mission A threshold-wait exhausted without circle; entering Mission B (no land)",
                              severity="WARN",
                              data={"segment_start_y": segment_start_y, "segment_target_y": segment_target_y},
                              snapshot=True)
                    return True

                if not self._require_horizontal_ready():
                    self._log("mission_a_exit_no_land",
                              "Mission A threshold-wait: horizontal not ready; exiting (no land)",
                              severity="WARN", snapshot=True)
                    return True

                if self._move(0.0, forward_speed) is False:
                    self._log("mission_a_exit_no_land",
                              "Mission A threshold-wait command rejected; exiting (no land)",
                              severity="WARN", snapshot=True)
                    return True

                _, timeout_reason = self._integrate_after_command(0.0, forward_speed)
                if timeout_reason is not None:
                    self._log("mission_a_exit_no_land",
                              f"Mission A threshold-wait motion timeout ({timeout_reason}); exiting (no land)",
                              severity="WARN", data={"reason": timeout_reason}, snapshot=True)
                    return True

                time.sleep(0.1)
        finally:
            _restore_circle()

        return True

    def _final_hover_and_land(self):
        if POST_CENTERING_HOLD_S > 0:
            print(f"[DETECT] Mission complete -> hold {POST_CENTERING_HOLD_S:.1f}s -> LAND")
            self._log("planner_stage",
                      f"Detect mission complete; holding {POST_CENTERING_HOLD_S:.1f}s before landing",
                      data={"stage": "POST_HOLD", "hold_s": POST_CENTERING_HOLD_S}, snapshot=True)
            self._set_action("detect: hold over last target")
            self._centering_stop(clear_history=True)
            self._hover(float(POST_CENTERING_HOLD_S))

        self._log("planner_complete", "Detect planner completed; landing", snapshot=True)
        self._set_action("landing")
        self._land()

    # ==================================================================
    # Mission C (backward line-follow -> optional H-pad -> land once)
    # ==================================================================
    def _run_mission_c(self):
        if not self._running():
            self._log("mission_c_skipped_user_land",
                      "Mission C skipped: user-initiated landing in progress",
                      severity="WARN", snapshot=True)
            return

        if POST_CENTERING_HOLD_S > 0:
            self._set_action("mission C: hold before backward")
            self._centering_stop(clear_history=True)
            self._hover(float(POST_CENTERING_HOLD_S))

        try:
            self.vision.set_detection_mode("line")
        except Exception as exc:
            print(f"[DETECT][C] set_detection_mode failed: {exc}")

        self._log("planner_stage", "Mission C start: backward search for line",
                  data={"stage": "MISSION_C_BACKWARD_SEARCH"}, snapshot=True)

        abort_reason = None
        if not self._require_horizontal_ready():
            abort_reason = "horizontal_not_ready_pre_backward"

        self._reset_motion()
        backward_speed = -float(MISSION_C_BACKWARD_SPEED_M_S)
        segment_start_y = float(self.position_now[1])
        segment_target_y = segment_start_y - float(MISSION_C_SEARCH_DISTANCE_M)

        # 2. BACKWARD_SEARCH
        line_detected = False
        if abort_reason is None:
            self._set_action("mission C: backward search")
            while self._running():
                if not self._has_frame():
                    time.sleep(0.1)
                    continue

                dx = self.vision.get_line_report().dx_percent
                if dx is not None:
                    line_detected = True
                    self._log("planner_stage", "Mission C: line detected, entering follow",
                              data={"stage": "MISSION_C_LINE_FOLLOW", "dx_percent": float(dx)},
                              snapshot=True)
                    break

                if self.position_now[1] <= segment_target_y:
                    self._log("mission_c_backward_exhausted",
                              "Mission C: backward search exhausted without line; landing at end of C",
                              severity="WARN",
                              data={"segment_start_y": segment_start_y, "segment_target_y": segment_target_y},
                              snapshot=True)
                    abort_reason = "backward_exhausted"
                    break

                if not self._require_horizontal_ready():
                    abort_reason = "horizontal_not_ready_mid_backward"
                    break

                if self._move(0.0, backward_speed) is False:
                    self._log("mission_c_backward_command_rejected",
                              "Mission C backward command rejected; landing at end of C",
                              severity="WARN", snapshot=True)
                    abort_reason = "backward_command_rejected"
                    break

                _, timeout_reason = self._integrate_after_command(0.0, backward_speed)
                if timeout_reason is not None:
                    self._log("mission_c_backward_motion_timeout",
                              f"Mission C backward motion timeout ({timeout_reason}); landing at end of C",
                              severity="WARN", data={"reason": timeout_reason}, snapshot=True)
                    abort_reason = "backward_motion_timeout"
                    break

                time.sleep(0.1)

        h_pad_enabled = bool(self.map_mode and self.use_line_guide)
        h_pad_visible_at_vanish = False

        # 3. LINE_FOLLOW + EXIT
        if line_detected and abort_reason is None:
            self._set_action("mission C: line follow (backward)")
            vanish_count = 0
            while self._running():
                if not self._has_frame():
                    time.sleep(0.1)
                    continue

                dx = self.vision.get_line_report().dx_percent
                h_visible_now = bool(h_pad_enabled and self.vision.get_threshold_report().found)

                if dx is None:
                    vanish_count += 1
                    if vanish_count >= MISSION_C_LINE_VANISH_FRAMES:
                        h_pad_visible_at_vanish = h_visible_now
                        self._log("planner_stage", "Mission C: line ended",
                                  data={"vanish_frames": vanish_count, "h_pad_enabled": h_pad_enabled,
                                        "h_pad_visible_at_vanish": h_pad_visible_at_vanish},
                                  snapshot=True)
                        break
                    vel_x = 0.0
                else:
                    vanish_count = 0
                    vel_x = line_follow_vel_x(dx)

                if h_visible_now:
                    h_pad_visible_at_vanish = True
                    self._log("mission_c_h_pad_seen_during_follow",
                              "Mission C: H pad detected mid line-follow; switching to H centering",
                              data={"line_dx_percent": dx, "vanish_count": vanish_count}, snapshot=True)
                    break

                if not self._require_horizontal_ready():
                    abort_reason = "horizontal_not_ready_mid_follow"
                    break

                if self._move(vel_x, backward_speed) is False:
                    self._log("mission_c_follow_command_rejected",
                              "Mission C line follow command rejected; landing at end of C",
                              severity="WARN", snapshot=True)
                    abort_reason = "follow_command_rejected"
                    break

                _, timeout_reason = self._integrate_after_command(vel_x, backward_speed)
                if timeout_reason is not None:
                    self._log("mission_c_follow_motion_timeout",
                              f"Mission C line follow motion timeout ({timeout_reason}); landing at end of C",
                              severity="WARN", data={"reason": timeout_reason}, snapshot=True)
                    abort_reason = "follow_motion_timeout"
                    break

                time.sleep(0.1)

        # 3b. H-PAD CENTERING (line+map only)
        if h_pad_enabled and abort_reason is None and line_detected and self._running():
            if h_pad_visible_at_vanish:
                self._set_action("mission C: centering H pad")
                self._centering_stop(clear_history=True)
                h_centered = self._center_on_threshold_circle()
                if h_centered:
                    self._log("mission_c_h_centered", "Mission C: H pad centered; landing on pad",
                              snapshot=True)
                else:
                    self._log("mission_c_h_centering_failed",
                              "Mission C: H pad centering failed; landing at current position",
                              severity="WARN", snapshot=True)
            else:
                self._log("mission_c_no_h_at_vanish",
                          "Mission C: line ended without H pad in frame; landing immediately",
                          severity="WARN", snapshot=True)

        # 4. FINAL LANDING (only point Mission C lands)
        if not self._running():
            self._log("mission_c_final_land_skipped",
                      "User-initiated landing detected; not double-calling land()",
                      severity="WARN",
                      data={"line_detected": line_detected, "abort_reason": abort_reason},
                      snapshot=True)
            return

        self._log("planner_complete", "Mission C complete; landing",
                  data={"line_detected": line_detected, "abort_reason": abort_reason}, snapshot=True)
        self._set_action("landing: mission C complete")
        self._centering_stop(clear_history=True)
        self._land()

    def _first_station_search_forward(self, target_color, station_name=None):
        distance_m = float(MISSION_B_LINE_MAP_FIRST_SEARCH_DISTANCE_M)
        if distance_m <= 0:
            return

        try:
            self.vision.set_target_color(target_color)
        except Exception:
            pass

        if not self._require_horizontal_ready():
            return

        timeout_s = (MISSION_B_F1_NO_MOVEMENT_TIMEOUT_S if station_name == "F1"
                     else NO_MEASURED_MOVEMENT_TIMEOUT_S)
        self._reset_motion(timeout_s=timeout_s)
        forward_speed = SEARCH_FORWARD_SPEED_M_S
        segment_start_y = float(self.position_now[1])
        segment_target_y = segment_start_y + distance_m

        self._set_action(f"map F1: search forward {distance_m:.1f}m for {target_color}")
        self._log("map_f1_search_start",
                  f"F1 search forward {distance_m:.1f}m looking for {target_color}",
                  data={"distance_m": distance_m, "target_color": target_color}, snapshot=True)

        last_command_velocity = (0.0, float(forward_speed))
        while self._running():
            if not self._has_frame():
                time.sleep(0.1)
                continue

            if self._has_target_color(target_color):
                self._log("map_f1_search_acquired",
                          f"F1 search: {target_color} detected mid-segment; braking for centering",
                          data={"target_color": target_color}, snapshot=True)
                self._stop_for_target_acquire(settle_s=TARGET_ACQUIRE_SETTLE_S,
                                              brake_velocity=last_command_velocity)
                return

            if self.position_now[1] >= segment_target_y:
                self._log("map_f1_search_exhausted",
                          f"F1 search segment exhausted ({distance_m:.1f}m); proceeding to centering anyway",
                          severity="WARN", data={"distance_m": distance_m, "target_color": target_color},
                          snapshot=True)
                self._centering_stop(clear_history=True)
                return

            if not self._require_horizontal_ready():
                return

            if self._move(0.0, forward_speed) is False:
                self._log("map_f1_search_command_rejected",
                          "F1 search command rejected; exiting segment (no land)",
                          severity="WARN", snapshot=True)
                return
            last_command_velocity = (0.0, float(forward_speed))

            _, timeout_reason = self._integrate_after_command(0.0, forward_speed)
            if timeout_reason is not None:
                self._log("map_f1_search_motion_timeout",
                          f"F1 search motion timeout ({timeout_reason}); exiting segment (no land)",
                          severity="WARN", data={"reason": timeout_reason}, snapshot=True)
                return

            time.sleep(0.1)

    def _center_on_threshold_circle(self):
        threshold_percent = centering.center_threshold_percent(self._centroid_dis)
        land_trigger = float(H_LAND_LAND_TRIGGER_PERCENT)

        centering_state = {"iter": 0, "consecutive_centered": 0, "tick_count": 0}
        centering_start_time = time.time()
        lost_recovery_start_time = None

        while self._running():
            if not self._has_frame():
                time.sleep(0.1)
                continue

            now = time.time()
            if now - centering_start_time > H_LAND_CENTERING_TIMEOUT_S:
                self._log("h_centering_timeout",
                          f"H centering timeout after {H_LAND_CENTERING_TIMEOUT_S:.1f}s",
                          severity="WARN", snapshot=True)
                self._centering_stop(clear_history=True)
                return False

            if not self._predetect_velocity_ready():
                time.sleep(0.05)
                continue

            threshold_rep = self.vision.get_threshold_report()
            circle = threshold_rep.circle
            found = threshold_rep.found
            width, height = self.vision.get_frame_size()

            if not found or circle is None or width <= 0 or height <= 0:
                if lost_recovery_start_time is None:
                    lost_recovery_start_time = now
                self._centering_stop(clear_history=True)
                if now - lost_recovery_start_time > CENTER_HOLD_LOST_RECOVERY_S:
                    self._log("h_centering_lost", "H pad lost beyond recovery window",
                              severity="WARN", snapshot=True)
                    return False
                time.sleep(0.05)
                continue

            cx_px = float(circle[0])
            cy_px = float(circle[1])
            raw_x_percent = (cx_px - width / 2.0) / (width / 2.0) * 100.0
            raw_y_percent = (height / 2.0 - cy_px) / (height / 2.0) * 100.0

            if centering.is_edge_target(raw_x_percent, raw_y_percent):
                if lost_recovery_start_time is None:
                    lost_recovery_start_time = now
                self._centering_stop(clear_history=True)
                if now - lost_recovery_start_time > CENTER_HOLD_LOST_RECOVERY_S:
                    self._log("h_centering_edge", "H pad locked at frame edge beyond recovery window",
                              severity="WARN", snapshot=True)
                    return False
                time.sleep(0.05)
                continue

            lost_recovery_start_time = None
            centering_state["iter"] += 1
            try:
                self.vision.log_centering_iteration(
                    extra={"phase": "h_centering_iter", "iter": centering_state["iter"],
                           "color": "h_pad", "mission": "C_H_LAND"}
                )
            except Exception:
                pass

            decision = centering.streaming_step(
                raw_x_percent, raw_y_percent, False,
                threshold_percent, centering_state, land_trigger_percent=land_trigger,
            )
            action = decision["action"]

            if action == centering.ACT_LAND:
                self._log("h_centering_complete", f"H pad centered within {land_trigger}%",
                          data={"dx_percent": round(raw_x_percent, 3),
                                "dy_percent": round(raw_y_percent, 3),
                                "land_trigger_percent": land_trigger, "circle": list(circle)},
                          snapshot=True)
                self._centering_stop(clear_history=True)
                return True

            if action == centering.ACT_ABORT_LAND:
                self._log("h_centering_abort", "H pad streaming strategy budget exhausted",
                          severity="WARN", snapshot=True)
                return False

            if action == centering.ACT_HOLD:
                self._centering_stop(clear_history=True)
                time.sleep(STRATEGY2_TICK_S)
            elif action == centering.ACT_CORRECT:
                cx, cy = decision["command"]
                self._centering_velocity(cx, cy)
                time.sleep(STRATEGY2_TICK_S)

            time.sleep(0.1)

        return False
