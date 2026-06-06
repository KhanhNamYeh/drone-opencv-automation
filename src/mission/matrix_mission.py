"""Map-mode Mission B: matrix navigation between known stations.

Extracted from the old ``DetectMissionPlanner._run_mission_b_map``. Operates on
the planner's gateway helpers (``_move``, ``_center_on_current_color``,
``_servo_drop`` ...) so it touches the drone/vision only through DroneAPI /
VisionAPI. Pipeline per station: dead-reckon hop between known cells -> center
-> snap ``position_now`` to the station's matrix coord (drift reset) -> servo
drop. Per-station failures are absorbed (skip + continue); never lands here.
"""

import math
import time

from src.mission.config import (
    MISSION_B_F1_NO_MOVEMENT_TIMEOUT_S,
    MISSION_B_LINE_MAP_FIRST_SEARCH_DISTANCE_M,
    NO_MEASURED_MOVEMENT_TIMEOUT_S,
    SEARCH_FORWARD_SPEED_M_S,
    TARGET_ACQUIRE_SETTLE_S,
    visit_plan_for_mission_circle,
)


def run_mission_b_map(planner):
    """Run map-mode Mission B on ``planner`` (a DetectMissionPlanner).

    Returns True on completion (failures are absorbed). ``planner`` provides
    the gateway helpers and mission state.
    """
    config = planner.map_config
    cell_size = float(config["cell_size_m"])
    margin = float(config["hop_overshoot_margin"])
    entry_row, entry_col = config["entry_cell"]

    try:
        visit_plan = visit_plan_for_mission_circle(config, planner.mission_circle)
    except KeyError as exc:
        print(f"[MAP] {exc}")
        planner._log("map_visit_plan_missing", str(exc), severity="ERROR", snapshot=True)
        return True

    # Snap to entry cell; first centering fixes the residual offset.
    planner.position_now = [entry_col * cell_size, entry_row * cell_size]

    planner._log(
        "planner_stage", "Mission B (map) start",
        data={"stage": "MISSION_B_MAP", "visit_plan": visit_plan,
              "entry_cell": [entry_row, entry_col], "cell_size_m": cell_size,
              "hop_overshoot_margin": margin},
        snapshot=True,
    )

    for idx, station_name in enumerate(visit_plan):
        if not planner._running():
            return True

        station = config["stations"][station_name]
        color = station["color"]
        target_x = station["col"] * cell_size
        target_y = station["row"] * cell_size

        try:
            planner.vision.set_target_color(color)
        except Exception as exc:
            print(f"[MAP] set_target_color({color}) failed: {exc}")

        planner._log(
            "map_station_start", f"Heading to {station_name} ({color})",
            data={"station": station_name, "color": color, "index": idx,
                  "target_xy": [target_x, target_y], "from_xy": list(planner.position_now)},
            snapshot=True,
        )

        skip_reason = None

        # FIRST-STATION SEARCH SEGMENT (line+map only)
        if idx == 0 and planner.use_line_guide and planner._running():
            planner._first_station_search_forward(color, station_name=station_name)
            planner.position_now = [entry_col * cell_size, entry_row * cell_size]
            planner._log(
                "map_entry_cell_hardcoded",
                f"Entry +{MISSION_B_LINE_MAP_FIRST_SEARCH_DISTANCE_M}m snapped to entry cell {[entry_row, entry_col]}",
                data={"entry_cell": [entry_row, entry_col],
                      "position_xy": [entry_col * cell_size, entry_row * cell_size]},
                snapshot=True,
            )

        # HOP (idx > 0)
        if idx > 0:
            if not planner._require_horizontal_ready():
                skip_reason = "horizontal_not_ready_pre_hop"

            if skip_reason is None:
                start_x = float(planner.position_now[0])
                start_y = float(planner.position_now[1])
                dx = target_x - start_x
                dy = target_y - start_y
                hop_dist = math.hypot(dx, dy)
                if hop_dist <= 1e-6:
                    pass
                else:
                    max_travel = hop_dist * (1.0 + margin)
                    vx_cmd = SEARCH_FORWARD_SPEED_M_S * dx / hop_dist
                    vy_cmd = SEARCH_FORWARD_SPEED_M_S * dy / hop_dist

                    planner._set_action(f"map: hop -> {station_name} ({color})")
                    timeout_s = (MISSION_B_F1_NO_MOVEMENT_TIMEOUT_S if station_name == "F1"
                                 else NO_MEASURED_MOVEMENT_TIMEOUT_S)
                    planner._reset_motion(timeout_s=timeout_s)

                    found = False
                    while planner._running():
                        if not planner._has_frame():
                            time.sleep(0.1)
                            continue

                        if planner._has_target_color(color):
                            found = True
                            planner._log(
                                "map_station_acquired", f"{station_name} ({color}) seen in frame",
                                data={"station": station_name, "color": color,
                                      "position_xy": list(planner.position_now)},
                                snapshot=True,
                            )
                            break

                        traveled = math.hypot(
                            float(planner.position_now[0]) - start_x,
                            float(planner.position_now[1]) - start_y,
                        )
                        if traveled >= max_travel:
                            print(f"[MAP] {station_name} MISS: travelled {traveled:.2f}m / "
                                  f"max {max_travel:.2f}m without {color}; skipping station")
                            planner._log(
                                "map_hop_miss",
                                f"{station_name} not seen within overshoot margin; skipping (no land)",
                                severity="WARN",
                                data={"station": station_name, "color": color,
                                      "traveled_m": round(traveled, 3),
                                      "max_travel_m": round(max_travel, 3),
                                      "hop_dist_m": round(hop_dist, 3)},
                                snapshot=True,
                            )
                            skip_reason = "hop_miss"
                            break

                        if not planner._require_horizontal_ready():
                            skip_reason = "horizontal_not_ready_mid_hop"
                            break

                        if planner._move(vx_cmd, vy_cmd) is False:
                            planner._log("map_hop_command_rejected",
                                         f"{station_name} hop command rejected; skipping (no land)",
                                         severity="WARN", data={"station": station_name, "color": color},
                                         snapshot=True)
                            skip_reason = "command_rejected"
                            break

                        _, timeout_reason = planner._integrate_after_command(vx_cmd, vy_cmd)
                        if timeout_reason is not None:
                            planner._log("map_hop_motion_timeout",
                                         f"{station_name} hop motion timeout: {timeout_reason}; skipping (no land)",
                                         severity="WARN",
                                         data={"station": station_name, "color": color, "reason": timeout_reason},
                                         snapshot=True)
                            skip_reason = "motion_timeout"
                            break

                        time.sleep(0.1)

                    if skip_reason is None and not found:
                        # running flipped mid-hop; bail gracefully (no land).
                        return True

                    if skip_reason is None:
                        planner._set_action(f"map: target acquire {station_name}")
                        planner._stop_for_target_acquire(
                            settle_s=TARGET_ACQUIRE_SETTLE_S, brake_velocity=(vx_cmd, vy_cmd),
                        )

        if skip_reason is not None:
            planner.position_now = [target_x, target_y]
            planner._log(
                "map_station_skipped", f"{station_name} ({color}) skipped: {skip_reason}",
                severity="WARN",
                data={"station": station_name, "color": color, "index": idx,
                      "skip_reason": skip_reason, "snapped_xy": [target_x, target_y]},
                snapshot=True,
            )
            if planner._running():
                try:
                    planner._centering_stop(clear_history=True)
                    planner._hover(1.0)
                except Exception:
                    pass
            continue

        # CENTERING
        planner._set_action(f"map: centering {station_name} ({color})")
        if not planner._center_on_current_color(color):
            planner._log("map_centering_failed_skip",
                         f"{station_name} ({color}) centering did not converge; skipping (no land)",
                         severity="WARN", data={"station": station_name, "color": color, "index": idx},
                         snapshot=True)
            planner.position_now = [target_x, target_y]
            if planner._running():
                try:
                    planner._centering_stop(clear_history=True)
                    planner._hover(1.0)
                except Exception:
                    pass
            continue

        # SNAP re-localize (drift reset)
        planner.position_now = [target_x, target_y]
        planner._log("map_station_snap", f"position_now snapped to {station_name}",
                     data={"station": station_name, "position_xy": [target_x, target_y],
                           "cell": [station["row"], station["col"]]},
                     snapshot=True)

        # SERVO DROP
        planner._set_action(f"map: servo drop {station_name}")
        planner._centering_stop(clear_history=True)
        if planner.servo_drop_hover_s > 0:
            planner._hover(planner.servo_drop_hover_s)
        planner.servo_drops_completed += 1
        drop_number = planner.servo_drops_completed
        planner._log("servo_drop_requested",
                     f"Map servo drop {drop_number} requested at {station_name} ({color})",
                     data={"station": station_name, "color": color, "index": idx,
                           "drop_number": drop_number},
                     snapshot=True)
        planner._servo_drop()
        print(f"[MAP DROP] {drop_number}/{len(visit_plan)} {station_name} ({color})")
        planner._log("servo_drop_complete", f"Map servo drop {drop_number} complete",
                     data={"station": station_name, "color": color, "index": idx,
                           "drop_number": drop_number, "total_targets": len(visit_plan)},
                     snapshot=True)

    return True
