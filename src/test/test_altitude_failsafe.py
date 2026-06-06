import os
import sys
import importlib
import types
import unittest
import json
import tempfile
from types import SimpleNamespace
from unittest import mock

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from src.drone.failsafe import FailsafeController
from src.drone.vehicle_state import VehicleState
from src.infra.logging.mission_logger import MissionLogger


class FakeMode:
    def __init__(self, name="GUIDED"):
        self.name = name


class FakeVehicle:
    def __init__(self, armed=True):
        self.armed = armed
        self.mode = FakeMode()


class FakeInstance:
    def __init__(self, measurements, armed=True):
        self.STATE = VehicleState.auto
        self.vehicle_state = VehicleState
        self.vehicle = FakeVehicle(armed=armed)
        self.measurements = measurements
        self.mode_requests = []
        self.actions = []

    def get_altitude_failsafe_measurements(self):
        return self.measurements

    def switch_mode(self, target_mode):
        self.mode_requests.append(target_mode)
        self.vehicle.mode = FakeMode(target_mode)
        return True

    def set_current_action(self, action):
        self.actions.append(action)

    def print_flight_status(self):
        pass


def import_vehicle_module_with_stubs():
    if "src.drone.vehicle" in sys.modules:
        return sys.modules["src.drone.vehicle"]

    try:
        return importlib.import_module("src.drone.vehicle")
    except ModuleNotFoundError:
        for module_name in (
            "src.drone.vehicle",
            "src.drone.custom_vehicle",
            "src.drone.pid",
        ):
            sys.modules.pop(module_name, None)

    dronekit_stub = types.ModuleType("dronekit")

    class StubDroneKitVehicle:
        def __init__(self, *args, **kwargs):
            self._message_listeners = {}
            self.mode = FakeMode("GUIDED")
            self.rangefinder = SimpleNamespace(distance=None)

        def on_message(self, name):
            def decorator(callback):
                self._message_listeners[name] = callback
                return callback
            return decorator

        def notify_attribute_listeners(self, *args, **kwargs):
            pass

    class StubVehicleMode:
        def __init__(self, name):
            self.name = name

    dronekit_stub.Vehicle = StubDroneKitVehicle
    dronekit_stub.VehicleMode = StubVehicleMode
    dronekit_stub.connect = lambda *args, **kwargs: None

    simple_pid_stub = types.ModuleType("simple_pid")

    class StubPID:
        def __init__(self, *args, **kwargs):
            self.output_limits = None

        def __call__(self, value):
            return 0

    simple_pid_stub.PID = StubPID

    pymavlink_stub = types.ModuleType("pymavlink")
    mavutil_stub = types.ModuleType("pymavlink.mavutil")
    mavutil_stub.mavlink = SimpleNamespace(
        MAV_FRAME_BODY_OFFSET_NED=1,
        MAV_FRAME_LOCAL_OFFSET_NED=2,
        MAV_FRAME_LOCAL_NED=3,
        MAV_CMD_NAV_LOITER_UNLIM=17,
        MAV_CMD_CONDITION_YAW=115,
        MAV_CMD_DO_SET_HOME=179,
    )
    pymavlink_stub.mavutil = mavutil_stub

    dialects_stub = types.ModuleType("pymavlink.dialects")
    v10_stub = types.ModuleType("pymavlink.dialects.v10")
    ardupilotmega_stub = types.ModuleType("pymavlink.dialects.v10.ardupilotmega")
    ardupilotmega_stub.EKF_PRED_POS_HORIZ_REL = 1

    stubs = {
        "dronekit": dronekit_stub,
        "simple_pid": simple_pid_stub,
        "pymavlink": pymavlink_stub,
        "pymavlink.mavutil": mavutil_stub,
        "pymavlink.dialects": dialects_stub,
        "pymavlink.dialects.v10": v10_stub,
        "pymavlink.dialects.v10.ardupilotmega": ardupilotmega_stub,
    }
    with mock.patch.dict(sys.modules, stubs):
        return importlib.import_module("src.drone.vehicle")


class FakeTakeoffTime:
    def __init__(self):
        self.now = 0.0

    def time(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeTakeoffDroneKitVehicle:
    def __init__(self, rangefinder_distance=0.0, global_relative_alt=0.0, system_status="ACTIVE"):
        self.armed = True
        self.mode = FakeMode("GUIDED")
        self.system_status = SimpleNamespace(state=system_status)
        self.rangefinder_distance = rangefinder_distance
        self.rangefinder = SimpleNamespace(distance=rangefinder_distance)
        self.location = SimpleNamespace(
            global_relative_frame=SimpleNamespace(alt=global_relative_alt),
            global_frame=SimpleNamespace(alt=global_relative_alt),
            local_frame=SimpleNamespace(north=0.0, east=0.0, down=0.0),
        )
        self.attitude = SimpleNamespace(yaw=0.0)
        self.velocity = [0.0, 0.0, 0.0]
        self.local_position_ned = None
        self.optical_flow_sample = None
        self.simple_takeoff_calls = []
        self.sent_messages = []
        self.flush_calls = 0
        self._ekf_predposhorizrel = True
        self._ekf_predposhorizabs = False
        self.optical_flow_quality = 255
        self.message_factory = SimpleNamespace(
            set_position_target_local_ned_encode=lambda *args: {"args": args}
        )

    def simple_takeoff(self, altitude):
        self.simple_takeoff_calls.append(altitude)

    def send_mavlink(self, msg):
        self.sent_messages.append(msg)
        return "sent"

    def flush(self):
        self.flush_calls += 1


class AltitudeFailsafeTests(unittest.TestCase):
    def make_controller(self, measurements, armed=True):
        return FailsafeController(FakeInstance(measurements, armed=armed))

    def test_no_trigger_when_rangefinder_is_available(self):
        controller = self.make_controller({
            "rangefinder": 2.4,
        })

        self.assertIsNone(controller._altitude_disagreement_reason())

    def test_triggers_when_rangefinder_is_unavailable(self):
        controller = self.make_controller({
            "rangefinder": None,
        })

        reason = controller._altitude_disagreement_reason()

        self.assertIsNotNone(reason)
        self.assertIn("rangefinder", reason)

    def test_trigger_landing_sets_state_action_and_land_mode(self):
        controller = self.make_controller({
            "rangefinder": None,
        })

        controller._trigger_landing("altitude disagreement")

        self.assertTrue(controller.triggered)
        self.assertEqual(controller.instance.STATE, VehicleState.landing)
        self.assertEqual(controller.instance.mode_requests, ["LAND"])
        self.assertEqual(controller.instance.actions, ["failsafe: altitude disagreement"])


class CustomVehicleTelemetryTests(unittest.TestCase):
    def test_custom_vehicle_stores_local_position_and_flow_samples(self):
        vehicle_module = import_vehicle_module_with_stubs()
        try:
            vehicle = vehicle_module.Custom_DroneKit_Vehicle()
        except Exception as exc:
            self.skipTest(f"Custom vehicle could not be instantiated with local stubs: {exc}")

        listeners = getattr(vehicle, "_message_listeners", None)
        if listeners is None:
            self.skipTest("DroneKit vehicle implementation does not expose local test listeners")

        listeners["LOCAL_POSITION_NED"](
            vehicle,
            "LOCAL_POSITION_NED",
            SimpleNamespace(
                time_boot_ms=1234,
                x=1.0,
                y=2.0,
                z=-1.0,
                vx=0.3,
                vy=0.4,
                vz=0.0,
            ),
        )
        local_position = vehicle.local_position_ned
        self.assertEqual(local_position["message_type"], "LOCAL_POSITION_NED")
        self.assertEqual(local_position["time_boot_ms"], 1234)
        self.assertEqual(local_position["vx"], 0.3)
        self.assertIn("received_monotonic_s", local_position)
        self.assertIn("age_s", local_position)

        listeners["OPTICAL_FLOW"](
            vehicle,
            "OPTICAL_FLOW",
            SimpleNamespace(
                time_usec=100,
                sensor_id=1,
                flow_x=2,
                flow_y=3,
                flow_comp_m_x=0.1,
                flow_comp_m_y=-0.2,
                quality=123,
                ground_distance=1.2,
                flow_rate_x=0.01,
                flow_rate_y=0.02,
            ),
        )
        self.assertEqual(vehicle.optical_flow_quality, 123)

        listeners["OPTICAL_FLOW_RAD"](
            vehicle,
            "OPTICAL_FLOW_RAD",
            SimpleNamespace(
                time_usec=200,
                sensor_id=1,
                integration_time_us=5000,
                integrated_x=0.01,
                integrated_y=-0.02,
                integrated_xgyro=0.001,
                integrated_ygyro=0.002,
                integrated_zgyro=0.003,
                temperature=2500,
                quality=220,
                time_delta_distance_us=1000,
                distance=1.3,
            ),
        )
        flow_sample = vehicle.optical_flow_sample
        self.assertEqual(vehicle.optical_flow_quality, 220)
        self.assertEqual(flow_sample["message_type"], "OPTICAL_FLOW_RAD")
        self.assertEqual(flow_sample["quality"], 220)
        self.assertEqual(flow_sample["distance"], 1.3)
        self.assertEqual(flow_sample["by_type"]["OPTICAL_FLOW"]["quality"], 123)
        self.assertEqual(flow_sample["by_type"]["OPTICAL_FLOW_RAD"]["integrated_y"], -0.02)


class VehicleTakeoffTests(unittest.TestCase):
    def make_vehicle(self, rangefinder_distance, global_relative_alt=0.0, system_status="ACTIVE"):
        vehicle_module = import_vehicle_module_with_stubs()
        vehicle = vehicle_module.Vehicle(fc_address="test")
        vehicle.DEBUG_TROUBLESHOOT = False
        vehicle.vehicle = FakeTakeoffDroneKitVehicle(
            rangefinder_distance=rangefinder_distance,
            global_relative_alt=global_relative_alt,
            system_status=system_status,
        )
        vehicle.fsController = SimpleNamespace(triggered=False)
        vehicle.STATE = VehicleState.landed
        return vehicle_module, vehicle

    def run_takeoff_with_fake_time(self, vehicle_module, vehicle, target_height):
        fake_time = FakeTakeoffTime()
        real_time = vehicle_module.time
        vehicle_module.time = fake_time
        try:
            return vehicle.takeoff(target_height)
        finally:
            vehicle_module.time = real_time

    def test_takeoff_simple_takeoff_receives_requested_target_altitude(self):
        vehicle_module, vehicle = self.make_vehicle(
            rangefinder_distance=1.35,
            global_relative_alt=2.0,
        )

        result = self.run_takeoff_with_fake_time(vehicle_module, vehicle, 1.5)

        self.assertTrue(result)
        self.assertEqual(vehicle.vehicle.simple_takeoff_calls, [1.5])

    def test_takeoff_completes_when_rangefinder_reaches_ninety_percent(self):
        vehicle_module, vehicle = self.make_vehicle(rangefinder_distance=1.35)

        result = self.run_takeoff_with_fake_time(vehicle_module, vehicle, 1.5)

        self.assertTrue(result)
        self.assertEqual(vehicle.STATE, VehicleState.auto)
        self.assertEqual(vehicle.current_action, "hover")

    def test_takeoff_does_not_complete_from_global_altitude_when_rangefinder_low(self):
        vehicle_module, vehicle = self.make_vehicle(
            rangefinder_distance=0.2,
            global_relative_alt=10.0,
        )

        result = self.run_takeoff_with_fake_time(vehicle_module, vehicle, 1.5)

        self.assertFalse(result)
        self.assertEqual(vehicle.STATE, VehicleState.landed)
        self.assertEqual(vehicle.vehicle.simple_takeoff_calls, [1.5])

    def test_takeoff_aborts_on_critical_system_status_before_planner_start(self):
        vehicle_module, vehicle = self.make_vehicle(
            rangefinder_distance=1.0,
            system_status="CRITICAL",
        )

        result = self.run_takeoff_with_fake_time(vehicle_module, vehicle, 1.5)

        self.assertFalse(result)
        self.assertEqual(vehicle.STATE, VehicleState.landed)
        self.assertEqual(vehicle.vehicle.simple_takeoff_calls, [])

    def test_velocity_command_logs_required_telemetry(self):
        vehicle_module, vehicle = self.make_vehicle(rangefinder_distance=1.2)
        vehicle.STATE = VehicleState.auto
        vehicle.vehicle.velocity = [0.1, 0.2, 0.0]
        vehicle.vehicle.local_position_ned = {
            "message_type": "LOCAL_POSITION_NED",
            "time_boot_ms": 1000,
            "x": 1.0,
            "y": 2.0,
            "z": -1.2,
            "vx": 0.3,
            "vy": 0.4,
            "vz": 0.0,
            "received_monotonic_s": vehicle_module.time.monotonic(),
        }
        vehicle.vehicle.optical_flow_sample = {
            "message_type": "OPTICAL_FLOW_RAD",
            "quality": 220,
            "integrated_x": 0.01,
            "integrated_y": -0.02,
            "distance": 1.2,
            "received_monotonic_s": vehicle_module.time.monotonic(),
        }

        with tempfile.TemporaryDirectory() as temp_dir:
            logger = MissionLogger(log_root=temp_dir, session_name="vehicle_velocity")
            logger.start_session()
            vehicle.mission_logger = logger

            self.assertTrue(vehicle.send_nav_velocity(0.5, 0.0, 0.0))
            logger.close()

            events_path = os.path.join(temp_dir, "vehicle_velocity", "events.jsonl")
            with open(events_path, "r", encoding="utf-8") as handle:
                events = [json.loads(line) for line in handle if line.strip()]

        velocity_event = next(event for event in events if event["event_type"] == "velocity_command")
        self.assertEqual(velocity_event["data"]["requested_velocity"]["x"], 0.5)
        self.assertEqual(velocity_event["data"]["mode"], "GUIDED")
        self.assertTrue(velocity_event["data"]["armed"])
        self.assertEqual(velocity_event["data"]["rangefinder"], 1.2)
        self.assertEqual(velocity_event["data"]["velocity"], [0.1, 0.2, 0.0])
        self.assertEqual(velocity_event["data"]["planner_velocity_source"], "local_position_ned")
        self.assertAlmostEqual(velocity_event["data"]["planner_body_velocity"][0], 0.4)
        self.assertAlmostEqual(velocity_event["data"]["planner_body_velocity"][1], 0.3)
        self.assertEqual(velocity_event["data"]["local_position_ned"]["time_boot_ms"], 1000)
        self.assertEqual(velocity_event["data"]["optical_flow_sample"]["message_type"], "OPTICAL_FLOW_RAD")
        self.assertEqual(velocity_event["data"]["optical_flow_sample"]["quality"], 220)
        self.assertEqual(velocity_event["data"]["send_result"], "sent")
        self.assertEqual(
            velocity_event["data"]["coordinate_frame"],
            vehicle_module.mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        )
        self.assertEqual(velocity_event["data"]["type_mask"], vehicle_module.VELOCITY_ONLY_TYPE_MASK)
        self.assertEqual(velocity_event["data"]["yaw_cmd"], 0)
        self.assertEqual(velocity_event["data"]["yaw_rate_cmd"], 0)
        self.assertGreaterEqual(vehicle.vehicle.flush_calls, 1)

    def test_planner_body_velocity_prefers_fresh_local_position_ned(self):
        vehicle_module, vehicle = self.make_vehicle(rangefinder_distance=1.2)
        vehicle.vehicle.velocity = [9.0, 9.0, 0.0]
        vehicle.vehicle.local_position_ned = {
            "message_type": "LOCAL_POSITION_NED",
            "vx": 0.5,
            "vy": 0.25,
            "vz": 0.0,
            "received_monotonic_s": vehicle_module.time.monotonic(),
        }

        body_velocity = vehicle.get_planner_body_velocity()

        self.assertEqual(vehicle.get_planner_velocity_source(), "local_position_ned")
        self.assertAlmostEqual(body_velocity[0], 0.25)
        self.assertAlmostEqual(body_velocity[1], 0.5)

    def test_planner_body_velocity_falls_back_when_local_position_stale(self):
        vehicle_module, vehicle = self.make_vehicle(rangefinder_distance=1.2)
        vehicle.vehicle.velocity = [0.1, 0.3, 0.0]
        vehicle.vehicle.local_position_ned = {
            "message_type": "LOCAL_POSITION_NED",
            "vx": 9.0,
            "vy": 9.0,
            "vz": 0.0,
            "received_monotonic_s": (
                vehicle_module.time.monotonic()
                - vehicle_module.PLANNER_LOCAL_POSITION_MAX_AGE_S
                - 0.5
            ),
        }

        body_velocity = vehicle.get_planner_body_velocity()

        self.assertEqual(vehicle.get_planner_velocity_source(), "vehicle.velocity")
        self.assertAlmostEqual(body_velocity[0], 0.3)
        self.assertAlmostEqual(body_velocity[1], 0.1)

    def test_velocity_only_command_preserves_existing_type_mask(self):
        vehicle_module, vehicle = self.make_vehicle(rangefinder_distance=1.2)
        vehicle.STATE = VehicleState.auto

        self.assertTrue(vehicle.send_nav_velocity(0.5, 0.0, 0.0))

        args = vehicle.vehicle.sent_messages[-1]["args"]
        self.assertEqual(args[3], vehicle_module.mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED)
        self.assertEqual(args[4], vehicle_module.VELOCITY_ONLY_TYPE_MASK)
        self.assertEqual(args[14], 0)
        self.assertEqual(args[15], 0)

    def test_velocity_yaw_rate_hold_uses_documented_type_mask(self):
        vehicle_module, vehicle = self.make_vehicle(rangefinder_distance=1.2)
        vehicle.STATE = VehicleState.auto

        self.assertTrue(vehicle.send_nav_velocity(0.5, 0.0, 0.0, yaw_rate=0.0))

        args = vehicle.vehicle.sent_messages[-1]["args"]
        self.assertEqual(args[3], vehicle_module.mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED)
        self.assertEqual(args[4], vehicle_module.VELOCITY_WITH_YAW_RATE_TYPE_MASK)
        self.assertEqual(args[14], 0)
        self.assertEqual(args[15], 0.0)

    def test_velocity_yaw_target_uses_documented_type_mask(self):
        vehicle_module, vehicle = self.make_vehicle(rangefinder_distance=1.2)
        vehicle.STATE = VehicleState.auto

        self.assertTrue(vehicle.send_nav_velocity(0.5, 0.0, 0.0, yaw=0.75))

        args = vehicle.vehicle.sent_messages[-1]["args"]
        self.assertEqual(args[3], vehicle_module.mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED)
        self.assertEqual(args[4], vehicle_module.VELOCITY_WITH_YAW_TYPE_MASK)
        self.assertEqual(args[14], 0.75)
        self.assertEqual(args[15], 0)


if __name__ == "__main__":
    unittest.main()
