"""
CAM mission module.
Implements mission logic for CAM-based positioning and navigation.
"""
"""
CAM mission module.
Implements mission logic for CAM-based positioning and navigation.
"""

import time
import sys
import os


sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

import threading

from src.config.constants import DEFAULT_ALTITUDE
from src.config.centering import load_centering_threshold_percent, load_mission_circle
from src.infra.logging.mission_logger import MissionLogger
from src.infra.logging.detect_logger import DetectLogger
from src.vision.api import VisionAPI
from src.drone.api import DroneAPI


class Mission:
    """
    Mission implementation for cam.
    """
    """
    Mission implementation for camera-based navigation.
    """
    def __init__(self, camera_manager=None, drone_controller=None, web_server=None, mission_logger=None):
        """Initialize the mission components."""
        """Initialize mission components."""
        create_default_logger = mission_logger is None and drone_controller is None
        if create_default_logger:
            mission_logger = MissionLogger()

        if camera_manager is None:
            from src.vision.camera import CameraManager
            camera_manager = CameraManager()

        if drone_controller is None:
            from src.drone.controller import DroneController
            drone_controller = DroneController(
                camera_manager,
                centroid_dis=load_centering_threshold_percent(),
                mission_logger=mission_logger,
            )
        elif mission_logger is not None:
            try:
                drone_controller.set_mission_logger(mission_logger)
            except AttributeError:
                try:
                    drone_controller.mission_logger = mission_logger
                except Exception:
                    pass

        self.camera_manager = camera_manager
        self.drone_controller = drone_controller
        self.web_server = web_server
        self.mission_logger = mission_logger
        self.detect_logger = None
        self.running = True

        # 3-layer gateways: the mission planner only ever touches these.
        self.vision_api = VisionAPI(camera_manager)
        self.drone_api = DroneAPI(drone_controller)
        self.drone_thread = None
        try:
            self.camera_manager.set_centering_threshold(self.drone_controller.centroid_dis)
        except (AttributeError, TypeError, ValueError):
            pass

    def _get_web_server(self):
        if self.web_server is None:
            from src.ui.web_server import WebServer
            self.web_server = WebServer(self.vision_api, self.drone_api)
        return self.web_server

    def _log_event(self, event_type, message="", severity="INFO", data=None):
        logger = getattr(self, "mission_logger", None)
        if logger is None:
            return
        try:
            logger.event(event_type, message=message, severity=severity, data=data or {})
        except Exception as e:
            print(f"Mission logger error: {e}")

    @staticmethod
    def _prompt_control_mode(input_fn=None):
        """Prompt for manual monitoring or autonomous control startup."""
        if input_fn is None:
            input_fn = input

        manual_inputs = {"", "manual", "m"}
        auto_inputs = {"auto", "automatic", "autonomous", "a"}

        while True:
            try:
                selected_mode = input_fn("Select control mode [manual/auto] (default manual):").strip().lower()
            except (EOFError, KeyboardInterrupt):
                print("\nNo control mode selected; defaulting to manual.")
                return "manual"

            if selected_mode in manual_inputs:
                return "manual"
            if selected_mode in auto_inputs:
                return "auto"

            print("Invalid control mode. Enter 'manual' or 'auto'.")

    @staticmethod
    def _prompt_preview_mode(input_fn=None):
        """Prompt for the operator display mode."""
        if input_fn is None:
            input_fn = input

        local_inputs = {"", "local", "l"}
        web_inputs = {"web", "w", "flask", "browser"}
        none_inputs = {"none", "off", "no", "n"}

        while True:
            try:
                selected_mode = input_fn("Select preview mode [local/web/none] (default local):").strip().lower()
            except (EOFError, KeyboardInterrupt):
                print("\nNo preview mode selected; defaulting to local.")
                return "local"

            if selected_mode in local_inputs:
                return "local"
            if selected_mode in web_inputs:
                return "web"
            if selected_mode in none_inputs:
                return "none"

            print("Invalid preview mode. Enter 'local', 'web', or 'none'.")

    @staticmethod
    def _normalize_auto_mode(auto_mode):
        """Normalize autonomous planner mode names to a safe supported value."""
        auto_mode = (auto_mode or "simple").strip().lower()
        if auto_mode in {"simple", "s"}:
            return "simple"
        if auto_mode in {"map", "p", "m"}:
            return "map"
        return "simple"

    @staticmethod
    def _normalize_stream_mode(stream_mode):
        """Normalize web stream mode names to a safe supported value."""
        stream_mode = (stream_mode or "normal").strip().lower()
        if stream_mode in {"masked", "mask", "m"}:
            return "masked"
        return "normal"

    @classmethod
    def _prompt_auto_mode(cls, default_auto_mode="simple", input_fn=None):
        """Prompt for the autonomous planner mode."""
        if input_fn is None:
            input_fn = input

        default_auto_mode = cls._normalize_auto_mode(default_auto_mode)
        simple_inputs = {"", "simple", "s"}
        map_inputs = {"map", "p", "m"}

        try:
            selected_mode = input_fn(
                f"Select autonomous mode [simple/map] (default {default_auto_mode}):"
            ).strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("\nNo autonomous mode selected; defaulting to simple.")
            return "simple"

        if selected_mode in simple_inputs:
            return default_auto_mode if selected_mode == "" else "simple"
        if selected_mode in map_inputs:
            return "map"

        print("Invalid autonomous mode. Defaulting to simple.")
        return "simple"

    def _create_path_planner(self, auto_mode, use_line=False):
        """Create the gateway-based planner (talks only to VisionAPI/DroneAPI).

        ``simple`` mode routes through the multi-color detect planner with
        the for-loop search variant: one search-forward + centering pass
        per color in ``mission_circle``.

        ``map`` mode reuses the same DetectMissionPlanner class with
        ``map_mode=True``: Mission A and Mission C unchanged; Mission B is
        replaced by matrix-navigation between stations defined in
        ``src/config/map_mission.json`` (dead-reckon + snap-after-center).

        ``use_line`` switches Mission A to the white-line follow variant
        (Mission B unaffected in either simple or map mode).
        """
        from src.mission.detect_mission import DetectMissionPlanner
        return DetectMissionPlanner(
            self.vision_api,
            self.drone_api,
            logger=self.mission_logger,
            use_line_guide=use_line,
            map_mode=(auto_mode == "map"),
        )

    def start(self, fc_address='/dev/ttyAMA0', baud_rate=115200, simulation=False, altitude=DEFAULT_ALTITUDE, scale=1.0, auto_mode="simple", stream_mode="normal", use_line=False, video=False):
        """
        Start the mission.

        Args:
            fc_address: Flight controller address
            baud_rate: Baud rate for the serial connection
            simulation: Whether to run in simulation mode
            altitude: Takeoff altitude in meters
        """
        try:
            altitude = altitude * scale
            stream_mode = self._normalize_stream_mode(stream_mode)
            stream_mode_setter = getattr(self.camera_manager, "set_web_stream_mode", None)
            if callable(stream_mode_setter):
                stream_mode_setter(stream_mode)
            if self.mission_logger is not None:
                self.mission_logger.start_session({
                    "fc_address": fc_address,
                    "baud_rate": baud_rate,
                    "simulation": simulation,
                    "altitude": altitude,
                    "scale": scale,
                    "auto_mode": auto_mode,
                    "stream_mode": stream_mode,
                    "use_line": use_line,
                    "video": video,
                })

            # Initialize per-frame detect logger sharing the mission session dir.
            try:
                self.detect_logger = DetectLogger()
                session_dir = getattr(self.mission_logger, "session_dir", None)
                attached = False
                if session_dir:
                    attached = self.detect_logger.attach_to_session(session_dir)
                if not attached:
                    fallback_name = (
                        getattr(self.mission_logger, "session_name", None)
                        or "detect_standalone"
                    )
                    self.detect_logger.start_standalone(fallback_name)
                if self.detect_logger.log_path:
                    print(f"Detect log: {self.detect_logger.log_path}")
                    self.camera_manager.set_detect_logger(self.detect_logger)
            except Exception as detect_exc:
                print(f"Unable to start detect logger: {detect_exc}")
                if self.detect_logger is not None:
                    try:
                        self.detect_logger.close()
                    except Exception:
                        pass
                self.detect_logger = None

            self._log_event("mission_start", "Mission start requested")
            print("Starting drone camera stream application...")
            print(f"Web stream mode: {stream_mode}")
            
            
            try:
                print("Starting camera stream thread...")
                self._log_event("camera_start", "Starting camera stream thread")
                if video:
                    # Pure record session: tell the camera loop to bypass
                    # detection, masking, overlay, centering bookkeeping.
                    self.camera_manager.recording_only = True
                    self._log_event(
                        "recording_only_enabled",
                        "Camera loop in recording-only mode (no image processing)",
                    )
                else:
                    try:
                        # Initial detect color source: map mode reads the
                        # color sequence from map_mission.json; other modes
                        # from centering.json.
                        if self._normalize_auto_mode(auto_mode) == "map":
                            from src.config.map_mission import load_map_mission_config
                            initial_color = load_map_mission_config()["mission_circle"][0]
                        else:
                            initial_color = load_mission_circle()[0]
                        self.camera_manager.set_target_color(initial_color)
                        self._log_event(
                            "camera_initial_color",
                            f"Initial detect color set to {initial_color}",
                            data={"color": initial_color},
                        )
                    except Exception as color_exc:
                        print(f"Unable to set initial detect color: {color_exc}")
                camera_thread = self.camera_manager.start_camera_stream()

                if camera_thread is None:
                    print("Unable to start camera. Check the camera connection.")
                    self._log_event("camera_start_failed", "Camera stream did not start", severity="ERROR")
                    return


                # Video recording (--video / `python main.py video`): start
                # writing the live PiCamera stream to a .h264 file inside the
                # mission session dir as soon as the camera is up.
                if video:
                    session_dir = getattr(self.mission_logger, "session_dir", None)
                    if session_dir:
                        video_path = os.path.join(session_dir, "camera.h264")
                    else:
                        video_path = os.path.join(
                            os.path.abspath(os.path.dirname(__file__)),
                            "..", "..", "logs", "camera.h264",
                        )
                    started = self.camera_manager.start_video_recording(video_path)
                    self._log_event(
                        "video_recording_start" if started else "video_recording_skip",
                        f"Video recording {'started' if started else 'skipped'} -> {video_path}",
                        severity="INFO" if started else "WARN",
                        data={"path": video_path, "started": started},
                    )
            except Exception as e:
                print(f"Error starting camera: {e}")
                print("Cannot continue the mission without a camera.")
                self._log_event("camera_start_exception", "Camera startup raised an exception", severity="ERROR", data={"error": str(e)})
                return


            if video:
                preview_mode = "web"
                print("[VIDEO] Skipping preview prompt -> web preview.")
            else:
                preview_mode = self._prompt_preview_mode()
            self._log_event("preview_mode_selected", f"Preview mode selected: {preview_mode}", data={"preview_mode": preview_mode})
            if preview_mode == "local":
                print("Starting local processed-frame preview window...")
                self._log_event("local_preview_start", "Starting local processed-frame preview")
                try:
                    start_local_preview = getattr(self.camera_manager, "start_local_preview", None)
                    if callable(start_local_preview):
                        preview_thread = start_local_preview()
                        if preview_thread is None:
                            print("Local preview is unavailable; continuing without a display window.")
                            self._log_event("local_preview_unavailable", "Local preview could not start", severity="WARN")
                    else:
                        print("Local preview is unavailable for this camera manager.")
                        self._log_event("local_preview_missing", "Camera manager does not expose local preview", severity="WARN")
                except Exception as e:
                    print(f"Error starting local preview: {e}")
                    self._log_event("local_preview_exception", "Local preview startup raised an exception", severity="WARN", data={"error": str(e)})
            elif preview_mode == "web":
                print("Starting Flask server thread...")
                self._log_event("web_server_start", "Starting Flask server thread")
                flask_thread = self._get_web_server().start_server()
                time.sleep(1)
            else:
                print("No preview selected. Camera detection and mission logic remain active.")
                self._log_event("preview_disabled", "No visual preview selected")

            if video:
                control_mode = "manual"
                print("[VIDEO] Skipping control-mode prompt -> manual.")
            else:
                control_mode = self._prompt_control_mode()
            self._log_event("control_mode_selected", f"Control mode selected: {control_mode}", data={"control_mode": control_mode})
            selected_auto_mode = "simple"
            if control_mode == "auto":
                selected_auto_mode = self._prompt_auto_mode(auto_mode)
                self._log_event("auto_mode_selected", f"Autonomous mode selected: {selected_auto_mode}", data={"auto_mode": selected_auto_mode})
            
            try:
                if control_mode == "manual":
                    print("Manual monitoring mode is active.")
                    print("Camera streaming, detector processing, and the selected preview mode remain available.")
                    print("Skipping Pixhawk initialization, arming, takeoff, and autonomous planner startup.")
                    self._log_event("manual_mode_active", "Manual monitoring mode is active")
                else:
                    print("Initializing flight controller...")
                    self._log_event("vehicle_initialize_start", "Initializing flight controller")
                    if not self.drone_controller.initialize_vehicle(fc_address, baud_rate, simulation):
                        print("Unable to initialize drone. Exiting drone control...")
                        self._log_event("vehicle_initialize_failed", "Unable to initialize drone", severity="ERROR")
                        
                    else:
                        
                        if self.drone_controller.arm_and_takeoff(altitude):
                            path_planner = self._create_path_planner(
                                selected_auto_mode,
                                use_line=use_line,
                            )
                            print(f"Autonomous planner selected: {selected_auto_mode}")
                            print("Starting drone control thread...")
                            self._log_event("autonomous_start", "Starting autonomous mission thread", data={"auto_mode": selected_auto_mode})
                            self.drone_thread = threading.Thread(
                                target=path_planner.run, args=(scale,), daemon=True
                            )
                            self.drone_thread.start()
            
                
                while self.running:
                    time.sleep(0.005) # change from 0.5
                    
            except KeyboardInterrupt:
                print("\nProgram interrupted by user.")
                self._log_event("mission_interrupted", "Program interrupted by user", severity="WARN")
            except Exception as e:
                print(f"Error in main function: {e}")
                self._log_event("mission_exception", "Mission main loop raised an exception", severity="ERROR", data={"error": str(e)})
            finally:
                print("Exiting program...")
                self._log_event("mission_exiting", "Mission exiting")
                
                self.running = False
                
                
                try:
                    self.drone_controller.land()
                except Exception as e:
                    print(f"Error during final landing: {e}")
                    self._log_event("final_landing_exception", "Final landing raised an exception", severity="ERROR", data={"error": str(e)})
        finally:
            # Cleanup
            self.stop()
            if self.detect_logger is not None:
                try:
                    self.detect_logger.close()
                except Exception as exc:
                    print(f"Detect logger close error: {exc}")
            if self.mission_logger is not None:
                self.mission_logger.finish_session("finished", "Mission stop completed")
                self.mission_logger.close()
            print("Program has ended.")

    def stop(self):
        """Stop all system components."""
        """Stop all system components."""
        self.running = False
        
        
        if hasattr(self, 'drone_controller'):
            self.drone_controller.stop()
        
        
        if hasattr(self, 'camera_manager'):
            self.camera_manager.stop()
        self._log_event("mission_stop", "Mission components stopped")
        
        
