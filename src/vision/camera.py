"""Camera manager: capture, detection, and frame streaming."""

import math
import os
import sys
import threading
import time

import cv2
import numpy as np
from picamera2 import Picamera2
try:
    from picamera2.encoders import H264Encoder
    from picamera2.outputs import FileOutput
    _PICAMERA2_RECORDING_AVAILABLE = True
except Exception:  # picamera2 sub-module missing on dev boxes
    H264Encoder = None
    FileOutput = None
    _PICAMERA2_RECORDING_AVAILABLE = False

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from src.config.constants import (
    DEFAULT_CAMERA_WIDTH,
    DEFAULT_CAMERA_HEIGHT,
    DEFAULT_CAMERA_FPS,
    DETECT_FPS,
    LINE_DETECT_FPS,
    LOCAL_PREVIEW_FPS,
    LOCAL_PREVIEW_MAX_HEIGHT,
    LOCAL_PREVIEW_MAX_WIDTH,
    LOCAL_PREVIEW_WINDOW_NAME,
    MAIN_STREAM_FPS,
    MASK_STREAM_FPS,
    STREAM_JPEG_QUALITY,
    THRESHOLD_CIRCLE_CIRCULARITY,
    THRESHOLD_CIRCLE_MIN_AREA_PX,
)
from src.config.centering import (
    DEFAULT_CENTERING_THRESHOLD_PERCENT,
    load_expected_area_px,
)
from src.vision.config import DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED
from src.vision.detectors.circle import CircleDetector
from src.vision.detectors.line import LineDetector
from src.vision.overlays import draw_camera_center_marker, evaluate_centering_status

# Write one detect-log entry per N successful circle detections to keep the
# JSONL file readable on long missions. Range chosen: 15-20 frames.
DETECT_LOG_EVERY_N_FRAMES = 18
WEB_STREAM_MODE_NORMAL = "normal"
WEB_STREAM_MODE_MASKED = "masked"

DETECTION_MODE_CIRCLE = "circle"
DETECTION_MODE_LINE = "line"
DETECTION_MODE_THRESHOLD = "threshold"

class CameraManager:
    """Manages camera capture, detection, and frame streaming."""

    def __init__(self, camera_index=0, width=DEFAULT_CAMERA_WIDTH, height=DEFAULT_CAMERA_HEIGHT, fps=DEFAULT_CAMERA_FPS):
        self.camera_index = camera_index
        self.width = width
        self.height = height
        self.fps = fps
        self.detector = CircleDetector(expected_area_px=load_expected_area_px())
        self.line_detector = LineDetector()
        self.running = True
        self.camera_thread = None
        self.local_preview_thread = None
        self.local_preview_running = False
        self.local_preview_window_name = LOCAL_PREVIEW_WINDOW_NAME
        self._initialize_camera()
        self.processed_frame = None
        self.hsv_mask_frame = None
        self.masked_frame = None
        self.web_stream_mode = WEB_STREAM_MODE_NORMAL
        self._frame_lock = threading.Lock()
        # Recording-only mode: capture frames and pass them to the web
        # preview (as raw BGR, no overlay), but SKIP all detection / mask /
        # centering work. Used by `python main.py video` so the session
        # writes a clean .h264 with zero CPU spent on image processing.
        self.recording_only = False
        # Threshold-wait detection state (Mission A default): grayscale
        # binary mask -> find first circular contour. No color involvement.
        self.threshold_circle_found = False
        self.threshold_circle = None       # tuple (x, y, r, area, circularity)
        self.target_color = "any"  # default: detect all red/yellow/blue circles
        self.target_found = False
        self.target_dx = None
        self.target_dy = None
        self.target_color_detected = None
        self.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
        self.target_was_tracked = False
        self.target_ellipse_fallback = False
        self._last_target_color = None
        # Mission A line-follow detector state. Updated by _camera_stream_loop
        # only when detection_mode == DETECTION_MODE_LINE.
        self.detection_mode = DETECTION_MODE_CIRCLE
        self.line_found = False
        self.line_dx_percent = None
        self.line_mid_y_px = None
        # When True, _run_line_cycle ALSO runs the HSV color detector in
        # parallel with the line detector and populates target_* fields.
        # Mission A (line+map) enables this after warmup so the planner can
        # trigger the transition to Mission B the instant the first mission
        # color circle appears, without leaving line mode. Default off so
        # Mission C line follow does not pay the extra detector cost.
        self.line_parallel_color_detect = False
        self.centering_threshold_percent = DEFAULT_CENTERING_THRESHOLD_PERCENT
        self.centering_stable_frames_required = DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED
        self._centering_centered_frames = 0
        self.centering_status = evaluate_centering_status(
            False,
            None,
            None,
            None,
            self.centering_threshold_percent,
            self.centering_stable_frames_required,
            self._centering_centered_frames,
        )
        self._detect_logger = None
        self._detect_log_frame_counter = 0

    def set_detect_logger(self, detect_logger):
        """Attach a DetectLogger that receives one entry every N successful detects."""
        self._detect_logger = detect_logger
        self._detect_log_frame_counter = 0

    def log_centering_iteration(self, extra=None):
        """Write the current target snapshot to detect.jsonl for one centering tick.

        Called by the autonomous planner on every centering iteration so the
        log captures every correction decision, not just the throttled
        background detect samples. Safe no-op when no detect logger is
        attached or when there is no fresh target.
        """
        if self._detect_logger is None:
            return
        if not self.target_found:
            return
        try:
            self._detect_logger.log(
                color=self.target_color_detected,
                circle=None,
                dx=self.target_dx,
                dy=self.target_dy,
                ellipse_fallback=self.target_ellipse_fallback,
                was_tracked=self.target_was_tracked,
                frame_size=(self.width, self.height),
                extra=extra,
            )
        except Exception as log_exc:
            print(f"DetectLogger error (centering): {log_exc}")

    def set_web_stream_mode(self, mode):
        """Select what /video_feed should stream."""
        mode = str(mode or WEB_STREAM_MODE_NORMAL).strip().lower()
        if mode in {"mask", WEB_STREAM_MODE_MASKED}:
            normalized_mode = WEB_STREAM_MODE_MASKED
        else:
            normalized_mode = WEB_STREAM_MODE_NORMAL

        if normalized_mode != self.web_stream_mode:
            print(f"[Camera] Web stream mode -> {normalized_mode}")
        self.web_stream_mode = normalized_mode
        return normalized_mode

    def set_detection_mode(self, mode):
        """Switch the active detector between circle / line / threshold.

        - "circle":    HSV per-color circle detect (Mission B).
        - "line":      white-line follow (Mission A line variant, Mission C).
        - "threshold": grayscale-threshold mask, detect first circular blob
                       (Mission A default — wait for a circle to appear).
        """
        valid = {DETECTION_MODE_CIRCLE, DETECTION_MODE_LINE, DETECTION_MODE_THRESHOLD}
        mode = str(mode or DETECTION_MODE_CIRCLE).strip().lower()
        if mode not in valid:
            mode = DETECTION_MODE_CIRCLE
        if mode == self.detection_mode:
            return mode

        print(f"[Camera] Detection mode -> {mode}")
        self.detection_mode = mode

        # Flush stale state from the other detectors so a consumer cannot
        # read a leftover snapshot from a previous mode.
        if mode != DETECTION_MODE_CIRCLE:
            self.target_found = False
            self.target_dx = None
            self.target_dy = None
            self.target_color_detected = None
            self.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
            self.target_was_tracked = False
            self.target_ellipse_fallback = False
            try:
                self.detector.reset_cache()
            except AttributeError:
                pass
            self._update_centering_status()
        if mode != DETECTION_MODE_LINE:
            self.line_found = False
            self.line_dx_percent = None
            self.line_mid_y_px = None
        if mode != DETECTION_MODE_THRESHOLD:
            self.threshold_circle_found = False
            self.threshold_circle = None

        return mode

    def set_target_color(self, color):
        if color != self.target_color:
            print(f"[Camera] Switch detect color -> {color}")

            self.target_color = color

            # Flush the per-color last-seen cache inside the detector so a
            # circle from the previous mission color cannot resurrect through
            # the fallback path during the MAX_TRACKING_TIME window.
            try:
                self.detector.reset_cache()
            except AttributeError:
                pass

            self.target_found = False
            self.target_dx = None
            self.target_dy = None
            self.target_color_detected = None
            self.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
            self.target_was_tracked = False
            self.target_ellipse_fallback = False
            self._centering_centered_frames = 0
            self._update_centering_status()

    def set_centering_threshold(self, threshold_percent):
        self.centering_threshold_percent = max(0.5, float(threshold_percent))
        self._centering_centered_frames = 0
        self._update_centering_status()

    def get_centering_status(self):
        return dict(self.centering_status)

    def _update_centering_status(self):
        status = evaluate_centering_status(
            self.target_found,
            self.target_dx,
            self.target_dy,
            self.target_color_detected,
            self.centering_threshold_percent,
            self.centering_stable_frames_required,
            self._centering_centered_frames,
        )
        self._centering_centered_frames = status["centered_frame_count"]
        self.centering_status = status
        return status

    def _format_centering_status_line(self):
        status = self.centering_status
        state = status.get("status")

        if state == "centered":
            return "Centering: SUCCESS", (0, 255, 0)

        if state == "not_centered":
            dx = status.get("dx")
            dy = status.get("dy")
            if dx is not None and dy is not None:
                return f"Centering: NOT CENTERED dx={dx:.1f} dy={dy:.1f}", (0, 255, 255)

        return "Centering: NO TARGET", (0, 0, 255)

    def _draw_camera_center_marker(self, frame):
        return draw_camera_center_marker(frame)

    def _store_processed_frame(self, frame):
        with self._frame_lock:
            self.processed_frame = frame

    def _store_mask_frame(self, frame):
        with self._frame_lock:
            self.hsv_mask_frame = frame

    def _store_masked_frame(self, frame):
        with self._frame_lock:
            self.masked_frame = frame

    def _copy_latest_frame(self, frame_name):
        with self._frame_lock:
            frame = getattr(self, frame_name)
            if frame is None:
                return None
            return frame.copy()

    def _encode_jpeg(self, frame):
        encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(STREAM_JPEG_QUALITY)]
        return cv2.imencode('.jpg', frame, encode_params)

    def _mjpeg_frame(self, buffer):
        return (
            b'--frame\r\n'
            b'Content-Type: image/jpeg\r\n\r\n' + buffer.tobytes() + b'\r\n'
        )

    def _stream_interval(self, fps):
        return 1.0 / max(1, int(fps))

    def _draw_mask_center_marker(self, frame):
        height, width = frame.shape[:2]
        center_x = width // 2
        center_y = height // 2
        marker_size = 18
        center = (center_x, center_y)

        cv2.circle(frame, center, 7, (255, 255, 255), 2)
        cv2.circle(frame, center, 3, (0, 0, 0), -1)
        cv2.line(frame, (center_x - marker_size, center_y), (center_x + marker_size, center_y), (255, 255, 255), 3)
        cv2.line(frame, (center_x, center_y - marker_size), (center_x, center_y + marker_size), (255, 255, 255), 3)
        cv2.line(frame, (center_x - marker_size, center_y), (center_x + marker_size, center_y), (0, 0, 0), 1)
        cv2.line(frame, (center_x, center_y - marker_size), (center_x, center_y + marker_size), (0, 0, 0), 1)
        return frame

    def _draw_mask_text(self, frame, text, origin, scale=0.7, thickness=2):
        cv2.putText(frame, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thickness + 2)
        cv2.putText(frame, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), thickness)

    def _build_masked_display_frame(self, mask, circle, color, dx, dy, frame_shape, fps=0):
        if mask is None:
            mask_gray = np.zeros(frame_shape[:2], dtype=np.uint8)
        elif len(mask.shape) == 3:
            mask_gray = cv2.cvtColor(mask, cv2.COLOR_BGR2GRAY)
        else:
            mask_gray = mask.copy()

        display_frame = cv2.cvtColor(mask_gray, cv2.COLOR_GRAY2BGR)
        self._draw_mask_text(display_frame, f"Masked FPS: {fps} | Color: {self.target_color.upper()}", (10, 30))
        centering_text, _centering_color = self._format_centering_status_line()
        self._draw_mask_text(display_frame, centering_text, (10, 60))
        self._draw_mask_center_marker(display_frame)

        if circle is not None:
            x, y, radius = circle
            height, width = display_frame.shape[:2]
            center = (width // 2, height // 2)
            target_center = (int(x), int(y))
            cv2.line(display_frame, center, target_center, (255, 255, 255), 3)
            cv2.line(display_frame, center, target_center, (0, 0, 0), 1)
            cv2.circle(display_frame, target_center, int(radius) + 2, (255, 255, 255), 3)
            cv2.circle(display_frame, target_center, int(radius), (0, 0, 0), 2)
            cv2.circle(display_frame, target_center, 5, (255, 255, 255), -1)
            cv2.circle(display_frame, target_center, 2, (0, 0, 0), -1)

            if dx is not None and dy is not None:
                label = f"{str(color or 'target').upper()}: dX {dx:.1f}% dY {dy:.1f}%"
                self._draw_mask_text(display_frame, label, (10, 90), scale=0.6)

        return display_frame

    def _resize_for_local_preview(self, frame, max_width=LOCAL_PREVIEW_MAX_WIDTH, max_height=LOCAL_PREVIEW_MAX_HEIGHT):
        height, width = frame.shape[:2]
        scale = min(max_width / width, max_height / height, 1.0)
        if scale >= 1.0:
            return frame

        new_size = (max(1, int(width * scale)), max(1, int(height * scale)))
        return cv2.resize(frame, new_size, interpolation=cv2.INTER_AREA)

    def _local_preview_display_available(self):
        if sys.platform.startswith("linux"):
            return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        return True

    def _local_preview_gui_backend_available(self, window_name):
        try:
            cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
            cv2.destroyWindow(window_name)
            return True, None
        except cv2.error as e:
            try:
                cv2.destroyWindow(window_name)
            except cv2.error:
                pass
            return False, e

    def start_local_preview(
        self,
        window_name=LOCAL_PREVIEW_WINDOW_NAME,
        max_width=LOCAL_PREVIEW_MAX_WIDTH,
        max_height=LOCAL_PREVIEW_MAX_HEIGHT,
        fps=LOCAL_PREVIEW_FPS,
    ):
        if self.local_preview_thread is not None and self.local_preview_thread.is_alive():
            print("Local camera preview is already running")
            return self.local_preview_thread

        if not self._local_preview_display_available():
            print("Local camera preview is unavailable because no display is configured.")
            return None

        gui_available, gui_error = self._local_preview_gui_backend_available(window_name)
        if not gui_available:
            print("Local camera preview is unavailable because OpenCV has no GUI window backend.")
            print("Install a GUI-capable OpenCV build or select web/none preview mode.")
            print(f"OpenCV GUI error: {gui_error}")
            self.local_preview_running = False
            return None

        self.local_preview_window_name = window_name
        self.local_preview_running = True
        self.local_preview_thread = threading.Thread(
            target=self._local_preview_loop,
            args=(window_name, max_width, max_height, fps),
        )
        self.local_preview_thread.daemon = True
        self.local_preview_thread.start()
        return self.local_preview_thread

    def _local_preview_loop(self, window_name, max_width, max_height, fps):
        preview_interval = self._stream_interval(fps)

        try:
            cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        except cv2.error as e:
            print(f"Local camera preview is unavailable: {e}")
            self.local_preview_running = False
            return

        while self.running and self.local_preview_running:
            try:
                frame = self._copy_latest_frame("processed_frame")
                if frame is None:
                    frame = np.zeros((480, 640, 3), dtype=np.uint8)
                    cv2.putText(frame, "Waiting for processed frame...", (40, 240),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                    self._draw_camera_center_marker(frame)

                preview_frame = self._resize_for_local_preview(frame, max_width, max_height)
                cv2.imshow(window_name, preview_frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    print("Local camera preview closed by user.")
                    break
            except cv2.error as e:
                print(f"Local camera preview stopped: {e}")
                break
            except Exception as e:
                print(f"Local camera preview error: {e}")
                break

            time.sleep(preview_interval)

        self.local_preview_running = False
        try:
            cv2.destroyWindow(window_name)
        except cv2.error:
            pass

    def stop_local_preview(self):
        self.local_preview_running = False
        if (
            self.local_preview_thread is not None
            and self.local_preview_thread.is_alive()
            and threading.current_thread() is not self.local_preview_thread
        ):
            self.local_preview_thread.join(timeout=1)

        try:
            cv2.destroyWindow(self.local_preview_window_name)
        except cv2.error:
            pass
        
    def _initialize_camera(self):
        try:
            
            self.picam2 = Picamera2()
            
            
            time.sleep(2)
            
            
            config = self.picam2.create_preview_configuration(main={"size": (self.width, self.height), "format": "RGB888"})
            self.picam2.configure(config)
            self.picam2.set_controls({"FrameDurationLimits": (1000, 20000)})
            
            
            time.sleep(2)
            
            
            self.picam2.start()
            
            
            time.sleep(3)
            
            print("Camera initialized successfully")
        except Exception as e:
            print(f"Error initializing camera: {e}")
            self.picam2 = None
            raise Exception("Camera __init__ sequence did not complete")



    def start_camera_stream(self):
        print("Starting camera stream...")
        
        
        if self.picam2 is None:
            print("Camera is not initialized. Retrying initialization...")
            try:
                self._initialize_camera()
            except Exception as e:
                print(f"Unable to initialize camera: {e}")
                return None
        
        self.camera_thread = threading.Thread(target=self._camera_stream_loop)
        self.camera_thread.daemon = True
        self.camera_thread.start()
        return self.camera_thread

    def _run_line_cycle(self, img_bgr, current_time, frame_count, last_frame_time, fps):
        """Run one Mission A line-detect tick. Updates ``line_*`` snapshot fields
        and refreshes the processed / masked preview frames.

        Returns the updated (frame_count, last_frame_time, fps) tuple so the
        outer loop can keep its FPS bookkeeping consistent across modes.
        """
        res_frame, mask, dx, mid_y_px = self.line_detector.detect(img_bgr)

        if mid_y_px is not None:
            self.line_found = True
            self.line_dx_percent = float(dx) if dx is not None else None
            self.line_mid_y_px = int(mid_y_px)
        else:
            self.line_found = False
            self.line_dx_percent = None
            self.line_mid_y_px = None

        if mask is None:
            mask = np.zeros(img_bgr.shape[:2], dtype=np.uint8)
        self._store_mask_frame(cv2.cvtColor(mask, cv2.COLOR_GRAY2RGB))

        # Parallel H-landing-pad detection on the SAME threshold mask the
        # line detector already produced. Lets Mission C decide
        # "land on H" vs "land immediately" the moment line vanishes —
        # without having to switch detection_mode to "threshold" and lose a
        # frame. Used only by Mission C (line+map flow).
        h_circle = self._scan_threshold_circle_in_mask(mask)
        if h_circle is not None:
            self.threshold_circle_found = True
            self.threshold_circle = h_circle
        else:
            self.threshold_circle_found = False
            self.threshold_circle = None

        # Parallel HSV color detection (Mission A line+map only). When the
        # planner enables line_parallel_color_detect (after warmup), also
        # run the circle detector for the active target_color so Mission A
        # can hand off to Mission B the instant the first mission-color
        # circle appears — while still following the line.
        if self.line_parallel_color_detect:
            target = self.target_color if self.target_color in {"red", "blue", "yellow"} else "any"
            try:
                _cres, _cmask, cdx, cdy, ccircle, ccolor = self.detector.detect(img_bgr, target)
            except Exception as color_exc:
                print(f"[Camera] parallel color detect error: {color_exc}")
                ccircle = None
            if ccircle is not None:
                self.target_found = True
                self.target_dx = cdx
                self.target_dy = cdy
                self.target_color_detected = ccolor
                meta = getattr(self.detector, "last_detection_meta", {}) or {}
                self.target_detection_meta = dict(meta)
                self.target_was_tracked = bool(meta.get("was_tracked", False))
                self.target_ellipse_fallback = bool(meta.get("ellipse_fallback", False))
            else:
                self.target_found = False
                self.target_dx = None
                self.target_dy = None
                self.target_color_detected = None
                self.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
                self.target_was_tracked = False
                self.target_ellipse_fallback = False

        frame_count += 1
        if current_time - last_frame_time >= 1.0:
            fps = frame_count
            frame_count = 0
            last_frame_time = current_time

        cv2.putText(
            res_frame,
            f"Mode: LINE | FPS: {fps}",
            (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (255, 255, 255),
            2,
        )
        self._draw_camera_center_marker(res_frame)
        self._store_processed_frame(res_frame)
        self._store_masked_frame(self._build_line_masked_display_frame(mask, dx, mid_y_px, fps=fps))
        return frame_count, last_frame_time, fps

    def _scan_threshold_circle_in_mask(self, mask):
        """Find the largest qualifying circular contour in a binary mask.

        Same circularity + area gate used by ``_run_threshold_cycle``,
        extracted so ``_run_line_cycle`` can run H-pad detection in
        parallel with line follow. Returns ``(cx, cy, radius, area,
        circularity)`` for the best contour, or ``None``.
        """
        if mask is None or len(mask.shape) != 2:
            return None
        contours, _hier = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < THRESHOLD_CIRCLE_MIN_AREA_PX:
                continue
            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0:
                continue
            circularity = 4.0 * math.pi * area / (perimeter * perimeter)
            if circularity < THRESHOLD_CIRCLE_CIRCULARITY:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            if best is None or area > best[3]:
                best = (float(cx), float(cy), float(radius), float(area), float(circularity))
        return best

    def _build_line_masked_display_frame(self, mask, dx_percent, mid_y_px, fps=0):
        if mask is None or len(mask.shape) != 2:
            mask_gray = np.zeros((self.height, self.width), dtype=np.uint8)
        else:
            mask_gray = mask
        display_frame = cv2.cvtColor(mask_gray, cv2.COLOR_GRAY2BGR)
        self._draw_mask_text(display_frame, f"Masked FPS: {fps} | Mode: LINE", (10, 30))
        self._draw_mask_center_marker(display_frame)

        if mid_y_px is not None and dx_percent is not None:
            h, w = display_frame.shape[:2]
            mid_x = int(round(w / 2.0 + (dx_percent / 100.0) * (w / 2.0)))
            mid_x = max(0, min(w - 1, mid_x))
            mid_y_clamped = max(0, min(h - 1, int(mid_y_px)))
            cv2.line(display_frame, (w // 2, h // 2), (mid_x, mid_y_clamped), (255, 255, 255), 3)
            cv2.line(display_frame, (w // 2, h // 2), (mid_x, mid_y_clamped), (0, 0, 0), 1)
            cv2.circle(display_frame, (mid_x, mid_y_clamped), 7, (255, 255, 255), 2)
            cv2.circle(display_frame, (mid_x, mid_y_clamped), 3, (0, 0, 0), -1)
            self._draw_mask_text(
                display_frame,
                f"LINE: dx={dx_percent:.1f}% mid_y={mid_y_px}",
                (10, 60),
                scale=0.6,
            )
        return display_frame

    def _run_threshold_cycle(self, img_bgr, current_time, frame_count, last_frame_time, fps):
        """Mission A threshold-wait tick.

        Build the grayscale binary mask exactly like ``line_detector`` does
        (same gray threshold), then scan for the FIRST contour that looks
        like a circle (area + circularity gate). Updates
        ``self.threshold_circle_found`` / ``self.threshold_circle`` so the
        planner can pick up the transition without re-running detection.
        """
        gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
        _ret, mask = cv2.threshold(
            gray,
            self.line_detector.gray_threshold,
            255,
            cv2.THRESH_BINARY,
        )

        contours, _hier = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < THRESHOLD_CIRCLE_MIN_AREA_PX:
                continue
            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0:
                continue
            circularity = 4.0 * math.pi * area / (perimeter * perimeter)
            if circularity < THRESHOLD_CIRCLE_CIRCULARITY:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            if best is None or area > best[3]:
                best = (float(cx), float(cy), float(radius), float(area), float(circularity))

        if best is not None:
            self.threshold_circle_found = True
            self.threshold_circle = best
        else:
            self.threshold_circle_found = False
            self.threshold_circle = None

        self._store_mask_frame(cv2.cvtColor(mask, cv2.COLOR_GRAY2RGB))

        frame_count += 1
        if current_time - last_frame_time >= 1.0:
            fps = frame_count
            frame_count = 0
            last_frame_time = current_time

        display = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        self._draw_mask_text(display, f"Masked FPS: {fps} | Mode: THRESHOLD", (10, 30))
        self._draw_mask_center_marker(display)
        if best is not None:
            cx, cy, radius, area, circ = best
            cv2.circle(display, (int(cx), int(cy)), int(radius) + 2, (255, 255, 255), 3)
            cv2.circle(display, (int(cx), int(cy)), int(radius), (0, 0, 0), 2)
            cv2.circle(display, (int(cx), int(cy)), 5, (255, 255, 255), -1)
            self._draw_mask_text(
                display,
                f"CIRCLE: area={int(area)} circ={circ:.2f}",
                (10, 60),
                scale=0.6,
            )
        self._store_processed_frame(display)
        self._store_masked_frame(display.copy())
        return frame_count, last_frame_time, fps

    def _camera_stream_loop(self):
        frame_count = 0
        last_frame_time = time.time()
        last_detect_time = 0.0
        detect_interval = 1.0 / max(1, DETECT_FPS)
        line_detect_interval = 1.0 / max(1, LINE_DETECT_FPS)
        fps = 0

        while self.running:
            try:
                if self.picam2 is None:
                    print("Camera unavailable. Creating an empty frame...")
                    empty_frame = np.zeros((720, 1280, 3), dtype=np.uint8)
                    self.target_found = False
                    self.target_dx = None
                    self.target_dy = None
                    self.target_color_detected = None
                    self.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
                    self.target_was_tracked = False
                    self.target_ellipse_fallback = False
                    self._update_centering_status()
                    centering_text, centering_color = self._format_centering_status_line()
                    cv2.putText(empty_frame, "Camera unavailable", (50, 360),
                                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
                    cv2.putText(empty_frame, centering_text, (10, 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, centering_color, 2)
                    self._draw_camera_center_marker(empty_frame)
                    self._store_processed_frame(empty_frame)

                    masked_empty_frame = np.zeros((720, 1280, 3), dtype=np.uint8)
                    self._draw_mask_text(masked_empty_frame, "Camera unavailable", (50, 360), scale=1.0)
                    self._draw_mask_text(masked_empty_frame, centering_text, (10, 60))
                    self._draw_mask_center_marker(masked_empty_frame)
                    self._store_masked_frame(masked_empty_frame)
                    time.sleep(1)
                    continue

                # PiCamera2 with format "RGB888" actually returns BGR-ordered
                # arrays, which matches what OpenCV/HSV detection expects.
                img_bgr = self.picam2.capture_array()

                current_time = time.time()

                # Video recording mode: encoder writes raw camera output to
                # disk directly; this Python loop only needs to push a frame
                # to the web preview so the operator can see what is being
                # recorded. Skip ALL detection, masking, overlay drawing,
                # centering bookkeeping, detect-logging.
                if self.recording_only:
                    self._store_processed_frame(img_bgr)
                    time.sleep(0.03)
                    continue

                if self.detection_mode == DETECTION_MODE_LINE:
                    if (current_time - last_detect_time) >= line_detect_interval:
                        frame_count, last_frame_time, fps = self._run_line_cycle(
                            img_bgr, current_time, frame_count, last_frame_time, fps,
                        )
                        last_detect_time = current_time
                    time.sleep(0.01)
                    continue

                if self.detection_mode == DETECTION_MODE_THRESHOLD:
                    if (current_time - last_detect_time) >= line_detect_interval:
                        frame_count, last_frame_time, fps = self._run_threshold_cycle(
                            img_bgr, current_time, frame_count, last_frame_time, fps,
                        )
                        last_detect_time = current_time
                    time.sleep(0.01)
                    continue

                should_detect = (current_time - last_detect_time) >= detect_interval

                if should_detect:
                    target = self.target_color if self.target_color in {"red", "blue", "yellow"} else "any"
                    res_frame, mask, dx, dy, circle, color = self.detector.detect(img_bgr, target)

                    if circle is not None:
                        self.target_found = True
                        self.target_dx = dx
                        self.target_dy = dy
                        self.target_color_detected = color
                        meta = getattr(self.detector, "last_detection_meta", {}) or {}
                        self.target_detection_meta = dict(meta)
                        self.target_was_tracked = bool(meta.get("was_tracked", False))
                        self.target_ellipse_fallback = bool(meta.get("ellipse_fallback", False))
                        if self._detect_logger is not None:
                            self._detect_log_frame_counter += 1
                            if self._detect_log_frame_counter >= DETECT_LOG_EVERY_N_FRAMES:
                                self._detect_log_frame_counter = 0
                                try:
                                    self._detect_logger.log(
                                        color=color,
                                        circle=circle,
                                        dx=dx,
                                        dy=dy,
                                        ellipse_fallback=meta.get("ellipse_fallback", False),
                                        was_tracked=meta.get("was_tracked", False),
                                        frame_size=(img_bgr.shape[1], img_bgr.shape[0]),
                                    )
                                except Exception as log_exc:
                                    print(f"DetectLogger error: {log_exc}")
                    else:
                        self.target_found = False
                        self.target_dx = None
                        self.target_dy = None
                        self.target_color_detected = None
                        self.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
                        self.target_was_tracked = False
                        self.target_ellipse_fallback = False

                    self._update_centering_status()

                    if mask is None:
                        mask = np.zeros(img_bgr.shape[:2], dtype=np.uint8)
                    self._store_mask_frame(cv2.cvtColor(mask, cv2.COLOR_GRAY2RGB))

                    frame_count += 1
                    if current_time - last_frame_time >= 1.0:
                        fps = frame_count
                        frame_count = 0
                        last_frame_time = current_time

                    cv2.putText(res_frame, f"Processing FPS: {fps} | Color: {self.target_color.upper()}", (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                    centering_text, centering_color = self._format_centering_status_line()
                    cv2.putText(res_frame, centering_text, (10, 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, centering_color, 2)
                    self._draw_camera_center_marker(res_frame)
                    self._store_processed_frame(res_frame)
                    self._store_masked_frame(
                        self._build_masked_display_frame(
                            mask,
                            circle,
                            color,
                            dx,
                            dy,
                            img_bgr.shape,
                            fps=fps,
                        )
                    )
                    last_detect_time = current_time

                time.sleep(0.01)

            except Exception as e:
                print(f"Camera error: {e}")
                time.sleep(1)

    def _placeholder_frame(self, text, color=(255, 255, 255)):
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(frame, text, (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)
        self._draw_camera_center_marker(frame)
        return frame

    def gen_processed_frames(self):
        stream_interval = self._stream_interval(MAIN_STREAM_FPS)
        while self.running:
            try:
                frame = self._copy_latest_frame("processed_frame")
                if frame is None:
                    frame = self._placeholder_frame("Waiting for camera...")
                ret, buffer = self._encode_jpeg(frame)
                if ret:
                    yield self._mjpeg_frame(buffer)
            except Exception as e:
                print(f"Error streaming frame: {e}")
                ret, buffer = self._encode_jpeg(self._placeholder_frame(f"Stream error: {e}", (0, 0, 255)))
                if ret:
                    yield self._mjpeg_frame(buffer)
            time.sleep(stream_interval)

    def gen_web_frames(self):
        if getattr(self, "web_stream_mode", WEB_STREAM_MODE_NORMAL) == WEB_STREAM_MODE_MASKED:
            return self.gen_masked_frames()
        return self.gen_processed_frames()

    def gen_masked_frames(self):
        """Generator for the main web stream in masked mode."""
        stream_interval = self._stream_interval(MAIN_STREAM_FPS)
        while self.running:
            try:
                frame = self._copy_latest_frame("masked_frame")
                if frame is None:
                    frame = np.zeros((480, 640, 3), dtype=np.uint8)
                    self._draw_mask_text(frame, "Waiting for mask...", (150, 240), scale=1.0)
                    self._draw_mask_center_marker(frame)

                ret, buffer = self._encode_jpeg(frame)
                if ret:
                    yield self._mjpeg_frame(buffer)
            except Exception as e:
                print(f"gen_masked_frames error: {e}")
            time.sleep(stream_interval)
    
    def gen_hsv_frames(self):
        """Generator for the mask/HSV video stream"""
        stream_interval = self._stream_interval(MASK_STREAM_FPS)
        while self.running:
            try:
                frame = self._copy_latest_frame("hsv_mask_frame")
                if frame is None:
                    frame = np.zeros((480, 640, 3), dtype=np.uint8)
                    cv2.putText(frame, "Waiting for mask...", (150, 240),
                                cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)

                ret, buffer = self._encode_jpeg(frame)
                if ret:
                    yield self._mjpeg_frame(buffer)
            except Exception as e:
                print(f"gen_hsv_frames error: {e}")
            time.sleep(stream_interval)
    
    def start_video_recording(self, output_path, bitrate=10_000_000):
        """Start writing the live PiCamera stream into ``output_path`` (.h264).

        Uses Picamera2's hardware H.264 encoder, multiplexed off the same
        main stream the detect/preview loop already consumes — no extra
        config reload, no second capture path. Safe no-op if picamera2
        encoder support is missing (dev box) or the camera failed to
        initialise.
        """
        if self.picam2 is None:
            print("[VIDEO] Camera not initialized; recording skipped.")
            return False
        if not _PICAMERA2_RECORDING_AVAILABLE:
            print("[VIDEO] picamera2.encoders missing on this system; recording skipped.")
            return False
        if getattr(self, "_video_encoder", None) is not None:
            print("[VIDEO] Recording already active; ignoring start request.")
            return False

        try:
            os.makedirs(os.path.dirname(output_path), exist_ok=True)
            self._video_file_handle = open(output_path, "wb")
            output = FileOutput(self._video_file_handle)
            encoder = H264Encoder(bitrate=int(bitrate))
            self.picam2.start_encoder(encoder, output)
            self._video_encoder = encoder
            self._video_output_path = output_path
            print(f"[VIDEO] Recording started -> {output_path}")
            return True
        except Exception as exc:
            print(f"[VIDEO] Failed to start recording: {exc}")
            self._video_encoder = None
            self._video_output_path = None
            handle = getattr(self, "_video_file_handle", None)
            if handle is not None:
                try:
                    handle.close()
                except Exception:
                    pass
                self._video_file_handle = None
            return False

    def stop_video_recording(self):
        """Stop the active video recording, flush + close the output file."""
        if getattr(self, "_video_encoder", None) is None:
            return False
        try:
            self.picam2.stop_encoder()
        except Exception as exc:
            print(f"[VIDEO] stop_encoder error: {exc}")
        finally:
            self._video_encoder = None

        handle = getattr(self, "_video_file_handle", None)
        if handle is not None:
            try:
                handle.close()
            except Exception:
                pass
            self._video_file_handle = None

        path = getattr(self, "_video_output_path", None)
        if path:
            print(f"[VIDEO] Recording stopped -> {path}")
        self._video_output_path = None
        return True

    def stop(self):
        self.running = False
        self.stop_local_preview()
        self.stop_video_recording()
        if self.camera_thread and self.camera_thread.is_alive():
            self.camera_thread.join(timeout=1)
        if self.picam2 is not None:
            self.picam2.close()
        print("Camera stopped")
