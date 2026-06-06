"""Flask + Socket.IO web preview (UI layer).

Not a layer of the 3-layer flight stack -- a consumer of both ``VisionAPI``
(frames + centering status + target color) and ``DroneAPI`` (land command).
It holds no CameraManager / Vehicle / Mission references (markdown/ARCHITECTURE.md E.5).
"""

import os
import threading

from flask import Flask, Response, render_template
from flask_socketio import SocketIO

from src.config.centering import DEFAULT_CENTERING_THRESHOLD_PERCENT
from src.ui.config import WEB_HOST, WEB_PORT
from src.ui.access_log_filters import suppress_centering_status_access_logs
from src.mission.high_level_command import land


class WebServer:
    def __init__(self, vision_api, drone_api=None):
        self.vision = vision_api
        self.drone = drone_api

        base_dir = os.path.dirname(os.path.abspath(__file__))
        self.app = Flask(__name__,
                         template_folder=os.path.join(base_dir, '../../templates'),
                         static_folder=os.path.join(base_dir, '../../static'))

        self.socketio = SocketIO(self.app, cors_allowed_origins="*")
        self.server_thread = None
        suppress_centering_status_access_logs()

        self._setup_routes()
        self._setup_socketio_events()

    def _setup_routes(self):
        @self.app.route('/')
        def index():
            return render_template('index.html')

        @self.app.route('/video_feed')
        def video_feed():
            return Response(self.vision.gen_web_frames(),
                            mimetype='multipart/x-mixed-replace; boundary=frame')

        @self.app.route('/mask_feed')
        def mask_feed():
            return Response(self.vision.gen_hsv_frames(),
                            mimetype='multipart/x-mixed-replace; boundary=frame')

        @self.app.route('/change_target/<color>')
        def change_target(color):
            self.vision.set_target_color(color)
            return {"status": "success", "new_color": color}

        @self.app.route('/centering_status')
        def centering_status():
            status = self.vision.get_centering_status()
            if status is not None:
                return status
            return {
                "status": "no_target",
                "success": False,
                "dx": None,
                "dy": None,
                "color": None,
                "centered_frame_count": 0,
                "stable_frames_required": 2,
                "threshold_percent": DEFAULT_CENTERING_THRESHOLD_PERCENT,
            }

    def _setup_socketio_events(self):
        @self.socketio.on('connect')
        def handle_connect():
            print('Client connected')
            self.socketio.emit('drone_data', {
                'status': "Connected to drone server",
                'angle': "N/A",
                'deltaX': "N/A",
                'deltaY': "N/A",
            })

        @self.socketio.on('disconnect')
        def handle_disconnect():
            print('Client disconnected')

        @self.socketio.on('land_drone')
        def handle_land():
            print('Received landing command from web UI')
            if self.drone:
                threading.Thread(target=lambda: self.drone.command(land())).start()

        @self.socketio.on('return_home')
        def handle_return_home():
            # Return-home is not implemented for the line/map mission; Mission C
            # already flies the drone back along the line. Treat the button as a
            # safe land request so the UI control still does something sane.
            print('Received return-home command from web UI -> landing')
            if self.drone:
                threading.Thread(target=lambda: self.drone.command(land())).start()

    def start_server(self, host=WEB_HOST, port=WEB_PORT):
        if self.server_thread is not None and self.server_thread.is_alive():
            print("Server is already running")
            return self.server_thread

        print(f"Starting Flask server on port {port}...")
        self.server_thread = threading.Thread(
            target=lambda: self.socketio.run(self.app, host=host, port=port, debug=False, use_reloader=False)
        )
        self.server_thread.daemon = True
        self.server_thread.start()

        print(f"Flask server started at http://{host}:{port}")
        print("Open the web interface in a browser at:")
        print(f"http://localhost:{port} or http://127.0.0.1:{port}")
        return self.server_thread

    def stop_server(self):
        if self.server_thread and self.server_thread.is_alive():
            print("Flask server will stop when the program exits")
