# GitHub and Web Reference Links

Use this file as a quick reference for AI agents working on this codebase. Prefer these primary sources over blog posts or forum snippets, especially when touching camera processing, Pixhawk communication, MAVLink messages, DroneKit behavior, GPIO servos, or the optional Flask web UI.

Before changing safety-critical behavior, read the local project rules first:

- `markdown/AGENTS.md`
- `markdown/PROJECT_CONTEXT.md`
- `markdown/ARCHITECTURE.md`
- `markdown/AI_RULES.md`
- `markdown/DEBUG_NOTES.md`
- `markdown/TODO.md`

The plain-language codebase walkthrough in this checkout is `CODEBASE_SUMMARY_7.txt`.

## Flight Control, MAVLink, and Pixhawk

- MAVLink documentation: https://mavlink.io/en/
- MAVLink common message reference: https://mavlink.io/en/messages/common.html
- MAVLink GitHub: https://github.com/mavlink/mavlink
- pymavlink GitHub: https://github.com/ArduPilot/pymavlink
- ArduPilot documentation: https://ardupilot.org/
- ArduPilot Copter documentation: https://ardupilot.org/copter/
- ArduPilot Guided mode documentation: https://ardupilot.org/copter/docs/ac2_guidedmode.html
- ArduPilot SITL documentation: https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html
- ArduPilot optical-flow setup: https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html
- ArduPilot rangefinder documentation: https://ardupilot.org/copter/docs/common-rangefinder-landingpage.html
- ArduPilot GitHub: https://github.com/ArduPilot/ardupilot
- DroneKit-Python documentation: https://dronekit-python.readthedocs.io/en/latest/
- ArduPilot DroneKit-Python notes: https://ardupilot.org/dev/docs/dronekit-python.html
- DroneKit-Python GitHub: https://github.com/dronekit/dronekit-python
- Pixhawk overview in ArduPilot docs: https://ardupilot.org/copter/docs/common-pixhawk-overview.html

## Raspberry Pi 5, Camera, and GPIO

- Raspberry Pi documentation: https://www.raspberrypi.com/documentation/
- Raspberry Pi camera documentation: https://www.raspberrypi.com/documentation/accessories/camera.html
- Picamera2 GitHub: https://github.com/raspberrypi/picamera2
- Picamera2 manual PDF: https://datasheets.raspberrypi.com/camera/picamera2-manual.pdf
- Raspberry Pi GPIO documentation: https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio
- RPi.GPIO PyPI: https://pypi.org/project/RPi.GPIO/
- RPi.GPIO project page: https://sourceforge.net/projects/raspberry-gpio-python/

## Computer Vision and Numeric Processing

- OpenCV documentation: https://docs.opencv.org/
- OpenCV Python tutorials: https://docs.opencv.org/4.x/d6/d00/tutorial_py_root.html
- OpenCV GitHub: https://github.com/opencv/opencv
- NumPy documentation: https://numpy.org/doc/
- NumPy GitHub: https://github.com/numpy/numpy
- Matplotlib documentation: https://matplotlib.org/stable/
- Matplotlib GitHub: https://github.com/matplotlib/matplotlib

## Web UI and Local Debug Interfaces

- Flask documentation: https://flask.palletsprojects.com/
- Flask GitHub: https://github.com/pallets/flask
- Flask-SocketIO documentation: https://flask-socketio.readthedocs.io/
- Flask-SocketIO GitHub: https://github.com/miguelgrinberg/Flask-SocketIO
- Socket.IO documentation: https://socket.io/docs/
- Socket.IO GitHub: https://github.com/socketio/socket.io
- Bootstrap 5.2 documentation: https://getbootstrap.com/docs/5.2/getting-started/introduction/
- Bootstrap GitHub: https://github.com/twbs/bootstrap

## Python Runtime, Testing, and Supporting Libraries

- Python argparse documentation: https://docs.python.org/3/library/argparse.html
- Python threading documentation: https://docs.python.org/3/library/threading.html
- Python unittest documentation: https://docs.python.org/3/library/unittest.html
- Python compileall documentation: https://docs.python.org/3/library/compileall.html
- simple-pid documentation: https://simple-pid.readthedocs.io/
- simple-pid GitHub: https://github.com/m-lundberg/simple-pid

## Practical Lookup Notes

- For movement commands, velocity messages, mode changes, takeoff, landing, arming, failsafe, optical-flow readiness, and rangefinder behavior, start with ArduPilot, MAVLink, pymavlink, and DroneKit primary sources.
- For camera startup, local preview, frame capture, and Pi-specific display issues, start with Picamera2, Raspberry Pi camera docs, and OpenCV docs.
- For browser preview behavior, use Flask, Flask-SocketIO, Socket.IO, and Bootstrap docs. The web UI is optional in the current runtime; local OpenCV preview is the default display path.
- For dependency failures on non-Pi development machines, check the docs for `picamera2`, `RPi.GPIO`, `flask`, `flask-socketio`, `opencv-python`, `numpy`, `matplotlib`, and `simple-pid`.
