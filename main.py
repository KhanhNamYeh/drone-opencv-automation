"""
Main entry point for the autonomous drone control system.
Handles command-line arguments and starts the selected mission.
"""

import argparse
import sys
import os


sys.path.append(os.path.abspath(os.path.dirname(__file__)))

from src.mission.runner import Mission
from src.config.constants import DEFAULT_ALTITUDE


def parse_arguments(argv=None):
    """Parse command-line arguments.

    Bare keyword positionals are accepted as shortcuts: ``line`` -> --use-line,
    ``map`` -> --auto-mode map, ``video`` -> --video (e.g. ``python main.py line map``).
    """
    if argv is None:
        argv = sys.argv[1:]

    # Promote bare keyword positionals (line/map/video) into their flags.
    # A token immediately following a value-taking flag is left as-is so it is
    # not mistaken for a keyword shortcut (e.g. ``--auto-mode map``).
    flags_taking_value = {"--scale", "--altitude", "--baud", "--fc",
                          "--stream-mode", "--auto-mode", "--mission"}
    processed = []
    skip_next_token = False
    for token in argv:
        if skip_next_token:
            processed.append(token)
            skip_next_token = False
            continue
        if token in flags_taking_value:
            processed.append(token)
            skip_next_token = True
            continue
        if token.lower() == "line":
            processed.append("--use-line")
        elif token.lower() == "map":
            processed.extend(["--auto-mode", "map"])
        elif token.lower() == "video":
            processed.append("--video")
        else:
            processed.append(token)

    parser = argparse.ArgumentParser(description='Autonomous drone control system')

    parser.add_argument('stream_mode_positional', nargs='?', choices=['normal', 'masked'],
                    help='Web stream mode shortcut. Use "masked" for black/white masked /video_feed.')
    parser.add_argument('--mission', type=str, default='cam',
                      help='Mission type (default: cam)')
    parser.add_argument('--stream-mode', choices=['normal', 'masked'], default=None,
                    help='Web stream mode for /video_feed (default: normal)')
    parser.add_argument('--use-line', action='store_true',
                    help='Mission A bám line trắng cho tới khi line rời nửa trên màn hình. Bare keyword "line" cũng bật cờ này (e.g. "python main.py line").')
    parser.add_argument('--fc', type=str, default='/dev/ttyAMA0',
                      help='Flight controller address (default: /dev/ttyAMA0)')
    parser.add_argument('--baud', type=int, default=115200,
                      help='Baud rate (default: 115200)')
    parser.add_argument('--simulation', action='store_true',
                      help='Run in simulation mode')
    parser.add_argument('--altitude', type=float, default=DEFAULT_ALTITUDE,
                      help=f'Takeoff altitude (default: {DEFAULT_ALTITUDE} m)')
    parser.add_argument('--scale', type=float, default=1.0,
                    help='Scale factor for distances, altitude, and speed (for example: 0.5 for half scale)')
    parser.add_argument('--auto-mode', choices=['simple', 'map'], default='simple',
                    help='Autonomous planner mode for the cam mission (default: simple). '
                         'Bare keyword "map" also works as shortcut (e.g. "python main.py map").')
    parser.add_argument('--video', action='store_true',
                    help='Recording-only session: force web preview + manual control, '
                         'write the live PiCamera stream to camera.h264, and skip ALL '
                         'image processing (no detect, no overlay). Bare keyword "video" '
                         'also enables this (e.g. "python main.py video").')
    args = parser.parse_args(processed)
    args.stream_mode = args.stream_mode or args.stream_mode_positional or 'normal'
    return args


def main():
    """Start the selected mission."""
    args = parse_arguments()

    try:
        print("=== Autonomous drone control system ===")
        print(f"Mission: {args.mission}")
        print(f"FC address: {args.fc}")
        print(f"Baud rate: {args.baud}")
        print(f"Simulation mode: {'On' if args.simulation else 'Off'}")
        print(f"Takeoff altitude: {args.altitude}m")
        print(f"Map scale: {args.scale}")
        print(f"Autonomous mode: {args.auto_mode}")
        print(f"Web stream mode: {args.stream_mode}")
        print(f"Mission A line guide: {'On' if args.use_line else 'Off (first-color circle trigger)'}")
        print(f"Video recording: {'On (web+manual forced, no image processing)' if args.video else 'Off'}")
        print("======================================")

        if args.mission in ['cam']:
            mission = Mission()
            mission.start(
                fc_address=args.fc,
                baud_rate=args.baud,
                simulation=args.simulation,
                altitude=args.altitude,
                scale=args.scale,
                auto_mode=args.auto_mode,
                stream_mode=args.stream_mode,
                use_line=args.use_line,
                video=args.video,
            )
        else:
            print(f"Unsupported mission: {args.mission}")
            print("Available missions: cam")
            sys.exit(1)

    except KeyboardInterrupt:
        print("\nProgram interrupted by user.")
    except Exception as e:
        print(f"Error in main program: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("Program ended.")


if __name__ == "__main__":
    main()
