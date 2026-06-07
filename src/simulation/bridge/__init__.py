"""Bridge: run the REAL src/ mission planner inside the Pygame simulator.

The simulator (``src/simulation/``) and the production code (``src/``) share the
same 3-layer gateway idea but have different contracts. These adapters expose
the simulator's ``Engine`` through the *production* gateway surfaces so the real
``src.mission.detect_mission.DetectMissionPlanner`` (driving the real
``VisionAPI``/``DroneAPI``) can fly in the sim with zero changes:

    SimCamera(engine)     -> wrapped by src.vision.api.VisionAPI
    SimController(engine)  -> wrapped by src.drone.api.DroneAPI

See run_mission.py for wiring.
"""
