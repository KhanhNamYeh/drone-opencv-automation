"""
VehicleState enum module.
Defines the possible states of the vehicle during operation.
"""
"""
VehicleState enum module.
Defines possible vehicle states during operation.
"""

class VehicleState:
    """
    Enum-like class defining the possible states of a drone vehicle.
    """
    """
    Enum-like class defining possible drone states.
    """
    preFlight = "preFlight"  # Vehicle is not initialized with DroneKit yet 
                              
    landed = "landed"        # Vehicle is landed and armed
                              
    takeoff = "takeoff"      # Vehicle is taking off
                              
    auto = "auto"            # Vehicle is in autonomous flight
                              
    manual = "manual"        # Vehicle is controlled manually
                              
    landing = "landing"      # Vehicle is landing
                              
