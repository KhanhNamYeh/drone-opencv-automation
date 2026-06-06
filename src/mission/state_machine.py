"""Mission stage enumeration + pure transition helpers (Mission layer).

The detect mission runs a three-phase A -> B -> C flow; within Mission B each
target goes through SEARCH_FORWARD -> TARGET_ACQUIRE -> CENTERING. These stage
names are factored here (markdown/ARCHITECTURE.md B.2) so logs/tests share one
vocabulary. The transitions themselves are simple and live in the planner; this
module is intentionally pure (no drone/vision imports) so it is unit-testable.
"""

from enum import Enum


class MissionStage(str, Enum):
    TAKEOFF_WAIT = "TAKEOFF_WAIT"
    MISSION_A = "MISSION_A"
    SEARCH_FORWARD = "SEARCH_FORWARD"
    TARGET_ACQUIRE = "TARGET_ACQUIRE"
    CENTERING = "CENTERING"
    POST_CENTERING_HOLD = "POST_CENTERING_HOLD"
    NEXT_COLOR = "NEXT_COLOR"
    MISSION_B_MAP = "MISSION_B_MAP"
    MISSION_C = "MISSION_C"
    LANDING = "LANDING"


# Centering-loop outcomes (shared with mission.centering action tokens).
CENTER_LAND = "LAND"
CENTER_ABORT = "ABORT_LAND"
CENTER_CONTINUE = "CONTINUE"


def next_color_index(current_index, total):
    """Return the next color index, or None when the sequence is exhausted."""
    nxt = current_index + 1
    return nxt if nxt < total else None
