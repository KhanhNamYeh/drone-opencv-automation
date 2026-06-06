"""Backward-compatibility shim.

The constants were split per layer (markdown/ARCHITECTURE.md section C):
  - drone/PID/timeouts -> ``src.drone.config``
  - camera/detector/stream -> ``src.vision.config``
  - mission/planner tunables -> ``src.mission.config``
  - GPIO pins -> ``src.hardware.config``
  - web bind -> ``src.ui.config``

New code should import from those per-layer modules. This module re-exports
them so existing ``from src.config.constants import X`` call sites keep
working during/after the migration. Duplicated names (e.g.
``NO_MEASURED_MOVEMENT_TIMEOUT_S``, ``THRESHOLD_CIRCLE_*``) share identical
values across layers, so star-import order is irrelevant.
"""

from src.drone.config import *        # noqa: F401,F403
from src.vision.config import *       # noqa: F401,F403
from src.hardware.config import *     # noqa: F401,F403
from src.ui.config import *           # noqa: F401,F403
from src.mission.config import *      # noqa: F401,F403
