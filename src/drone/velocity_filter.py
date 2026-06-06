"""Moving-average filter for centering velocity commands.

Extracted from ``DroneController`` (the inline ``MA_ROLL/MA_PITCH/MA_YAW``
deques + ``calculate_ma``). Behavior is identical: a fixed-length running
mean. Pulling it out makes it unit-testable on a PC without any drone.
"""

import collections


class MovingAverageFilter:
    def __init__(self, maxlen=10):
        self.maxlen = int(maxlen)
        self._buffer = collections.deque(maxlen=self.maxlen)

    def append(self, value):
        self._buffer.append(value)
        return self.value()

    def value(self):
        if not self._buffer:
            return 0
        return sum(self._buffer) / len(self._buffer)

    def clear(self):
        self._buffer.clear()

    def __len__(self):
        return len(self._buffer)
