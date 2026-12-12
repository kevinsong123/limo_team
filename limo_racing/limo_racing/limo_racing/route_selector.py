"""Pure route-switching policy; no ROS dependencies.

The local planner is continuously responsible for obstacle safety. Its FOLLOW
means the near-term global line is collision-free in the current costmap.
DETOUR means the line is blocked and an alternative path was produced.
The controller still rejects stale observations and unsafe rollouts.
"""


class RouteSelector:
    def __init__(self, clear_frames=3, rejoin_distance=0.40):
        if clear_frames < 1 or rejoin_distance <= 0:
            raise ValueError('invalid route switch parameters')
        self.clear_frames = clear_frames
        self.rejoin_distance = rejoin_distance
        self.active = 'GLOBAL'
        self._consecutive_clear = 0

    def reset(self):
        self.active = 'GLOBAL'
        self._consecutive_clear = 0

    def update(self, local_kind, distance_to_global):
        """Return GLOBAL or LOCAL for one *fresh, successful* local-plan frame."""
        if local_kind.startswith('DETOUR'):
            self.active = 'LOCAL'
            self._consecutive_clear = 0
        elif local_kind == 'FOLLOW':
            if self.active == 'LOCAL':
                if distance_to_global <= self.rejoin_distance:
                    self._consecutive_clear += 1
                else:
                    self._consecutive_clear = 0
                if self._consecutive_clear >= self.clear_frames:
                    self.active = 'GLOBAL'
                    self._consecutive_clear = 0
        else:
            raise ValueError('local planner did not provide a valid route')
        return self.active
