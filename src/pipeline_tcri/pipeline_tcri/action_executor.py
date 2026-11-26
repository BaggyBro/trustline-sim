"""Turns a decided action into a speed command for the pipe follower.

Kept free of ROS imports so it can be unit-tested on its own.

  CONTINUE     cruise speed
  SLOW         reduced speed until the next decision
  STOP_RESCAN  stop for `rescan_pause_ns`, then cruise again
  RETREAT      reverse until the rover has backed up `retreat_distance_m`,
               then cruise again
"""

DEFAULT_SPEED_FOR_ACTION = {
    'CONTINUE': 1.0,
    'SLOW': 0.3,
    'STOP_RESCAN': 0.0,
    'RETREAT': -0.3,
}


class ActionExecutor:
    def __init__(self, speed_for_action=None, retreat_distance_m=0.3,
                 rescan_pause_ns=2_000_000_000):
        self.speed_for_action = dict(speed_for_action or DEFAULT_SPEED_FOR_ACTION)
        self.retreat_distance_m = float(retreat_distance_m)
        self.rescan_pause_ns = int(rescan_pause_ns)
        self.retreat_start_x = None
        self.rescan_until_ns = None

    def speed_for(self, action):
        return float(self.speed_for_action.get(action, self.speed_for_action['CONTINUE']))

    def start(self, action, rover_x, now_ns):
        """Begin executing `action`; returns the speed scale to publish now."""
        self.retreat_start_x = None
        self.rescan_until_ns = None
        if action == 'RETREAT' and rover_x is not None:
            self.retreat_start_x = float(rover_x)
        elif action == 'STOP_RESCAN':
            self.rescan_until_ns = int(now_ns) + self.rescan_pause_ns
        return self.speed_for(action)

    def on_odom(self, rover_x):
        """Returns the cruise speed once a retreat has covered its distance, else None."""
        if self.retreat_start_x is None:
            return None
        if self.retreat_start_x - float(rover_x) >= self.retreat_distance_m:
            self.retreat_start_x = None
            return self.speed_for('CONTINUE')
        return None

    def on_tick(self, now_ns):
        """Returns the cruise speed once a rescan pause has elapsed, else None."""
        if self.rescan_until_ns is None or int(now_ns) < self.rescan_until_ns:
            return None
        self.rescan_until_ns = None
        return self.speed_for('CONTINUE')
