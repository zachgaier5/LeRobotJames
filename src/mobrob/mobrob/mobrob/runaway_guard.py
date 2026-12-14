"""Runaway cut-off for one wheel's speed loop (plain class, no ROS, unit-tested).

Why: wheel_control reads the encoders in Python (gpiozero). When the Pi is overloaded or
browning out it misses encoder edges, the speed PID sees a wrong speed, and its integral
can drive the motor to full power in either direction (2026-12-10: car shot backwards at
~44 cm/s while the follower was limited to 5 cm/s).

The guard trips when one of these lasts long enough:
  overspeed   |measured| > overspeed                                     for trip_time
  wrong way   target and measured have opposite signs, both clearly
              non-zero (|target| > wrong_way_min_target, |measured| > wrong_way_speed)
                                                                         for trip_time
  not idle    target == 0 but |measured| > idle_speed                    for trip_time
  saturated   |motor command| >= saturation (encoders not seeing motion?) for saturation_time
  no motion   |motor command| >= stall_command but |measured| < stall_speed for stall_time
              (dead/unplugged encoder or motor: 2026-12-10 right encoder read 0 while its
              motor command sat at 73-100 %)
Once tripped it stays tripped (latched) until the node is restarted.
"""


class RunawayGuard:
    def __init__(self, overspeed=0.35, wrong_way_speed=0.06, wrong_way_min_target=0.02,
                 idle_speed=0.10, trip_time=0.3, saturation=0.95, saturation_time=1.0,
                 stall_command=0.5, stall_speed=0.02, stall_time=1.0):
        self.overspeed = overspeed
        self.wrong_way_speed = wrong_way_speed
        self.wrong_way_min_target = wrong_way_min_target
        self.idle_speed = idle_speed
        self.trip_time = trip_time
        self.saturation = saturation
        self.saturation_time = saturation_time
        self.stall_command = stall_command
        self.stall_speed = stall_speed
        self.stall_time = stall_time
        self.timers = {'overspeed': 0.0, 'wrong way': 0.0, 'not idle': 0.0, 'saturated': 0.0,
                       'no motion': 0.0}
        self.tripped = None  # reason string once tripped

    def update(self, target, measured, command, dt):
        """Feed one control step. Returns the trip reason (str) once tripped, else None."""
        if self.tripped:
            return self.tripped
        conditions = {
            'overspeed': abs(measured) > self.overspeed,
            'wrong way': (target * measured < 0 and abs(target) > self.wrong_way_min_target
                          and abs(measured) > self.wrong_way_speed),
            'not idle': target == 0 and abs(measured) > self.idle_speed,
            'saturated': abs(command) >= self.saturation,
            'no motion': abs(command) >= self.stall_command and abs(measured) < self.stall_speed,
        }
        limits = {'saturated': self.saturation_time, 'no motion': self.stall_time}
        for name, active in conditions.items():
            self.timers[name] = self.timers[name] + dt if active else 0.0
            limit = limits.get(name, self.trip_time)
            if self.timers[name] >= limit:
                self.tripped = (f'{name} for {self.timers[name]:.2f} s '
                                f'(target {target:+.3f} m/s, measured {measured:+.3f} m/s, '
                                f'command {command:+.2f})')
                return self.tripped
        return None
