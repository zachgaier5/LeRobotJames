"""Encoder-based finite moves, independent of ROS and terminal handling."""

import math


KEY_MOVES = {
    'up': ('line', 1), 'w': ('line', 1),
    'down': ('line', -1), 's': ('line', -1),
    'left': ('pivot', 1), 'a': ('pivot', 1),
    'right': ('pivot', -1), 'd': ('pivot', -1),
}


class StepController:
    """Run bounded moves, replacing the active target whenever a key is pressed."""

    def __init__(self, wheel_width=0.151, step_distance=0.05, turn_angle=math.pi / 12,
                 linear_speed=0.05, angular_speed=0.5, max_wheel_speed=0.15,
                 encoder_timeout=0.5, motion_timeout=5.0):
        """Configure nominal geometry, step size, speeds, and timeouts."""
        values = [wheel_width, step_distance, turn_angle, linear_speed, angular_speed,
                  max_wheel_speed, encoder_timeout, motion_timeout]
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError('All movement settings must be finite and positive')
        self.wheel_width = wheel_width
        self.step_distance = step_distance
        self.turn_angle = turn_angle
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.max_wheel_speed = max_wheel_speed
        self.encoder_timeout = encoder_timeout
        self.motion_timeout = motion_timeout
        self.distances = None
        self.encoder_time = -math.inf
        self.active = None
        self.stop_reason = 'idle'

    def update_encoders(self, left, right, now):
        """Store cumulative wheel travel in meters."""
        if not math.isfinite(left) or not math.isfinite(right):
            self.distances = None
            self.stop('invalid encoder data')
            return
        self.distances = (left, right)
        self.encoder_time = now

    def stop(self, reason='stopped'):
        """Clear the active move immediately."""
        self.active = None
        self.stop_reason = reason

    def request(self, key, now):
        """Replace the current move with a fresh step from the latest encoders."""
        move = KEY_MOVES.get(key.lower())
        if move is None:
            self.stop()
            return False
        if self.distances is None or now - self.encoder_time > self.encoder_timeout:
            self.stop('waiting for fresh wheel encoder data')
            return False
        kind, direction = move
        self.active = (kind, direction, self.distances, now)
        self.stop_reason = ''
        return True

    def command(self, now):
        """Return left/right targets, stopping at the measured step endpoint."""
        if self.active is None:
            return (0.0, 0.0)
        kind, direction, initial, started = self.active
        if self.distances is None or now - self.encoder_time > self.encoder_timeout:
            self.stop('wheel encoder data timed out')
            return (0.0, 0.0)
        if now - started >= self.motion_timeout:
            self.stop('movement timed out')
            return (0.0, 0.0)
        left_travel = self.distances[0] - initial[0]
        right_travel = self.distances[1] - initial[1]
        if kind == 'line':
            progress = direction * (left_travel + right_travel) / 2
            remaining = self.step_distance - progress
            tolerance = min(0.001, self.step_distance / 10)
            if remaining <= tolerance:
                self.stop('step complete')
                return (0.0, 0.0)
            # Slow near the endpoint to reduce overshoot between encoder samples.
            speed = direction * min(self.linear_speed, max(0.01, 2 * remaining))
            left = right = speed
        else:
            progress = direction * (right_travel - left_travel) / self.wheel_width
            remaining = self.turn_angle - progress
            tolerance = min(0.01, self.turn_angle / 10)
            if remaining <= tolerance:
                self.stop('turn complete')
                return (0.0, 0.0)
            omega = direction * min(self.angular_speed, max(0.1, 2 * remaining))
            left = -omega * self.wheel_width / 2
            right = omega * self.wheel_width / 2
        scale = min(1.0, self.max_wheel_speed / max(abs(left), abs(right)))
        return (left * scale, right * scale)


class KeyDecoder:
    """Decode ordinary keys and arrow escape sequences, including split reads."""

    def __init__(self):
        """Start with no partial escape sequence."""
        self.escape = ''

    def feed(self, data):
        """Return decoded keys from a batch of terminal bytes."""
        keys = []
        arrows = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}
        for char in data.decode('ascii', errors='ignore'):
            if char == '\x1b':
                self.escape = char
            elif self.escape == '\x1b' and char in ('[', 'O'):
                self.escape += char
            elif self.escape in ('\x1b[', '\x1bO'):
                keys.append(arrows.get(char, 'stop'))
                self.escape = ''
            elif self.escape:
                self.escape = ''
                keys.append('stop')
            else:
                keys.append(char.lower())
        return keys
