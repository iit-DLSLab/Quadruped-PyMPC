from dataclasses import dataclass

import numpy as np


@dataclass
class SwingProfile:
    """Parameters of a swing that avoids the terrain, chosen by VisualSwingAdaptation.

    The foot moves horizontally only between the phases horizontal_start and horizontal_end of the swing (0 is the
    lift-off, 1 the touchdown), and reaches the height apex_height (world frame, center of the foot) at apex_phase.
    With a lift_off_velocity different from zero the foot leaves the ground already moving with the base, that makes
    the swing slower but the foot does not rise vertically.
    """

    lift_off: np.ndarray  # (3,) world frame, fixed during the swing
    lift_off_velocity: np.ndarray  # (2,) world frame
    horizontal_start: float = 0.0
    horizontal_end: float = 1.0
    apex_phase: float = 0.5
    apex_height: float = 0.0


class TerrainAwareSwing:
    """Base class of the swing generators, that makes them able to follow a SwingProfile.

    Each generator gives the shape of its own curve with two functions. They go from 0 to 1 with zero velocity at the
    ends, and return their value and their first and second derivatives for the array s in [0, 1].
    """

    @staticmethod
    def horizontal_shape(s):
        """Horizontal motion from the lift-off (0) to the touchdown (1)."""
        raise NotImplementedError

    @staticmethod
    def vertical_shape(s):
        """Vertical motion from the ground (0) to the apex (1). The descent is the same, reversed in time."""
        raise NotImplementedError

    def compute_profile_references(self, swing_time: float, touch_down: np.ndarray, profile: SwingProfile):
        """Position, velocity and acceleration (3,) of the foot in world frame, following the profile.

        The position and the velocity are continuous during the swing.
        """
        start = np.asarray(profile.lift_off, dtype=float).reshape(3)
        end = np.asarray(touch_down, dtype=float).reshape(3)
        time = float(np.clip(swing_time, 0.0, self.swing_period))
        phase = time / self.swing_period

        def evaluate(shape, phase_start, phase_end):
            # Shape between the two phases, constant outside, with its time derivatives
            duration = (phase_end - phase_start) * self.swing_period
            s = (phase - phase_start) / (phase_end - phase_start)
            if s < 0.0 or s > 1.0:
                return float(s > 1.0), 0.0, 0.0
            value, first, second = shape(s)
            return float(value), float(first) / duration, float(second) / duration**2

        position, velocity, acceleration = np.zeros(3), np.zeros(3), np.zeros(3)

        # Horizontal: from the lift-off, that can move at constant velocity, to the touchdown
        h, h_dot, h_ddot = evaluate(self.horizontal_shape, profile.horizontal_start, profile.horizontal_end)
        v = np.asarray(profile.lift_off_velocity, dtype=float)
        delta = end[0:2] - start[0:2] - v * time
        position[0:2] = start[0:2] + v * time + h * delta
        velocity[0:2] = v * (1.0 - h) + h_dot * delta
        acceleration[0:2] = h_ddot * delta - 2.0 * h_dot * v

        # Vertical: up to the apex, then down to the touchdown
        if phase <= profile.apex_phase:
            ground = start[2]
            h, h_dot, h_ddot = evaluate(self.vertical_shape, 0.0, profile.apex_phase)
        else:
            ground = end[2]
            # Reversed in time: the duration between the two phases is negative
            h, h_dot, h_ddot = evaluate(self.vertical_shape, 1.0, profile.apex_phase)
        position[2] = ground + h * (profile.apex_height - ground)
        velocity[2] = h_dot * (profile.apex_height - ground)
        acceleration[2] = h_ddot * (profile.apex_height - ground)

        if swing_time < 0.0 or swing_time > self.swing_period:
            velocity, acceleration = np.zeros(3), np.zeros(3)
        return position, velocity, acceleration
