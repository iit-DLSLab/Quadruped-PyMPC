"""Swings that avoid the terrain, used when the locomotion is not blind.

The swing generators only connect two points with a curve, they do not know the terrain. Here their curve is adapted:

    1. at the lift-off, the terrain between the lift-off and the touchdown is stored (update_swing_terrain)
    2. many candidate swings are built, by changing when the foot moves horizontally, and when and how high is
       the apex. Their curve is always the one of the swing generator in use (UnitSwing)
    3. the candidates are compared with the terrain, and the best one is chosen (choose_swing). It is the one closest
       to the nominal swing among those that do not touch the terrain

The result is a VisionSwingGenerator, that is used exactly as the other swing generators.
"""

from dataclasses import dataclass

import numpy as np
from gym_quadruped.utils.quadruped_utils import LegsAttr


class UnitSwing:
    """Curve of a swing generator, without the dimensions of the step.

    It is obtained by asking to the generator a step of 1 m along x: x is the horizontal motion from 0 (lift-off) to
    1 (touchdown), and z is the vertical one. The curve is sampled only once, so then it is cheap to evaluate.
    The generator has to put the apex at half of the swing, with a descent symmetric to the rise.
    """

    def __init__(self, swing_generator, n_samples: int = 201):
        period = swing_generator.swing_period
        self.phases = np.linspace(0.0, 1.0, n_samples)
        lift_off, touch_down = np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])
        samples = np.array([
            [np.ravel(r) for r in swing_generator.compute_trajectory_references(phase * period, lift_off, touch_down)]
            for phase in self.phases
        ])  # (n_samples, 3, 3): position, velocity and acceleration of x, y, z
        # The derivatives are with respect to the phase, and not to the time
        samples = samples * np.array([1.0, period, period**2])[None, :, None]
        self.x = samples[:, :, 0].T
        self.z = samples[:, :, 2].T / samples[n_samples // 2, 0, 2]

    def horizontal(self, s):
        """Motion from the lift-off (0) to the touchdown (1), with its two derivatives, for s in [0, 1]."""
        return [np.interp(s, self.phases, samples) for samples in self.x]

    def vertical(self, s):
        """Motion from the ground (0) to the apex (1), with its two derivatives, for s in [0, 1]."""
        # It is the first half of the swing, so s = 1 is the phase 0.5
        return [np.interp(s / 2, self.phases, samples) / 2**order for order, samples in enumerate(self.z)]


@dataclass
class VisionSwingGenerator:
    """Swing generator that avoids the terrain, with the curve of the nominal generator.

    The nominal generator is the same for all the swings. This one instead is valid only for one swing of one leg,
    since it contains its lift-off and the shape chosen for the terrain below it.

    The phases go from 0 (lift-off) to 1 (touchdown).
    """

    swing_generator: object  # nominal generator, used for the reflexes
    unit_swing: UnitSwing  # curve of the generator
    lift_off: np.ndarray  # (3,) world frame, fixed during the swing
    lift_off_velocity: np.ndarray  # (2,) if not zero, the foot leaves the ground already moving with the base
    horizontal_start: float  # phase at which the foot starts to move horizontally
    horizontal_end: float  # phase at which the foot is above the touchdown
    apex_phase: float
    apex_height: float  # world frame, center of the foot

    def compute_trajectory_references(
        self, swing_time, lift_off, touch_down, early_stance_hitmoment=-1, early_stance_hitpoint=None
    ):
        """Position, velocity and acceleration (3,) of the foot, as in the swing generators.

        The argument lift_off is used only by the reflexes: this generator starts from its own lift-off.
        """
        has_reflex = hasattr(self.swing_generator, 'reflex_max_step_height')  # the bezier generator does not have it
        if has_reflex and early_stance_hitpoint is not None and early_stance_hitmoment != -1:
            # The foot hit something unexpected, the reflex of the generator has the priority
            return self.swing_generator.compute_trajectory_references(
                swing_time, lift_off, touch_down, early_stance_hitmoment, early_stance_hitpoint
            )

        period = self.swing_generator.swing_period
        time = float(np.clip(swing_time, 0.0, period))
        phase = time / period
        start, end = self.lift_off, np.asarray(touch_down, dtype=float).reshape(3)
        position, velocity, acceleration = np.zeros(3), np.zeros(3), np.zeros(3)

        # Horizontal motion, from the lift-off (moving at constant velocity) to the touchdown
        h, h_dot, h_ddot = self._evaluate(self.unit_swing.horizontal, phase, self.horizontal_start, self.horizontal_end)
        step = end[0:2] - (start[0:2] + self.lift_off_velocity * time)
        position[0:2] = start[0:2] + self.lift_off_velocity * time + h * step
        velocity[0:2] = (1.0 - h) * self.lift_off_velocity + h_dot * step
        acceleration[0:2] = h_ddot * step - 2.0 * h_dot * self.lift_off_velocity

        # Vertical motion, from the lift-off to the apex, and then to the touchdown. The descent is a rise from the
        # touchdown reversed in time
        ground, ground_phase = (start[2], 0.0) if phase <= self.apex_phase else (end[2], 1.0)
        v, v_dot, v_ddot = self._evaluate(self.unit_swing.vertical, phase, ground_phase, self.apex_phase)
        position[2] = ground + v * (self.apex_height - ground)
        velocity[2] = v_dot * (self.apex_height - ground)
        acceleration[2] = v_ddot * (self.apex_height - ground)

        if swing_time < 0.0 or swing_time > period:
            velocity, acceleration = np.zeros(3), np.zeros(3)
        return position, velocity, acceleration

    def _evaluate(self, curve, phase, phase_start, phase_end):
        """Curve stretched between two phases and constant outside, with its derivatives with respect to the time."""
        s = (phase - phase_start) / (phase_end - phase_start)
        if s < 0.0 or s > 1.0:
            return float(s > 1.0), 0.0, 0.0
        value, first, second = curve(s)
        duration = (phase_end - phase_start) * self.swing_generator.swing_period
        return value, first / duration, second / duration**2


class VisualSwingAdaptation:
    """Choose the swings that avoid the terrain, see the description at the beginning of this file."""

    def __init__(
        self,
        swing_generator,
        max_step_height: float,
        foot_radius: float,
        clearance: float,
        replan_threshold: float = 0.005,
        legs_order: tuple[str, str, str, str] = ('FL', 'FR', 'RL', 'RR'),
    ):
        """
        Args:
            swing_generator: generator of the nominal swings
            max_step_height: max height of the apex above the highest between lift-off, touchdown and terrain [m]
            foot_radius: radius of the foot [m]
            clearance: distance to keep between the foot and the terrain, it has to cover the tracking error [m]
            replan_threshold: displacement of the touchdown that triggers a new choice of the swing [m]
        """
        self.unit_swing = UnitSwing(swing_generator)
        self.max_step_height = max_step_height
        self.foot_radius = foot_radius
        self.clearance = clearance
        self.replan_threshold = replan_threshold
        self.legs_order = legs_order

        # Candidates of the horizontal motion: start, end, and 1 if the foot leaves the ground with the base velocity
        starts = [(0.0, 1.0), (0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.3, 0.0)]
        self.horizontal_candidates = np.array(
            [(start, end, moving) for start, moving in starts for end in (1.0, 0.9, 0.8, 0.7)]
        )
        # Candidates of the vertical motion: phase of the apex, and number of heights
        self.apex_candidates = np.array([0.3, 0.4, 0.5, 0.6, 0.7])
        self.n_heights = 8
        # Phases of the swing at which the candidates are compared with the terrain
        self.phases = np.linspace(0.0, 1.0, 31)

        self.reset()

    def reset(self):
        self.maps = LegsAttr(FL=None, FR=None, RL=None, RR=None)
        self.lift_off = LegsAttr(FL=None, FR=None, RL=None, RR=None)
        self.swings = LegsAttr(FL=None, FR=None, RL=None, RR=None)
        self.planned_touch_down = LegsAttr(FL=None, FR=None, RL=None, RR=None)
        self.base_velocity = np.zeros(2)

    # Updates of all the legs, called by the whole body interface --------------------------------------------------
    def update_swing_terrain(
        self,
        heightmap,
        current_contact,
        previous_contact,
        swing_time,
        swing_period,
        lift_off_positions,
        ref_feet_pos,
        ref_base_lin_vel,
        base_yaw,
        footholds_adapted,
    ):
        """Update the terrain under the feet in swing, and the height of the footholds not adapted yet.

        Args:
            heightmap: elongated heightmap, placed along each swing
            current_contact, previous_contact (np.ndarray): (4,) contact status of the legs
            swing_time (list): time elapsed from the lift-off of each leg [s]
            swing_period (float): duration of the swing [s]
            lift_off_positions (LegsAttr): lift-off positions in world frame
            ref_feet_pos (LegsAttr): reference footholds in world frame
            ref_base_lin_vel (np.ndarray): reference base linear velocity in world frame
            base_yaw (float): yaw of the base
            footholds_adapted (bool): True if the footholds are already the ones of VisualFootholdAdaptation

        Returns:
            LegsAttr: reference footholds, on the terrain for the legs in swing
        """
        self.base_velocity = np.array(ref_base_lin_vel[0:2], dtype=float)
        for leg_id, leg in enumerate(self.legs_order):
            if current_contact[leg_id] == 1:
                continue
            expected_touch_down = np.array(ref_feet_pos[leg], dtype=float).reshape(3)
            if not footholds_adapted:
                # Up to the adaptation, the reference foothold moves with the base
                expected_touch_down[0:2] += self.base_velocity * max(swing_period - swing_time[leg_id], 0.0)
            new_swing = previous_contact[leg_id] == 1
            self.update_terrain(leg, heightmap, lift_off_positions[leg], expected_touch_down, base_yaw, new_swing)
            if not footholds_adapted and self.maps[leg] is not None:
                ref_feet_pos[leg][2] = self.get_foothold_height(leg, ref_feet_pos[leg])
        return ref_feet_pos

    def update_swing_generators(self, current_contact, swing_time, swing_generator, touch_down_positions):
        """Choose the swings that avoid the terrain.

        Args:
            current_contact (np.ndarray): (4,) contact status of the legs
            swing_time (list): time elapsed from the lift-off of each leg [s]
            swing_generator: generator of the nominal swings
            touch_down_positions (LegsAttr): touchdowns in world frame

        Returns:
            list: VisionSwingGenerator of each leg, None if it is in stance or if there is no information on the terrain
        """
        swings = [None] * len(self.legs_order)
        for leg_id, leg in enumerate(self.legs_order):
            if current_contact[leg_id] == 1 or self.maps[leg] is None:
                continue
            touch_down = np.array(touch_down_positions[leg], dtype=float).reshape(3)
            planned = self.planned_touch_down[leg]
            if planned is None or np.linalg.norm(touch_down - planned) >= self.replan_threshold:
                phase = np.clip(swing_time[leg_id] / swing_generator.swing_period, 0.0, 1.0)
                self.swings[leg] = self.choose_swing(leg, touch_down, phase, swing_generator)
                self.planned_touch_down[leg] = touch_down
            swings[leg_id] = self.swings[leg]
        return swings

    # Terrain -----------------------------------------------------------------------------------------------------
    def update_terrain(self, leg, heightmap, lift_off, touch_down, base_yaw, new_swing):
        """Store the terrain under the swing, at the lift-off or when the touchdown goes out of the stored one.

        Args:
            leg (str): name of the leg
            heightmap: elongated map, its rows are placed along the swing (see HeightMap in gym_quadruped)
            lift_off, touch_down (np.ndarray): (3,) world frame. The touchdown is the one expected at the end of the swing
            base_yaw (float): used as direction if the step is too short
            new_swing (bool): True at the lift-off
        """
        if new_swing:
            self.lift_off[leg] = np.array(lift_off, dtype=float).reshape(3)
            self.swings[leg] = None
            self.planned_touch_down[leg] = None
        elif self.maps[leg] is None or self._is_inside(leg, touch_down):
            return

        lift_off = self.lift_off[leg]
        step = touch_down[0:2] - lift_off[0:2]
        yaw = np.arctan2(step[1], step[0]) if np.linalg.norm(step) > 2 * heightmap.dist_x else base_yaw
        center = np.array([*(0.5 * (lift_off[0:2] + touch_down[0:2])), max(lift_off[2], touch_down[2])])
        points = heightmap.update_height_map(center, yaw=yaw)[:, :, 0, :]
        # The map goes from the positive to the negative coordinates, flip it
        height = np.array(points[::-1, ::-1, 2])
        # Unknown cells are considered at the height of the known ones
        height[~np.isfinite(height)] = np.nanmax(height) if np.isfinite(height).any() else lift_off[2] - self.foot_radius
        origin = np.array(points[-1, -1, 0:2])
        rotation = np.array([[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]])
        self.maps[leg] = (height, origin, rotation, np.array([heightmap.dist_x, heightmap.dist_y]))

    def _cells(self, leg, xy):
        """Continuous indices of the points xy (..., 2) in the map of the leg."""
        _, origin, rotation, resolution = self.maps[leg]
        return (np.asarray(xy) - origin) @ rotation.T / resolution

    def _is_inside(self, leg, point):
        cells = self._cells(leg, point[0:2])
        return bool(np.all(cells >= 0) and np.all(cells <= np.array(self.maps[leg][0].shape) - 1))

    def get_max_height(self, leg, xy, radius):
        """Highest terrain in the square of half side radius around the points xy (..., 2).

        An edge can be anywhere between two cells, so all the cells around the square are considered.
        """
        height, _, _, resolution = self.maps[leg]
        cells = self._cells(leg, xy)
        limits = np.array(height.shape) - 1
        # The tolerance avoids to include one more cell for the rounding errors
        first = np.floor(cells - radius / resolution + 1e-6).astype(int)
        last = np.ceil(cells + radius / resolution - 1e-6).astype(int)
        result = np.full(cells.shape[:-1], -np.inf)
        for i in range(int((last - first)[..., 0].max()) + 1):
            row = np.clip(np.minimum(first[..., 0] + i, last[..., 0]), 0, limits[0])
            for j in range(int((last - first)[..., 1].max()) + 1):
                col = np.clip(np.minimum(first[..., 1] + j, last[..., 1]), 0, limits[1])
                result = np.maximum(result, height[row, col])
        return result

    def get_foothold_height(self, leg, foothold):
        """Height of the center of the foot if it steps in the foothold."""
        return float(self.get_max_height(leg, foothold[0:2], 0.0)) + self.foot_radius

    # Swing -------------------------------------------------------------------------------------------------------
    def choose_swing(self, leg, touch_down, phase, swing_generator):
        """Compare the candidate swings with the terrain, and choose the best one.

        Args:
            leg (str): name of the leg
            touch_down (np.ndarray): (3,) touchdown in world frame
            phase (float): current phase of the swing, in [0, 1]. Only the remaining part is checked
            swing_generator: generator of the nominal swings

        Returns:
            VisionSwingGenerator: the chosen swing
        """
        lift_off = self.lift_off[leg]
        phases = np.concatenate(([phase], self.phases[self.phases > phase]))

        # 1. Horizontal paths of the candidates, (horizontal candidates, phases, 2). See VisionSwingGenerator for the formulas
        start, end, moving = self.horizontal_candidates.T[:, :, None]
        h, _, _ = self.unit_swing.horizontal(np.clip((phases - start) / (end - start), 0.0, 1.0))
        step = touch_down[0:2] - lift_off[0:2]
        base_displacement = moving[..., None] * phases[None, :, None] * self.base_velocity * swing_generator.swing_period
        path = h[..., None] * step + (1.0 - h[..., None]) * base_displacement

        # 2. Minimum height of the foot along the paths, (horizontal candidates, phases)
        terrain = self.get_max_height(leg, lift_off[0:2] + path, self.foot_radius)
        # The clearance is needed only from what is higher than the ground on which the foot leaves or lands, and it
        # vanishes at the ends of the swing
        ground = np.where(phases <= 0.5, lift_off[2], touch_down[2]) - self.foot_radius
        is_obstacle = terrain > ground + 0.2 * self.clearance
        clearance = self.clearance * np.clip(np.minimum(phases, 1.0 - phases) / 0.2, 0.0, 1.0)
        min_height = terrain + self.foot_radius + np.where(is_obstacle, clearance, 0.0)
        # Above the lift-off and the touchdown there is nothing to avoid, the foot is moving vertically
        is_vertical = np.minimum(np.linalg.norm(path, axis=-1), np.linalg.norm(path - step, axis=-1)) <= 0.01
        min_height[is_vertical] = -np.inf

        # 3. Heights of the candidates, (apex candidates, apex heights, phases)
        highest_ground = max(lift_off[2], touch_down[2])
        nominal_height = highest_ground + swing_generator.step_height
        highest_obstacle = np.where(is_vertical, -np.inf, terrain).max() + self.foot_radius
        max_height = max(nominal_height, max(highest_ground, highest_obstacle) + self.max_step_height)
        apex_heights = np.linspace(nominal_height, max_height, self.n_heights)

        apex = self.apex_candidates[:, None]
        rising = phases <= apex
        v, _, _ = self.unit_swing.vertical(np.where(rising, phases / apex, (1.0 - phases) / (1.0 - apex)))
        ground = np.where(rising, lift_off[2], touch_down[2])
        z = ground[:, None, :] + v[:, None, :] * (apex_heights[None, :, None] - ground[:, None, :])

        # 4. Cost of each combination, (horizontal candidates, apex candidates, apex heights)
        # Not touching the terrain is what matters most...
        collision = np.maximum(min_height[:, None, None, :] - z, 0.0)
        cost = 100.0 * collision.mean(axis=-1) + 100.0 * collision.max(axis=-1)
        # ...then the swing has to be low, with the apex in the middle, and slow
        cost += 2.0 * (apex_heights - nominal_height)
        cost += 0.5 * (apex - 0.5) ** 2
        if len(phases) > 1:
            speed = np.linalg.norm(np.diff(path, axis=1), axis=-1) / np.maximum(np.diff(phases), 1e-3)
            cost += 0.15 * speed.max(axis=-1)[:, None, None]
        # ...and if the foot is already flying, the reference must not jump
        if self.swings[leg] is not None:
            time = phase * swing_generator.swing_period
            current, _, _ = self.swings[leg].compute_trajectory_references(time, lift_off, touch_down)
            cost += 10.0 * np.linalg.norm(lift_off[0:2] + path[:, 0] - current[0:2], axis=-1)[:, None, None]
            cost += 10.0 * np.abs(z[:, :, 0] - current[2])

        best_horizontal, best_apex, best_height = np.unravel_index(np.argmin(cost), cost.shape)
        start, end, moving = self.horizontal_candidates[best_horizontal]
        return VisionSwingGenerator(
            swing_generator=swing_generator,
            unit_swing=self.unit_swing,
            lift_off=lift_off,
            lift_off_velocity=moving * self.base_velocity,
            horizontal_start=start,
            horizontal_end=end,
            apex_phase=self.apex_candidates[best_apex],
            apex_height=apex_heights[best_height],
        )
