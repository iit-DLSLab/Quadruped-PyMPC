import numpy as np
from gym_quadruped.utils.quadruped_utils import LegsAttr

from quadruped_pympc.helpers.swing_generators.terrain_aware_swing import SwingProfile


class VisualSwingAdaptation:
    """Shape the swing trajectories on the terrain between the lift-off and the touchdown.

    At the lift-off the terrain under the swing is stored. Then a small set of shapes (how early the foot has to rise,
    how late it has to come down, when and how high is the apex) is evaluated on it, and the one closest to the
    nominal swing among those that keep the foot clear of the terrain is chosen. The curve is the one of the swing
    generator in use (see TerrainAwareSwing).
    """

    def __init__(
        self,
        max_step_height: float,
        foot_radius: float,
        clearance: float,
        replan_threshold: float = 0.005,
        legs_order: tuple[str, str, str, str] = ('FL', 'FR', 'RL', 'RR'),
    ):
        """
        Args:
            max_step_height: max height of the apex above the highest between lift-off, touchdown and terrain [m]
            foot_radius: radius of the foot [m]
            clearance: distance to keep between the foot and the terrain, it has to cover the tracking error [m]
            replan_threshold: displacement of the touchdown that triggers a new choice of the shape [m]
        """
        self.legs_order = legs_order
        self.max_step_height = max_step_height
        self.foot_radius = foot_radius
        self.clearance = clearance
        self.replan_threshold = replan_threshold

        # Candidates of the horizontal motion: start, end, and if the foot leaves the ground with the base velocity
        starts = [(0.0, 1.0), (0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.3, 0.0)]
        self.horizontal_candidates = np.array(
            [(start, end, moving) for start, moving in starts for end in (1.0, 0.9, 0.8, 0.7)]
        )
        self.apex_candidates = np.array([0.3, 0.4, 0.5, 0.6, 0.7])
        self.n_heights = 8
        self.phases = np.linspace(0.0, 1.0, 31)

        self.reset()

    def reset(self):
        self.maps = LegsAttr(FL=None, FR=None, RL=None, RR=None)
        self.lift_off = LegsAttr(FL=None, FR=None, RL=None, RR=None)
        self.profiles = LegsAttr(FL=None, FR=None, RL=None, RR=None)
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

    def update_swing_profiles(self, current_contact, swing_time, swing_generator, touch_down_positions):
        """Choose the shape of the swings that avoid the terrain.

        Args:
            current_contact (np.ndarray): (4,) contact status of the legs
            swing_time (list): time elapsed from the lift-off of each leg [s]
            swing_generator (TerrainAwareSwing): generator of the swings
            touch_down_positions (LegsAttr): touchdowns in world frame

        Returns:
            list: SwingProfile of each leg, None if it is in stance or if there is no information on the terrain
        """
        profiles = [None] * len(self.legs_order)
        for leg_id, leg in enumerate(self.legs_order):
            if current_contact[leg_id] == 0:
                phase = np.clip(swing_time[leg_id] / swing_generator.swing_period, 0.0, 1.0)
                profiles[leg_id] = self.update_profile(leg, touch_down_positions[leg], phase, swing_generator)
        return profiles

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
            self.profiles[leg] = None
            self.planned_touch_down[leg] = None
        elif self.lift_off[leg] is None or self._is_inside(leg, touch_down):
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
    def update_profile(self, leg, touch_down, phase, swing_generator):
        """Choose the shape of the swing, if the touchdown moved from the last choice.

        Args:
            leg (str): name of the leg
            touch_down (np.ndarray): (3,) touchdown in world frame
            phase (float): current phase of the swing, in [0, 1]. Only the remaining part is checked
            swing_generator (TerrainAwareSwing): generator of the swings

        Returns:
            SwingProfile: shape of the swing, None if there is no information on the terrain
        """
        if self.maps[leg] is None or self.lift_off[leg] is None:
            return None
        touch_down = np.array(touch_down, dtype=float).reshape(3)
        planned = self.planned_touch_down[leg]
        if planned is not None and np.linalg.norm(touch_down - planned) < self.replan_threshold:
            return self.profiles[leg]
        self.planned_touch_down[leg] = touch_down

        start = self.lift_off[leg]
        phases = np.concatenate(([phase], self.phases[self.phases > phase]))

        # Horizontal motion and terrain below, (horizontal candidates, phases)
        t_start, t_end, initial = self.horizontal_candidates.T
        progress = (phases[None, :] - t_start[:, None]) / (t_end - t_start)[:, None]
        progress = swing_generator.horizontal_shape(np.clip(progress, 0.0, 1.0))[0]
        displacement = touch_down[0:2] - start[0:2]
        # Displacement in the whole swing at the velocity of the base
        drift = self.base_velocity * swing_generator.swing_period
        path = progress[..., None] * displacement
        path = path + (initial[:, None] * phases[None, :] * (1.0 - progress))[..., None] * drift
        terrain = self.get_max_height(leg, start[0:2] + path, self.foot_radius)
        # Next to the lift-off and to the touchdown the foot is above its contact point, there is nothing to avoid
        moving = (np.linalg.norm(path, axis=-1) > 0.01) & (np.linalg.norm(path - displacement, axis=-1) > 0.01)
        # The clearance is needed only from what is higher than the ground on which the foot leaves or lands
        ground = np.where(phases <= 0.5, start[2], touch_down[2]) - self.foot_radius
        taper = np.clip(np.minimum(phases, 1.0 - phases) / 0.2, 0.0, 1.0)
        clearance = np.where(terrain > ground + 0.2 * self.clearance, self.clearance * taper, 0.0)
        required = np.where(moving, terrain + self.foot_radius + clearance, -np.inf)

        # Heights of the apex, from the nominal one
        highest = max(start[2], touch_down[2])
        nominal = highest + swing_generator.step_height
        obstacle = np.where(moving, terrain, -np.inf).max() + self.foot_radius
        heights = np.linspace(nominal, max(highest + swing_generator.step_height, max(highest, obstacle) + self.max_step_height), self.n_heights)

        # Vertical motion, (apex candidates, heights, phases)
        t_apex = self.apex_candidates[:, None]
        rising = phases[None, :] <= t_apex
        shape = np.where(rising, phases / t_apex, (1.0 - phases) / (1.0 - t_apex))
        shape = swing_generator.vertical_shape(np.clip(shape, 0.0, 1.0))[0]
        base = np.where(rising, start[2], touch_down[2])
        z = base[:, None, :] + (heights[None, :, None] - base[:, None, :]) * shape[:, None, :]

        # The violation dominates, the other terms keep the swing slow, low, and similar to the previous choice.
        # The costs are (horizontal candidates, apex candidates, heights)
        violation = np.maximum(required[:, None, None, :] - z[None], 0.0)
        cost = 100.0 * violation.mean(axis=-1) + 100.0 * violation.max(axis=-1)
        cost += 2.0 * (heights - nominal)
        cost += 0.5 * ((self.apex_candidates - 0.5) ** 2)[:, None]
        if len(phases) > 1:
            speed = np.linalg.norm(np.diff(path, axis=1), axis=-1) / np.maximum(np.diff(phases), 1e-3)
            cost += 0.15 * speed.max(axis=-1)[:, None, None]
        if self.profiles[leg] is not None:
            previous, _, _ = swing_generator.compute_profile_references(
                phase * swing_generator.swing_period, touch_down, self.profiles[leg]
            )
            cost += 10.0 * np.linalg.norm(start[0:2] + path[:, 0] - previous[0:2], axis=-1)[:, None, None]
            cost += 10.0 * np.abs(z[:, :, 0] - previous[2])

        horizontal, apex, height = np.unravel_index(np.argmin(cost), cost.shape)
        self.profiles[leg] = SwingProfile(
            lift_off=start,
            lift_off_velocity=initial[horizontal] * self.base_velocity,
            horizontal_start=float(t_start[horizontal]),
            horizontal_end=float(t_end[horizontal]),
            apex_phase=float(self.apex_candidates[apex]),
            apex_height=float(heights[height]),
        )
        return self.profiles[leg]
