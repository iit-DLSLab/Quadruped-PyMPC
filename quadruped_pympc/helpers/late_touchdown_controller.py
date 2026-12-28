import numpy as np
from gym_quadruped.utils.quadruped_utils import LegsAttr

from quadruped_pympc import config as cfg


class LateTouchdownController:
    """Handle the legs that are in stance for the gait, but still in the air because the terrain is lower than expected.

    Without it, such a leg only applies the GRF of the mpc (-J^T F): with no ground, the foot accelerates
    downward and toward the inside of the robot. Even a vertical force moves it sideways, because of the inertia of
    the leg. Here the vertical force of the mpc is kept, so the foot goes down at full speed, while the horizontal
    forces are chosen to keep it over the point of the touchdown, until it stops against the ground.

    No contact measurement is used. A foot is late if it goes down, after its touchdown, with respect to the feet that
    were already in stance (the references). Only displacements after the touchdown are used, hence the feet can be at
    different heights. The position and the velocity of the base cancel out in this comparison, that depends only on
    the joint encoders and on the orientation of the base.

    All the positions are relative to the base, with the axes of the world frame.
    """

    def __init__(
        self,
        position_gain_fb: float,
        velocity_gain_fb: float,
        legs_order: tuple[str, str, str, str] = ('FL', 'FR', 'RL', 'RR'),
    ):
        self.legs_order = legs_order
        self.position_gain_fb = position_gain_fb
        self.velocity_gain_fb = velocity_gain_fb

        # Detection. The lengths are scaled with the size of the robot (the values in the comments are for go2)
        self.drop_threshold = 0.107 * cfg.hip_height  # [m] descent after the touchdown (3 cm)
        self.drop_velocity_threshold = 0.35 * cfg.hip_height  # [m/s] (0.1 m/s)
        self.detection_time = 0.006  # [s] the conditions above have to hold for this time
        self.reentry_time = 0.03  # [s] minimum time between the end of a descent and a new detection
        self.reference_tolerance = 0.04 * cfg.hip_height  # [m] relative motion of the references (1.1 cm)

        # Limit of the horizontal force, as a fraction of the vertical one. Its reaction acts on the base
        self.horizontal_force_ratio = 0.3

        # Contact: with a constant push the foot only accelerates, so it is over as soon as it slows down to this
        # fraction of the maximum speed reached in the descent
        self.contact_velocity_ratio = 0.5
        self.blend_time = 0.01  # [s] to go back to the torque of the mpc

        self.reset()

    def reset(self):
        self.late = np.zeros(4, dtype=bool)
        self.previous_contact = np.ones(4, dtype=int)
        self.previous_z = None
        # Time from the touchdown, inf for the legs in stance from the beginning
        self.stance_time = np.full(4, np.inf)
        self.armed = np.zeros(4, dtype=bool)  # only after a touchdown
        self.drop = np.zeros(4)  # descent after the touchdown, with respect to the references
        self.target_xy = np.zeros((4, 2))
        self.references_z = np.zeros((4, 4))  # height of all the feet at the touchdown of each leg
        self.detection_timer = np.zeros(4)
        self.peak_vel_z = np.zeros(4)
        self.time_from_contact = np.full(4, np.inf)

    def _start_stance(self, leg_id, feet):
        """Take the actual position of the foot as the origin of the descent."""
        self.drop[leg_id] = 0.0
        self.target_xy[leg_id] = feet[leg_id, 0:2]
        self.references_z[leg_id] = feet[:, 2]
        self.detection_timer[leg_id] = 0.0

    def _get_references(self, leg_id, current_contact, feet):
        """Feet in stance from before the touchdown of this leg, or an empty array if they are not reliable."""
        references = np.flatnonzero(
            (current_contact == 1) & ~self.late & (self.stance_time > self.stance_time[leg_id])
        )
        if references.size > 1:
            displacements = feet[references, 2] - self.references_z[leg_id, references]
            if np.ptp(displacements) > self.reference_tolerance:
                return references[:0]
        return references

    def compute_control(
        self,
        dt: float,
        current_contact: np.ndarray,
        base_pos: np.ndarray,
        base_lin_vel: np.ndarray,
        feet_pos: LegsAttr,
        feet_vel: LegsAttr,
        joints_vel: LegsAttr,
        joint_jacobians: LegsAttr,
        joint_jacobians_dot: LegsAttr,
        legs_mass_matrix: LegsAttr,
        legs_qfrc_bias: LegsAttr,
        nmpc_GRFs: LegsAttr,
        tau: LegsAttr,
        des_foot_pos: LegsAttr,
        des_foot_vel: LegsAttr,
    ) -> np.ndarray:
        """Overwrite the torques and the references of the feet (in world frame) of the late legs.

        The other legs are not modified.

        Returns:
            (4,) bool, legs that are late
        """
        current_contact = np.asarray(current_contact)
        feet = np.array([np.asarray(feet_pos[leg]).reshape(3) - base_pos for leg in self.legs_order])
        feet_vel_z = np.array([np.asarray(feet_vel[leg]).reshape(3)[2] for leg in self.legs_order])
        delta_z = np.zeros(4) if self.previous_z is None else feet[:, 2] - self.previous_z

        # Update the time in stance of all the legs, before choosing the references
        touchdowns = (self.previous_contact == 0) & (current_contact == 1)
        self.stance_time += dt
        self.stance_time[touchdowns] = 0.0
        self.time_from_contact += dt
        for leg_id in np.flatnonzero(touchdowns):
            self._start_stance(leg_id, feet)
            self.armed[leg_id] = True
        for leg_id in np.flatnonzero(current_contact == 0):
            self.armed[leg_id] = False
            self.late[leg_id] = False
            self.time_from_contact[leg_id] = np.inf

        for leg_id in np.flatnonzero(self.armed):
            leg = self.legs_order[leg_id]
            # The touchdown point is fixed on the terrain, so it moves backward with respect to the base
            self.target_xy[leg_id] -= base_lin_vel[0:2] * dt

            references = self._get_references(leg_id, current_contact, feet)
            if references.size > 0:
                foot_vel_z = feet_vel_z[leg_id] - np.mean(feet_vel_z[references])
                if not touchdowns[leg_id]:
                    self.drop[leg_id] -= delta_z[leg_id] - np.mean(delta_z[references])
            elif self.late[leg_id]:
                # The references lifted off during the descent, only the velocity of the base is left
                foot_vel_z = feet_vel_z[leg_id]
                self.drop[leg_id] -= foot_vel_z * dt
            else:
                self.detection_timer[leg_id] = 0.0
                foot_vel_z = 0.0

            if not self.late[leg_id]:
                falling = self.drop[leg_id] > self.drop_threshold and foot_vel_z < -self.drop_velocity_threshold
                self.detection_timer[leg_id] = self.detection_timer[leg_id] + dt if falling else 0.0
                if (
                    self.detection_timer[leg_id] > self.detection_time - 0.5 * dt
                    and self.time_from_contact[leg_id] > self.reentry_time
                ):
                    self.late[leg_id] = True
                    self.peak_vel_z[leg_id] = foot_vel_z
            else:
                self.peak_vel_z[leg_id] = min(self.peak_vel_z[leg_id], foot_vel_z)
                if foot_vel_z > self.contact_velocity_ratio * self.peak_vel_z[leg_id]:
                    self.late[leg_id] = False
                    self.time_from_contact[leg_id] = 0.0
                    # The foot can still fall again, for example from an edge
                    self._start_stance(leg_id, feet)

            blend = np.clip(self.time_from_contact[leg_id] / self.blend_time, 0.0, 1.0)
            if not self.late[leg_id] and blend >= 1.0:
                continue

            # The force of the foot on the ground, its vertical component is always the one of the mpc
            J = joint_jacobians[leg]
            force = np.array([0.0, 0.0, -np.asarray(nmpc_GRFs[leg]).reshape(3)[2]])
            if self.late[leg_id]:
                foot_vel = np.asarray(feet_vel[leg]).reshape(3)
                feedback = (
                    self.position_gain_fb * (self.target_xy[leg_id] - feet[leg_id, 0:2])
                    - self.velocity_gain_fb * foot_vel[0:2]
                )
                # foot_acc = inv_inertia @ force + J_dot @ q_dot. Choose the horizontal forces so that the
                # horizontal acceleration is the feedback, removing the effect of the vertical force.
                inv_inertia = J @ np.linalg.solve(legs_mass_matrix[leg], J.T)
                drift = joint_jacobians_dot[leg] @ joints_vel[leg]
                force[0:2] = feedback + np.linalg.pinv(inv_inertia[0:2, 0:2], rcond=0.05) @ (
                    feedback - drift[0:2] - inv_inertia[0:2, 2] * force[2]
                )
                max_force_xy = self.horizontal_force_ratio * abs(force[2])
                force[0:2] *= min(1.0, max_force_xy / max(np.linalg.norm(force[0:2]), 1e-6))
                tau[leg] = J.T @ force + legs_qfrc_bias[leg]
                # The references of the joints follow the measured descent, to not brake it
                des_foot_pos[leg] = base_pos + np.array([*self.target_xy[leg_id], feet[leg_id, 2]])
                des_foot_vel[leg] = np.array([0.0, 0.0, foot_vel[2]])
            else:
                tau[leg] = blend * tau[leg] + (1.0 - blend) * (J.T @ force + legs_qfrc_bias[leg])

        self.previous_contact = current_contact.copy()
        self.previous_z = feet[:, 2].copy()
        return self.late
