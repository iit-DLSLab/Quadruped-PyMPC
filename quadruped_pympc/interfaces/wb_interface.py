import copy
import time

import numpy as np
from gym_quadruped.utils.quadruped_utils import LegsAttr
from scipy.spatial.transform import Rotation as R

from quadruped_pympc import config as cfg
from quadruped_pympc.helpers.foothold_reference_generator import FootholdReferenceGenerator
#from quadruped_pympc.helpers.inverse_kinematics.inverse_kinematics_numeric_adam import InverseKinematicsNumeric
from quadruped_pympc.helpers.inverse_kinematics.inverse_kinematics_numeric_mujoco import InverseKinematicsNumeric
from quadruped_pympc.helpers.periodic_gait_generator import PeriodicGaitGenerator
from quadruped_pympc.helpers.swing_trajectory_controller import SwingTrajectoryController
from quadruped_pympc.helpers.terrain_estimator import TerrainEstimator
from quadruped_pympc.helpers.reference_modulator import ReferenceModulator
from quadruped_pympc.helpers.early_stance_detector import EarlyStanceDetector
from quadruped_pympc.helpers.late_touchdown_controller import LateTouchdownController

if cfg.locomotion_params['visual_foothold_adaptation'] != 'blind':
    from quadruped_pympc.helpers.visual_foothold_adaptation import VisualFootholdAdaptation
    from quadruped_pympc.helpers.visual_swing_adaptation import VisualSwingAdaptation


class WBInterface:
    """
    WBInterface is responsible for interfacing with the whole body controller of a quadruped robot.
    It initializes the necessary components for motion planning and control, including gait generation,
    swing trajectory control, and terrain estimation.
    """

    def __init__(self,
                 initial_feet_pos: LegsAttr,
                 legs_order: tuple[str, str, str, str] = ('FL', 'FR', 'RL', 'RR'),
                 feet_geom_id : LegsAttr = None):
        """Constructor of the WBInterface class

        Args:
            initial_feet_pos (LegsAttr): initial feet positions, otherwise they will be all zero
            legs_order (tuple[str, str, str, str], optional): order of the leg. Defaults to ('FL', 'FR', 'RL', 'RR').
        """

        mpc_dt = cfg.mpc_params['dt']
        horizon = cfg.mpc_params['horizon']
        self.legs_order = legs_order

        # Periodic gait generator --------------------------------------------------------------
        gait_name = cfg.locomotion_params['gait']
        gait_params = cfg.locomotion_params['gait_params'][gait_name]
        gait_type, duty_factor, step_frequency = (
            gait_params['type'],
            gait_params['duty_factor'],
            gait_params['step_freq'],
        )
        # Given the possibility to use nonuniform discretization,
        # we generate a contact sequence two times longer and with a dt half of the one of the mpc
        self.pgg = PeriodicGaitGenerator(
            duty_factor=duty_factor, step_freq=step_frequency, gait_type=gait_type, horizon=horizon
        )
        self.pgg.start_and_stop_activated = cfg.locomotion_params['start_and_stop_activated']
        # in the case of nonuniform discretization, we create a list of dts and horizons for each nonuniform discretization
        if cfg.mpc_params['use_nonuniform_discretization']:
            self.contact_sequence_dts = [cfg.mpc_params['dt_fine_grained'], mpc_dt]
            self.contact_sequence_lenghts = [cfg.mpc_params['horizon_fine_grained'], horizon]
        else:
            self.contact_sequence_dts = [mpc_dt]
            self.contact_sequence_lenghts = [horizon]

        # Create the foothold reference generator ------------------------------------------------
        stance_time = (1 / self.pgg.step_freq) * self.pgg.duty_factor
        self.frg = FootholdReferenceGenerator(
            stance_time=stance_time, hip_height=cfg.hip_height, lift_off_positions=initial_feet_pos
        )

        # Create swing trajectory generator ------------------------------------------------------
        self.step_height = cfg.locomotion_params['step_height']
        swing_period = (1 - self.pgg.duty_factor) * (1 / self.pgg.step_freq)
        position_gain_fb = cfg.locomotion_params['swing_position_gain_fb']
        velocity_gain_fb = cfg.locomotion_params['swing_velocity_gain_fb']
        swing_generator = cfg.locomotion_params['swing_generator']
        self.stc = SwingTrajectoryController(
            step_height=self.step_height,
            swing_period=swing_period,
            position_gain_fb=position_gain_fb,
            velocity_gain_fb=velocity_gain_fb,
            generator=swing_generator,
            joint_position_gain_fb=cfg.locomotion_params['swing_joint_position_gain_fb'],
            joint_velocity_gain_fb=cfg.locomotion_params['swing_joint_velocity_gain_fb'],
        )
        self.last_des_foot_pos = LegsAttr(*[np.zeros((3,)) for _ in range(4)])
        

        # Terrain estimator -----------------------------------------------------------------------
        self.terrain_computation = TerrainEstimator()

        # Inverse Kinematics ---------------------------------------------------------------------
        self.ik = InverseKinematicsNumeric()

        # Joint friction from the robot model: viscous damping and Coulomb friction (frictionloss)
        self.legs_damping = LegsAttr(**{
            leg: self.ik.env.mjModel.dof_damping[self.ik.env.legs_qvel_idx[leg]].copy() for leg in self.legs_order
        })
        self.legs_frictionloss = LegsAttr(**{
            leg: self.ik.env.mjModel.dof_frictionloss[self.ik.env.legs_qvel_idx[leg]].copy() for leg in self.legs_order
        })
        self.use_friction_compensation = cfg.locomotion_params['use_friction_compensation']
        self.friction_compensation_vel_eps = cfg.locomotion_params['friction_compensation_vel_eps']
        self.friction_compensation_max_vel = cfg.locomotion_params['friction_compensation_max_vel']
        self.friction_compensation_ratio = cfg.locomotion_params['friction_compensation_ratio']

        if cfg.locomotion_params['visual_foothold_adaptation'] != 'blind':
            # Visual foothold adaptation -------------------------------------------------------------
            self.vfa = VisualFootholdAdaptation(
                legs_order=self.legs_order, adaptation_strategy=cfg.locomotion_params['visual_foothold_adaptation']
            )
            # Visual swing adaptation, to avoid the terrain between the footholds
            self.vsa = VisualSwingAdaptation(
                swing_generator=self.stc.swing_generator,
                max_step_height=cfg.locomotion_params['reflex_max_step_height'],
                foot_radius=float(self.ik.env.mjModel.geom_size[self.ik.env._feet_geom_id.FL][0]),
                clearance=cfg.locomotion_params['swing_terrain_clearance'],
                legs_order=self.legs_order,
            )

        # Reference modulator (velocity modulator and integrators) --------------------------------
        self.use_velocity_modulator = cfg.locomotion_params['use_velocity_modulator']
        self.rm = ReferenceModulator()

        # Early Stance detector -------------------------------------------------------------------
        self.esd = EarlyStanceDetector(feet_geom_id)

        # Late touchdown controller, for the legs in stance that did not find the ground ----------
        self.use_late_touchdown = cfg.locomotion_params['use_late_touchdown']
        self.ltc = LateTouchdownController(position_gain_fb, velocity_gain_fb, legs_order=self.legs_order)

        self.current_contact = np.array([1, 1, 1, 1])
        self.previous_contact = np.array([1, 1, 1, 1])

    def update_state_and_reference(
        self,
        com_pos: np.ndarray,
        base_pos: np.ndarray,
        base_lin_vel: np.ndarray,
        base_ori_euler_xyz: np.ndarray,
        base_ang_vel: np.ndarray,
        feet_pos: LegsAttr,
        hip_pos: LegsAttr,
        joints_pos: LegsAttr,
        heightmaps,
        legs_order: tuple[str, str, str, str],
        simulation_dt: float,
        ref_base_lin_vel: np.ndarray,
        ref_base_ang_vel: np.ndarray,
        mujoco_contact: np.ndarray = None,
        joints_vel: LegsAttr = None,
        swing_heightmap=None,
    ) -> [dict, dict, list, LegsAttr, list, list, float, bool]:
        """Update the state and reference for the whole body controller, including the contact sequence, footholds, and terrain estimation.

        Args:
            com_pos (np.ndarray): center of mass position in world frame
            base_pos (np.ndarray): base position in world frame
            base_lin_vel (np.ndarray): base linear velocity in world frame
            base_ori_euler_xyz (np.ndarray): base orientation in euler angles in world frame
            base_ang_vel (np.ndarray): base angular velocity in base frame
            feet_pos (LegsAttr): feet positions in world frame
            hip_pos (LegsAttr): hip positions in world frame
            joints_pos (LegsAttr): joint positions
            heightmaps (dict): heightmaps for each leg
            legs_order (tuple[str, str, str, str]): order of the legs
            simulation_dt (float): simulation time step
            ref_base_lin_vel (np.ndarray): reference base linear velocity in world frame
            ref_base_ang_vel (np.ndarray): reference base angular velocity in world frame
            joints_vel (LegsAttr): joint velocities, used only by the 'kinodynamic' mpc with the full centroidal model
            swing_heightmap: elongated heightmap used to sample the terrain under the swings, only if not blind.
                If None, the swings do not consider the terrain

        Returns:
            state_current (dict): dictionary of the state of the robot that is used in the mpc
            ref_state (dict):  dictionary of the reference state of the robot that is used in the mpc
            contact_sequence (np.ndarray): this is an array, containing the contact sequence of the robot in the future
            ref_feet_pos (LegsAttr): where to step in world frame
            ref_feet_constraints (LegsAttr): constraints for the footholds in the world frame
            step_height (float): step height
            optimize_swing (bool), boolean to inform that the robot is in the apex, hence we can optimize step freq.
        """

        # Estimate the terrain slope, height, and robot elevation -------------------------------------------------------
        terrain_roll, terrain_pitch, terrain_height, robot_height = self.terrain_computation.compute_terrain_estimation(
            base_position=base_pos,
            yaw=base_ori_euler_xyz[2],
            feet_pos=self.frg.lift_off_positions,
            current_contact=self.current_contact,
        )
        #base_pos[2] = robot_height
        #com_pos[2] = robot_height #TODO, this is an error


        state_current = dict(
            position=com_pos + self.frg.com_pos_offset_w,  # manual com offset
            base_position=base_pos,
            linear_velocity=base_lin_vel,
            orientation=base_ori_euler_xyz,
            angular_velocity=base_ang_vel,
            foot_FL=feet_pos.FL,
            foot_FR=feet_pos.FR,
            foot_RL=feet_pos.RL,
            foot_RR=feet_pos.RR,
            joint_FL=joints_pos.FL,
            joint_FR=joints_pos.FR,
            joint_RL=joints_pos.RL,
            joint_RR=joints_pos.RR,
        )
        if joints_vel is not None:
            state_current |= {"joint_vel_" + leg: np.array(joints_vel[leg]) for leg in legs_order}

        # Modulate the desired velocity if the robot is in strange positions
        if self.use_velocity_modulator:
            ref_base_lin_vel, ref_base_ang_vel = self.rm.modulate_velocities(
                ref_base_lin_vel, ref_base_ang_vel, feet_pos, hip_pos, base_ori_euler_xyz[2], terrain_pitch
            )

        # Update the desired contact sequence ---------------------------
        if self.pgg.start_and_stop_activated:
            # stop the robot for energy efficency if there is no movement and its safe
            # only if activated by an an internal flag for now
            self.pgg.update_start_and_stop(
                feet_pos,
                hip_pos,
                self.frg.hip_offset_x,
                self.frg.hip_offset_y,
                base_pos,
                base_ori_euler_xyz,
                base_lin_vel,
                base_ang_vel,
                ref_base_lin_vel,
                ref_base_ang_vel,
                self.current_contact,
            )

        self.pgg.run(simulation_dt, self.pgg.step_freq)
        contact_sequence = self.pgg.compute_contact_sequence(
            contact_sequence_dts=self.contact_sequence_dts, contact_sequence_lenghts=self.contact_sequence_lenghts
        )

        self.previous_contact = copy.deepcopy(self.current_contact)
        self.current_contact = np.array(
            [contact_sequence[0][0], contact_sequence[1][0], contact_sequence[2][0], contact_sequence[3][0]]
        )

        # Compute the reference for the footholds ---------------------------------------------------
        self.frg.update_lift_off_positions(
            self.previous_contact,
            self.current_contact,
            feet_pos,
            legs_order,
            self.pgg.gait_type,
            base_pos,
            base_ori_euler_xyz,
        )
        self.frg.update_touch_down_positions(
            self.previous_contact,
            self.current_contact,
            feet_pos,
            legs_order,
            self.pgg.gait_type,
            base_pos,
            base_ori_euler_xyz,
        )
        ref_feet_pos = self.frg.compute_footholds_reference(
            base_position=base_pos,
            base_ori_euler_xyz=base_ori_euler_xyz,
            base_xy_lin_vel=base_lin_vel[0:2],
            ref_base_xy_lin_vel=ref_base_lin_vel[0:2],
            hips_position=hip_pos,
            com_height_nominal=cfg.locomotion_params['ref_z'],
        )

        # Adjust the footholds given the terrain, if there is a map ------------------------------------
        if cfg.locomotion_params['visual_foothold_adaptation'] != 'blind' and heightmaps is not None:
            time_adaptation = time.time()
            if self.stc.check_apex_condition(self.current_contact, interval=0.01) and self.vfa.initialized == False:
                for leg_id, leg_name in enumerate(legs_order):
                    heightmaps[leg_name].update_height_map(ref_feet_pos[leg_name], yaw=base_ori_euler_xyz[2])
                self.vfa.compute_adaptation(
                    legs_order, ref_feet_pos, hip_pos, heightmaps, base_lin_vel, base_ori_euler_xyz, base_ang_vel
                )
                # print("Adaptation time: ", time.time() - time_adaptation)

            if self.stc.check_full_stance_condition(self.current_contact):
                self.vfa.reset()

            ref_feet_pos, ref_feet_constraints = self.vfa.get_footholds_adapted(ref_feet_pos)

            if swing_heightmap is not None:
                ref_feet_pos = self.vsa.update_swing_terrain(
                    swing_heightmap,
                    self.current_contact,
                    self.previous_contact,
                    self.stc.swing_time,
                    self.stc.swing_period,
                    self.frg.lift_off_positions,
                    ref_feet_pos,
                    ref_base_lin_vel,
                    base_ori_euler_xyz[2],
                    footholds_adapted=self.vfa.initialized,
                )
                if cfg.mpc_params['type'] == 'kinodynamic':
                    # It follows the swing by itself, so the generator is needed before the mpc
                    self.stc.vision_swing_generators = self.vsa.update_swing_generators(
                        self.current_contact, self.stc.swing_time, self.stc.swing_generator, ref_feet_pos
                    )
        else:
            ref_feet_constraints = LegsAttr(FL=None, FR=None, RL=None, RR=None)

        

        # Update state reference ------------------------------------------------------------------------

        # Rotate the reference base linear velocity to the terrain frame. The slope is estimated in the heading
        # frame, so the velocity is brought there and back to the world frame at the end
        R_H2W = R.from_euler("z", base_ori_euler_xyz[2]).as_matrix()
        ref_base_lin_vel = R_H2W.T @ ref_base_lin_vel
        ref_base_lin_vel = R.from_euler("xyz", [terrain_roll, terrain_pitch, 0]).as_matrix() @ ref_base_lin_vel
        ref_base_lin_vel = R_H2W @ ref_base_lin_vel

        
        ref_pos = np.array([0, 0, cfg.hip_height])
        ref_pos[2] = cfg.locomotion_params["ref_z"] + terrain_height
        # Since the MPC close in CoM position, but usually we have desired height for the base,
        # we modify the reference to bring the base at the desired height and not the CoM
        ref_pos[2] -= base_pos[2] - (com_pos[2] + self.frg.com_pos_offset_w[2])

        ref_orientation = np.array([terrain_roll, terrain_pitch, 0.0])

        # Integral action on height, linear velocities, roll, pitch and yaw rate, as an offset on the reference
        ref_pos, ref_base_lin_vel, ref_orientation, ref_base_ang_vel = self.rm.integrate_references(
            state_current, ref_pos, ref_base_lin_vel, ref_orientation, ref_base_ang_vel, simulation_dt
        )

        ref_state = {}
        ref_state |= dict(
            ref_foot_FL=ref_feet_pos.FL.reshape((1, 3)),
            ref_foot_FR=ref_feet_pos.FR.reshape((1, 3)),
            ref_foot_RL=ref_feet_pos.RL.reshape((1, 3)),
            ref_foot_RR=ref_feet_pos.RR.reshape((1, 3)),
            ref_foot_constraints_FL=ref_feet_constraints.FL,
            ref_foot_constraints_FR=ref_feet_constraints.FR,
            ref_foot_constraints_RL=ref_feet_constraints.RL,
            ref_foot_constraints_RR=ref_feet_constraints.RR,
            # Also update the reference base linear velocity and
            ref_linear_velocity=ref_base_lin_vel,
            ref_angular_velocity=ref_base_ang_vel,
            ref_orientation=ref_orientation,
            ref_position=ref_pos,
        )

        if cfg.mpc_params['type'] == 'kinodynamic':
            # The kinodynamic mpc computes by itself the trajectory of the feet along the horizon,
            # it needs only the status of the swing
            ref_state["swing_status"] = dict(
                swing_time=list(self.stc.swing_time),
                lift_off=[np.array(self.frg.lift_off_positions[leg], dtype=float) for leg in legs_order],
                hitmoments=[self.esd.hitmoments[leg] for leg in legs_order],
                hitpoints=[self.esd.hitpoints[leg] for leg in legs_order],
                next_steps_height_enhancement=getattr(
                    self.stc.swing_generator, "reflex_next_steps_height_enhancement", False
                ),
                vision_swing_generators=list(self.stc.vision_swing_generators),
                phase_signal=self.pgg.phase_signal,
                step_freq=self.pgg.step_freq,
                duty_factor=self.pgg.duty_factor,
            )

        # -------------------------------------------------------------------------------------------------

        if cfg.mpc_params['optimize_step_freq']:
            # we can always optimize the step freq, or just at the apex of the swing
            # to avoid possible jittering in the solution
            optimize_swing = self.stc.check_touch_down_condition(self.current_contact, self.previous_contact, contact_sequence, lookahead=3)
        else:
            optimize_swing = 0

        return state_current, ref_state, contact_sequence, self.step_height, optimize_swing

    def compute_stance_and_swing_torque(
        self,
        simulation_dt: float,
        qpos: np.ndarray,
        qvel: np.ndarray,
        feet_jac: LegsAttr,
        feet_jac_dot: LegsAttr,
        feet_pos: LegsAttr,
        feet_vel: LegsAttr,
        legs_qfrc_passive: LegsAttr,
        legs_qfrc_bias: LegsAttr,
        legs_mass_matrix: LegsAttr,
        nmpc_GRFs: LegsAttr,
        nmpc_footholds: LegsAttr,
        legs_qpos_idx: LegsAttr,
        legs_qvel_idx: LegsAttr,
        tau: LegsAttr,
        optimize_swing: int,
        best_sample_freq: float,
        nmpc_joints_pos,
        nmpc_joints_vel,
        nmpc_joints_acc,
        nmpc_predicted_state,
        mujoco_contact: np.ndarray = None,
    ) -> LegsAttr:
        """Compute the stance and swing torque.

        Args:
            simulation_dt (float): simulation time step
            qvel (np.ndarray): joint velocities
            feet_jac (LegsAttr): feet jacobian
            feet_jac_dot (LegsAttr): derivative of the jacobian
            feet_pos (LegsAttr): feet positions in world frame
            feet_vel (LegsAttr): feet velocities in world frame
            legs_qfrc_passive (LegsAttr): passive forces and torques
            legs_qfrc_bias (LegsAttr): joint forces and torques
            legs_mass_matrix (LegsAttr): mass matrix of the legs
            nmpc_GRFs (LegsAttr): ground reaction forces from the MPC in world frame
            nmpc_footholds (LegsAttr): footholds from the MPC in world frame
            legs_qvel_idx (LegsAttr): joint velocities index
            tau (LegsAttr): joint torques
            optimize_swing (int): flag to signal that we need to update the swing trajectory time
            best_sample_freq (float): best sample frequency obtained from the
                                      sampling optimization or the batched ocp

        Returns:
            LegsAttr: joint torques
        """

        # If we have optimized the gait, we set all the timing parameters
        if optimize_swing == 1:
            self.pgg.step_freq = np.array([best_sample_freq])[0]
            self.frg.stance_time = (1 / self.pgg.step_freq) * self.pgg.duty_factor
            swing_period = (1 - self.pgg.duty_factor) * (1 / self.pgg.step_freq)
            self.stc.regenerate_swing_trajectory_generator(step_height=self.step_height, swing_period=swing_period)

        
        # Update the Early Stance Detector for Reflexes
        self.esd.update_detection(feet_pos, self.last_des_foot_pos, lift_off=self.frg.lift_off_positions, touch_down=nmpc_footholds, 
                        swing_time=self.stc.swing_time, swing_period=self.stc.swing_period, 
                        current_contact=self.current_contact, previous_contact=self.previous_contact, mujoco_contact=mujoco_contact,
                        stc=self.stc)


        # Compute Stance Torque ---------------------------------------------------------------------------
        # Reuse the joint Jacobian blocks for torque and velocity targets.
        joint_jacobians = LegsAttr(**{
            leg: feet_jac[leg][:, legs_qvel_idx[leg]] for leg in self.legs_order
        })
        for leg in self.legs_order:
            tau[leg] = -joint_jacobians[leg].T @ nmpc_GRFs[leg]

        self.stc.update_swing_time(self.current_contact, self.legs_order, simulation_dt)

        # Compute Swing Torque ------------------------------------------------------------------------------
        des_foot_pos = LegsAttr(FL=None, FR=None, RL=None, RR=None)
        des_foot_vel = LegsAttr(FL=None, FR=None, RL=None, RR=None)

        if cfg.locomotion_params['visual_foothold_adaptation'] != 'blind' and cfg.mpc_params['type'] != 'kinodynamic':
            self.stc.vision_swing_generators = self.vsa.update_swing_generators(
                self.current_contact, self.stc.swing_time, self.stc.swing_generator, nmpc_footholds
            )

        # The swing controller is in the end-effector space, except for the kinodynamic mpc that gives directly
        # the references of the joints
        for leg_id, leg_name in enumerate(self.legs_order):
            if self.current_contact[leg_id] == 0 and cfg.mpc_params['type'] == 'kinodynamic':
                tau[leg_name] = self.stc.compute_swing_control_joint_space(
                    nmpc_joints_pos[leg_name],
                    nmpc_joints_vel[leg_name],
                    nmpc_joints_acc[leg_name],
                    qpos[legs_qpos_idx[leg_name]],
                    qvel[legs_qvel_idx[leg_name]],
                    legs_mass_matrix[leg_name],
                    legs_qfrc_bias[leg_name],
                )
                # The mpc replans from the measured joints, so the early stance detector has to compare the foot
                # with the swing trajectory
                des_foot_pos[leg_name], _, _ = self.stc.compute_swing_references(
                    leg_id,
                    self.stc.swing_time[leg_id],
                    self.frg.lift_off_positions[leg_name],
                    nmpc_footholds[leg_name],
                    self.esd.hitmoments[leg_name],
                    self.esd.hitpoints[leg_name],
                )
            elif (
                self.current_contact[leg_id] == 0
            ):  # If in swing phase, compute the swing trajectory tracking control.
                tau[leg_name], des_foot_pos[leg_name], des_foot_vel[leg_name] = (
                    self.stc.compute_swing_control_cartesian_space(
                        leg_id=leg_id,
                        q_dot=qvel[legs_qvel_idx[leg_name]],
                        J=joint_jacobians[leg_name],
                        J_dot=feet_jac_dot[leg_name][:, legs_qvel_idx[leg_name]],
                        lift_off=self.frg.lift_off_positions[leg_name],
                        touch_down=nmpc_footholds[leg_name],
                        foot_pos=feet_pos[leg_name],
                        foot_vel=feet_vel[leg_name],
                        h=legs_qfrc_bias[leg_name],
                        mass_matrix=legs_mass_matrix[leg_name],
                        early_stance_hitmoments=self.esd.hitmoments[leg_name],
                        early_stance_hitpoints=self.esd.hitpoints[leg_name],
                    )
                )
            else:
                des_foot_pos[leg_name] = nmpc_footholds[leg_name]
                # des_foot_pos[leg_name] = self.frg.touch_down_positions[leg_name]
                des_foot_vel[leg_name] = np.zeros(3)


        # Keep in place the feet that should be in stance but are still in the air
        if self.use_late_touchdown:
            late_legs = self.ltc.compute_control(
                dt=simulation_dt,
                current_contact=self.current_contact,
                base_pos=qpos[0:3],
                base_lin_vel=qvel[0:3],
                feet_pos=feet_pos,
                feet_vel=feet_vel,
                joints_vel=LegsAttr(**{leg: qvel[legs_qvel_idx[leg]] for leg in self.legs_order}),
                joint_jacobians=joint_jacobians,
                joint_jacobians_dot=LegsAttr(**{
                    leg: feet_jac_dot[leg][:, legs_qvel_idx[leg]] for leg in self.legs_order
                }),
                legs_mass_matrix=legs_mass_matrix,
                legs_qfrc_bias=legs_qfrc_bias,
                nmpc_GRFs=nmpc_GRFs,
                tau=tau,
                des_foot_pos=des_foot_pos,
                des_foot_vel=des_foot_vel,
            )
        else: 
            late_legs = np.zeros(4, dtype=bool)

        self.last_des_foot_pos = des_foot_pos

        # Compensate for friction -------------------------------------------------------------
        # The friction is evaluated on the reference joint velocity, not on the measured one. A Coulomb term
        # driven by the measured velocity is a negative damping of slope frictionloss/eps, much larger than the
        # joint PD damping, and makes the joints vibrate on the real robot. Only swing legs are compensated,
        # in stance the friction helps holding the posture.
        if self.use_friction_compensation:
            for leg_id, leg_name in enumerate(self.legs_order):
                if self.current_contact[leg_id] == 1:
                    continue

                if cfg.mpc_params['type'] == 'kinodynamic':
                    ref_leg_qvel = nmpc_joints_vel[leg_name]
                else:
                    # The swing reference is in world frame, so remove the foot velocity due to the base motion
                    base_foot_vel = feet_jac[leg_name][:, 0:6] @ qvel[0:6]
                    ref_leg_qvel = np.linalg.pinv(joint_jacobians[leg_name]) @ (des_foot_vel[leg_name] - base_foot_vel)
                # pinv blows up near singular poses (knee stretched), the saturation bounds the viscous term
                ref_leg_qvel = np.clip(ref_leg_qvel, -self.friction_compensation_max_vel, self.friction_compensation_max_vel)

                friction = self.legs_damping[leg_name] * ref_leg_qvel + self.legs_frictionloss[leg_name] * np.tanh(
                    ref_leg_qvel / self.friction_compensation_vel_eps
                )
                tau[leg_name] += self.friction_compensation_ratio * friction


        # Compute PD targets for the joints ----------------------------------------------------------------
        if cfg.mpc_params['type'] != 'kinodynamic':
            qpos_predicted = copy.deepcopy(qpos)
            # TODO use predicted rotation too
            # qpos_predicted[0:3] = nmpc_predicted_state[0:3]
            temp = self.ik.compute_solution(
                qpos_predicted, des_foot_pos.FL, des_foot_pos.FR, des_foot_pos.RL, des_foot_pos.RR
            )

            des_joints_pos = LegsAttr(
                FL=np.array(temp[0:3]).reshape((3,)),
                FR=np.array(temp[3:6]).reshape((3,)),
                RL=np.array(temp[6:9]).reshape((3,)),
                RR=np.array(temp[9:12]).reshape((3,)),
            )

            # TODO This should be done over the desired joint positions jacobian
            des_joints_vel = LegsAttr(FL=None, FR=None, RL=None, RR=None)
            for leg_id, leg in enumerate(self.legs_order):
                if self.current_contact[leg_id] == 0 or late_legs[leg_id]:
                    des_joints_vel[leg] = np.linalg.pinv(joint_jacobians[leg]) @ des_foot_vel[leg]
                else:
                    # A stance foot has zero desired velocity, including at singular poses.
                    des_joints_vel[leg] = np.zeros(3)

        else:
            # In the case of the kinodynamic model, we just use the NMPC predicted joints
            # (copied, since they are saturated below)
            des_joints_pos = copy.deepcopy(nmpc_joints_pos)
            des_joints_vel = copy.deepcopy(nmpc_joints_vel)

        # Saturate of desired joint positions and velocities
        max_joints_pos_difference = 3.0
        max_joints_vel_difference = 10.0

        # Calculate the difference
        actual_joints_pos = LegsAttr(**{leg_name: qpos[legs_qpos_idx[leg_name]] for leg_name in self.legs_order})
        actual_joints_vel = LegsAttr(**{leg_name: qvel[legs_qvel_idx[leg_name]] for leg_name in self.legs_order})

        # Saturate the difference for each leg
        for leg in ["FL", "FR", "RL", "RR"]:
            joints_pos_difference = des_joints_pos[leg] - actual_joints_pos[leg]
            saturated_joints_pos_difference = np.clip(
                joints_pos_difference, -max_joints_pos_difference, max_joints_pos_difference
            )
            des_joints_pos[leg] = actual_joints_pos[leg] + saturated_joints_pos_difference

            joints_vel_difference = des_joints_vel[leg] - actual_joints_vel[leg]
            saturated_joints_vel_difference = np.clip(
                joints_vel_difference, -max_joints_vel_difference, max_joints_vel_difference
            )
            des_joints_vel[leg] = actual_joints_vel[leg] + saturated_joints_vel_difference

        return tau, des_joints_pos, des_joints_vel

    def reset(self, initial_feet_pos: LegsAttr):
        """Reset the whole body interface

        Args:
            initial_feet_pos (LegsAttr): initial feet positions
        """

        self.pgg.reset()
        # self.frg.reset()
        # self.stc.reset()
        # self.terrain_computation.reset()
        self.frg.lift_off_positions = initial_feet_pos
        self.rm.reset()
        self.ltc.reset()
        if cfg.locomotion_params['visual_foothold_adaptation'] != 'blind':
            self.vfa.reset()
            self.vsa.reset()
            self.stc.vision_swing_generators = [None, None, None, None]
        self.current_contact = np.array([1, 1, 1, 1])
        return
