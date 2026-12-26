# Description: This file contains the class Centroidal_Model that defines the
# prediction model used by the MPC

# Authors: Giulio Turrisi -

import pathlib

import casadi as cs
import gym_quadruped
import mujoco
import numpy as np
from acados_template import AcadosModel
from adam import Representations
from adam.casadi import KinDynComputations

import quadruped_pympc.config as config

# Dynamics of the base:
# - use_centroidal_model = True: single rigid body, the inertia is a parameter. With use_fixed_inertia = True it is
#   the same along the horizon, with False each stage has the one of the joints predicted by the previous solution.
#   Inside the symbolic dynamics it would give the same performance, but with a solve ~2.5 times slower
# - use_centroidal_model = False: full centroidal dynamics, with the momentum of the moving legs (use_fixed_inertia
#   is ignored). Experimental: ~3 times slower, and in simulation less robust than the single rigid body
use_fixed_inertia = True
use_centroidal_model = True

LEGS_ORDER = ("FL", "FR", "RL", "RR")


# Class that defines the prediction model of the NMPC
class KinoDynamic_Model:
    def __init__(self) -> None:
        # The kinematics comes from the same MJCF used by the simulator, hence it is available for all the robots
        mjcf_path = pathlib.Path(gym_quadruped.__file__).parent / "robot_model" / config.robot_cfg.mjcf_filename
        mj_model = mujoco.MjModel.from_xml_path(str(mjcf_path))
        joint_list = [joint for leg in LEGS_ORDER for joint in config.robot_leg_joints[leg]]

        # Joints of the home configuration, used by the mpc as (small) regularization
        home_qpos = mj_model.key_qpos[0]
        self.nominal_joints_position = np.array([home_qpos[mj_model.joint(joint).qposadr[0]] for joint in joint_list])

        # Joints angles at which the MJCF is defined. MuJoCo rotates the joints by (qpos - qpos0), ADAM by qpos
        qpos0 = mj_model.qpos0.copy()
        if config.qpos0_js is not None:
            qpos0[7:] = config.qpos0_js
        self.joints_zero = np.array([qpos0[mj_model.joint(joint).qposadr[0]] for joint in joint_list])

        self.kindyn = KinDynComputations.from_mujoco_model(mj_model, joints_name_list=joint_list)
        self.kindyn.set_frame_velocity_representation(representation=Representations.MIXED_REPRESENTATION)
        # Foot = body of the foot geom, plus the constant offset of the geom in that body
        self.forward_kinematics_fun = {}
        self.foot_offset = {}
        for leg in LEGS_ORDER:
            geom_id = mj_model.geom(config.robot_feet_geom_names[leg]).id
            body_name = mj_model.body(mj_model.geom_bodyid[geom_id]).name
            self.forward_kinematics_fun[leg] = self.kindyn.forward_kinematics_fun(body_name)
            self.foot_offset[leg] = mj_model.geom_pos[geom_id].copy()

        self.composite_inertia_fun = self.create_composite_inertia_function(mj_model)

        # Define state and its casadi variables
        com_position_x = cs.SX.sym("com_position_x")
        com_position_y = cs.SX.sym("com_position_y")
        com_position_z = cs.SX.sym("com_position_z")

        com_velocity_x = cs.SX.sym("com_velocity_x")
        com_velocity_y = cs.SX.sym("com_velocity_y")
        com_velocity_z = cs.SX.sym("com_velocity_z")

        roll = cs.SX.sym("roll", 1, 1)
        pitch = cs.SX.sym("pitch", 1, 1)
        yaw = cs.SX.sym("yaw", 1, 1)
        omega_x = cs.SX.sym("omega_x", 1, 1)
        omega_y = cs.SX.sym("omega_y", 1, 1)
        omega_z = cs.SX.sym("omega_z", 1, 1)

        joint_position_fl = cs.SX.sym("joint_position_fl", 3, 1)
        joint_position_fr = cs.SX.sym("joint_position_fr", 3, 1)
        joint_position_rl = cs.SX.sym("joint_position_rl", 3, 1)
        joint_position_rr = cs.SX.sym("joint_position_rr", 3, 1)

        self.states = cs.vertcat(
            com_position_x,
            com_position_y,
            com_position_z,
            com_velocity_x,
            com_velocity_y,
            com_velocity_z,
            roll,
            pitch,
            yaw,
            omega_x,
            omega_y,
            omega_z,
            joint_position_fl,
            joint_position_fr,
            joint_position_rl,
            joint_position_rr,
        )

        # Define state dot
        self.states_dot = cs.vertcat(
            cs.SX.sym("linear_com_vel", 3, 1),
            cs.SX.sym("linear_com_acc", 3, 1),
            cs.SX.sym("euler_rates_base", 3, 1),
            cs.SX.sym("angular_acc_base", 3, 1),
            cs.SX.sym("joint_vel_FL", 3, 1),
            cs.SX.sym("joint_vel_FR", 3, 1),
            cs.SX.sym("joint_vel_RL", 3, 1),
            cs.SX.sym("joint_vel_RR", 3, 1),
        )

        # Define input and its casadi variables
        joint_velocity_fl = cs.SX.sym("joint_velocity_fl", 3, 1)
        joint_velocity_fr = cs.SX.sym("joint_velocity_fr", 3, 1)
        joint_velocity_rl = cs.SX.sym("joint_velocity_rl", 3, 1)
        joint_velocity_rr = cs.SX.sym("joint_velocity_rr", 3, 1)

        foot_force_fl = cs.SX.sym("foot_force_fl", 3, 1)
        foot_force_fr = cs.SX.sym("foot_force_fr", 3, 1)
        foot_force_rl = cs.SX.sym("foot_force_rl", 3, 1)
        foot_force_rr = cs.SX.sym("foot_force_rr", 3, 1)

        self.inputs = cs.vertcat(
            joint_velocity_fl,
            joint_velocity_fr,
            joint_velocity_rl,
            joint_velocity_rr,
            foot_force_fl,
            foot_force_fr,
            foot_force_rl,
            foot_force_rr,
        )

        # Usefull for debug what things goes where in y_ref in the compute_control function,
        # because there are a lot of variables
        self.y_ref = cs.vertcat(self.states, self.inputs)

        # Define acados parameters that can be changed at runtine
        self.stanceFL = cs.SX.sym("stanceFL", 1, 1)
        self.stanceFR = cs.SX.sym("stanceFR", 1, 1)
        self.stanceRL = cs.SX.sym("stanceRL", 1, 1)
        self.stanceRR = cs.SX.sym("stanceRR", 1, 1)
        self.stance_param = cs.vertcat(self.stanceFL, self.stanceFR, self.stanceRL, self.stanceRR)

        self.mu_friction = cs.SX.sym("mu_friction", 1, 1)
        self.stance_proximity = cs.SX.sym("stanceProximity", 4, 1)
        self.base_position = cs.SX.sym("base_position", 3, 1)
        self.base_yaw = cs.SX.sym("base_yaw", 1, 1)

        self.external_wrench = cs.SX.sym("external_wrench", 6, 1)

        self.inertia = cs.SX.sym("inertia", 9, 1)
        self.mass = cs.SX.sym("mass", 1, 1)
        # Position of the base wrt the com, in base frame. The state has the com, the kinematics starts from the base
        self.base_offset = cs.SX.sym("base_offset", 3, 1)
        self.gravity_constant = config.gravity_constant

    def create_composite_inertia_function(self, mj_model) -> cs.Function:
        """
        Inertial properties of the whole robot as a function of the joints only, in base frame.

        The mass matrix of ADAM has the same information, but it is a (18, 18) matrix that depends also on the pose
        of the base: its derivatives are ~7 times more expensive for the solver. Here, each leg is a separate sum
        over its few bodies, that depends only on the 3 joints of the leg.

        Returns:
            Function of the (12,) joints positions, with outputs
                com: (3,) position of the com wrt the base
                com_jacobian: (3, 12) d(com)/d(joints)
                inertia: (3, 3) composite inertia about the com
                momentum_matrix: (3, 12) angular momentum about the com due to the joints velocities
        """
        joints = cs.SX.sym("joints", 12, 1)
        q = joints - self.joints_zero
        total_mass = mj_model.body_mass.sum()

        first_moment = cs.SX.zeros(3, 1)  # sum of mass * com
        first_moment_jacobian = cs.SX.zeros(3, 12)
        inertia = cs.SX.zeros(3, 3)  # about the base origin
        momentum_matrix = cs.SX.zeros(3, 12)  # about the base origin

        def add_body(body_id, H, motion_axes):
            nonlocal first_moment, first_moment_jacobian, inertia, momentum_matrix
            mass = mj_model.body_mass[body_id]
            if mass == 0:
                return
            R_inertial = np.zeros(9)
            mujoco.mju_quat2Mat(R_inertial, mj_model.body_iquat[body_id])
            R_inertial = R_inertial.reshape(3, 3)
            inertia_body = R_inertial @ np.diag(mj_model.body_inertia[body_id]) @ R_inertial.T

            com = H[0:3, 3] + H[0:3, 0:3] @ mj_model.body_ipos[body_id]
            inertia_com = H[0:3, 0:3] @ inertia_body @ H[0:3, 0:3].T
            first_moment += mass * com
            inertia += inertia_com + mass * (cs.dot(com, com) * cs.SX.eye(3) - com @ com.T)
            for joint_id, axis in motion_axes:
                com_velocity = cs.jacobian(com, joints[joint_id])
                first_moment_jacobian[:, joint_id] += mass * com_velocity
                momentum_matrix[:, joint_id] += inertia_com @ axis + mass * cs.cross(com, com_velocity)

        # Every body belongs to the base, or to the leg of the closest joint above it in the kinematic tree
        joint_index = {
            mj_model.joint(joint).id: 3 * leg_id + i
            for leg_id, leg in enumerate(LEGS_ORDER)
            for i, joint in enumerate(config.robot_leg_joints[leg])
        }
        base_id = mj_model.jnt_bodyid[0]
        for body_id in range(1, mj_model.nbody):
            H = cs.SX.eye(4)
            motion_axes = []
            if body_id != base_id:
                H = self.kindyn.forward_kinematics_fun(mj_model.body(body_id).name)(cs.SX.eye(4), q)
                parent = body_id
                while parent != base_id:
                    joint = mj_model.body_jntadr[parent]
                    if joint in joint_index:
                        H_joint = self.kindyn.forward_kinematics_fun(mj_model.body(parent).name)(cs.SX.eye(4), q)
                        motion_axes.append((joint_index[joint], H_joint[0:3, 0:3] @ mj_model.jnt_axis[joint]))
                    parent = mj_model.body_parentid[parent]
            add_body(body_id, H, motion_axes)

        # Move everything from the base origin to the com
        com = first_moment / total_mass
        com_jacobian = first_moment_jacobian / total_mass
        inertia -= total_mass * (cs.dot(com, com) * cs.SX.eye(3) - com @ com.T)
        momentum_matrix -= total_mass * cs.skew(com) @ com_jacobian

        outputs = cs.cse([com, com_jacobian, inertia, momentum_matrix])
        return cs.Function(
            "composite_inertia", [joints], outputs, ["joints"], ["com", "com_jacobian", "inertia", "momentum_matrix"]
        )

    def compute_b_R_w(self, roll: float, pitch: float, yaw: float) -> np.ndarray:
        # Z Y X rotations!
        Rx = cs.SX.eye(3)
        Rx[0, 0] = 1
        Rx[0, 1] = 0
        Rx[0, 2] = 0
        Rx[1, 0] = 0
        Rx[1, 1] = cs.cos(roll)
        Rx[1, 2] = cs.sin(roll)
        Rx[2, 0] = 0
        Rx[2, 1] = -cs.sin(roll)
        Rx[2, 2] = cs.cos(roll)

        Ry = cs.SX.eye(3)
        Ry[0, 0] = cs.cos(pitch)
        Ry[0, 1] = 0
        Ry[0, 2] = -cs.sin(pitch)
        Ry[1, 0] = 0
        Ry[1, 1] = 1
        Ry[1, 2] = 0
        Ry[2, 0] = cs.sin(pitch)
        Ry[2, 1] = 0
        Ry[2, 2] = cs.cos(pitch)

        Rz = cs.SX.eye(3)
        Rz[0, 0] = cs.cos(yaw)
        Rz[0, 1] = cs.sin(yaw)
        Rz[0, 2] = 0
        Rz[1, 0] = -cs.sin(yaw)
        Rz[1, 1] = cs.cos(yaw)
        Rz[1, 2] = 0
        Rz[2, 0] = 0
        Rz[2, 1] = 0
        Rz[2, 2] = 1

        b_R_w = Rx @ Ry @ Rz
        return b_R_w

    def compute_base_motion(self, states, joint_velocities, base_offset, inertia):
        """
        Angular velocity of the base and motion of the base wrt the com, all in base frame.

        With the single rigid body model, they are the state and a constant offset. With the full centroidal model,
        the state [9:12] is the angular momentum about the com, h = I(q) w + A(q) dq, normalized with the constant
        inertia of the parameters to have the units of an angular velocity. Having the momentum in the state, its
        derivative is given only by the external forces and the joints accelerations are not needed.

        Returns:
            angular velocity (3,), position (3,) and velocity (3,) of the base wrt the com
        """
        if use_centroidal_model:
            return states[9:12], base_offset, cs.SX.zeros(3, 1)

        com, com_jacobian, inertia_q, momentum_matrix = self.composite_inertia_fun(states[12:24])
        w = cs.inv(inertia_q) @ (inertia @ states[9:12] - momentum_matrix @ joint_velocities)
        return w, -com, -com_jacobian @ joint_velocities

    def compute_feet_kinematics(self, states, joint_velocities, base_offset, inertia):
        """
        Feet positions and velocities in world frame. The velocities are the time derivative of the positions
        along the prediction model.

        Args:
            states: (24,) state of the model
            joint_velocities: (12,) joint velocities
            base_offset: (3,) position of the base wrt the com, in base frame
            inertia: (3, 3) inertia of the parameters

        Returns:
            Two lists with the (3,) positions and velocities of FL, FR, RL, RR
        """
        w, base_offset, base_offset_velocity = self.compute_base_motion(states, joint_velocities, base_offset, inertia)
        w_R_b = self.compute_b_R_w(states[6], states[7], states[8]).T
        feet_positions, feet_velocities = [], []
        for leg_id, leg in enumerate(LEGS_ORDER):
            H_b = self.forward_kinematics_fun[leg](cs.SX.eye(4), states[12:24] - self.joints_zero)
            foot_b = cs.simplify(H_b[0:3, 3] + H_b[0:3, 0:3] @ self.foot_offset[leg])
            joints_leg = slice(12 + 3 * leg_id, 15 + 3 * leg_id)
            J_b = cs.jacobian(foot_b, states[joints_leg])

            foot_com_b = base_offset + foot_b
            foot_vel_b = cs.cross(w, foot_com_b) + base_offset_velocity + J_b @ joint_velocities[3 * leg_id : 3 * leg_id + 3]
            feet_positions.append(states[0:3] + w_R_b @ foot_com_b)
            feet_velocities.append(states[3:6] + w_R_b @ foot_vel_b)
        return feet_positions, feet_velocities

    def forward_dynamics(self, states: np.ndarray, inputs: np.ndarray, param: np.ndarray) -> cs.SX:
        """
        This method computes the symbolic forward dynamics of the robot. It is used inside
        Acados to compute the prediction model. It fill the same variables as the one in
        self.states_dot.

        Args:
            states: A numpy array of shape (24,) representing the current state of the robot.
            inputs: A numpy array of shape (24,) representing the inputs to the robot.
            param: A numpy array of shape (32,) representing the parameters (contact status, inertia, ...) of the robot.

        Returns:
            A CasADi SX object of shape (24,) representing the predicted state of the robot.
        """

        # Saving for clarity a bunch of variables
        joint_velocity_fl = inputs[0:3]
        joint_velocity_fr = inputs[3:6]
        joint_velocity_rl = inputs[6:9]
        joint_velocity_rr = inputs[9:12]
        foot_force_fl = inputs[12:15]
        foot_force_fr = inputs[15:18]
        foot_force_rl = inputs[18:21]
        foot_force_rr = inputs[21:24]

        com_position = states[0:3]
        stanceFL = param[0]
        stanceFR = param[1]
        stanceRL = param[2]
        stanceRR = param[3]

        external_wrench_linear = param[13:16]
        external_wrench_angular = param[16:19]

        # FINAL linear_com_vel STATE (1)
        linear_com_vel = states[3:6]

        # Start to write the component of euler_rates_base and angular_acc_base STATES
        joints_velocities = inputs[0:12]
        mass = param[28]
        base_offset = param[29:32]
        inertia = param[19:28].reshape((3, 3))
        w, _, _ = self.compute_base_motion(states, joints_velocities, base_offset, inertia)
        roll = states[6]
        pitch = states[7]
        yaw = states[8]

        conj_euler_rates = cs.SX.eye(3)
        conj_euler_rates[1, 1] = cs.cos(roll)
        conj_euler_rates[2, 2] = cs.cos(pitch) * cs.cos(roll)
        conj_euler_rates[2, 1] = -cs.sin(roll)
        conj_euler_rates[0, 2] = -cs.sin(pitch)
        conj_euler_rates[1, 2] = cs.cos(pitch) * cs.sin(roll)

        # FINAL euler_rates_base STATE (3)
        euler_rates_base = cs.inv(conj_euler_rates) @ w

        b_R_w = self.compute_b_R_w(roll, pitch, yaw)

        # Compute feet positions and velocities via ADAM
        feet_positions, feet_velocities = self.compute_feet_kinematics(states, joints_velocities, base_offset, inertia)
        self.foot_position_fl, self.foot_position_fr, self.foot_position_rl, self.foot_position_rr = feet_positions
        self.foot_velocity_fl, self.foot_velocity_fr, self.foot_velocity_rl, self.foot_velocity_rr = feet_velocities

        # FINAL linear_com_acc STATE (2)
        temp = foot_force_fl @ stanceFL
        temp += foot_force_fr @ stanceFR
        temp += foot_force_rl @ stanceRL
        temp += foot_force_rr @ stanceRR
        temp += external_wrench_linear
        gravity = np.array([0, 0, -self.gravity_constant])
        linear_com_acc = (1 / mass) @ temp + gravity

        # FINAL euler_rates_base STATE (3)
        temp2 = cs.skew(self.foot_position_fl - com_position) @ foot_force_fl @ stanceFL
        temp2 += cs.skew(self.foot_position_fr - com_position) @ foot_force_fr @ stanceFR
        temp2 += cs.skew(self.foot_position_rl - com_position) @ foot_force_rl @ stanceRL
        temp2 += cs.skew(self.foot_position_rr - com_position) @ foot_force_rr @ stanceRR
        temp2 = temp2 + external_wrench_angular
        if use_centroidal_model:
            angular_acc_base = cs.inv(inertia) @ (b_R_w @ temp2 - cs.skew(w) @ inertia @ w)
        else:
            # Derivative of the (normalized) angular momentum about the com, in base frame
            angular_acc_base = cs.inv(inertia) @ (b_R_w @ temp2 - cs.skew(w) @ inertia @ states[9:12])

        # FINAL linear_foot_vel STATES (5,6,7,8)
        linear_joint_vel_FL = joint_velocity_fl
        linear_joint_vel_FR = joint_velocity_fr
        linear_joint_vel_RL = joint_velocity_rl
        linear_joint_vel_RR = joint_velocity_rr

        # The order of the return should be equal to the order of the states_dot
        states_dot = cs.vertcat(
            linear_com_vel,
            linear_com_acc,
            euler_rates_base,
            angular_acc_base,
            linear_joint_vel_FL,
            linear_joint_vel_FR,
            linear_joint_vel_RL,
            linear_joint_vel_RR,
        )
        return states_dot if use_centroidal_model else cs.cse(states_dot)

    def export_robot_model(self) -> AcadosModel:
        """
        This method set some general properties of the NMPC, such as the params,
        prediction mode, etc...! It will be called in centroidal_nmpc.py
        """

        # dynamics
        self.param = cs.vertcat(
            self.stance_param,
            self.mu_friction,
            self.stance_proximity,
            self.base_position,
            self.base_yaw,
            self.external_wrench,
            self.inertia,
            self.mass,
            self.base_offset,
        )
        f_expl = self.forward_dynamics(self.states, self.inputs, self.param)
        f_impl = self.states_dot - f_expl

        acados_model = AcadosModel()
        acados_model.f_impl_expr = f_impl
        acados_model.f_expl_expr = f_expl
        acados_model.x = self.states
        acados_model.xdot = self.states_dot
        acados_model.u = self.inputs
        acados_model.p = self.param
        acados_model.name = "kinodynamic_model"

        return acados_model
