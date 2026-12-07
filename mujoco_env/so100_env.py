"""
Authentic MuJoCo Simulation Environment for the ThinkRobotics SO-ARM101 (Hugging Face LeRobot).
Uses the official Google DeepMind MuJoCo Menagerie `trs_so_arm100` CAD model.
Supports Multi-Task RL and acts as the Bidirectional Physics Supervisor.
"""

import os
import math
import numpy as np
import mujoco

# Joint configurations mapped to Feetech STS3215 servo IDs
JOINT_CONFIGS = [
    {"name": "Rotation",    "id": 1, "deg_min": -110.0, "deg_max": 110.0, "tick_center": 2048, "rad_min": -1.92, "rad_max": 1.92},
    {"name": "Pitch",       "id": 2, "deg_min": -100.0, "deg_max": 100.0, "tick_center": 2048, "rad_min": -1.74, "rad_max": 1.74},
    {"name": "Elbow",       "id": 3, "deg_min": -100.0, "deg_max":  95.0, "tick_center": 2048, "rad_min": -1.74, "rad_max": 1.66},
    {"name": "Wrist_Pitch", "id": 4, "deg_min":  -95.0, "deg_max":  95.0, "tick_center": 2048, "rad_min": -1.66, "rad_max": 1.66},
    {"name": "Wrist_Roll",  "id": 5, "deg_min": -160.0, "deg_max": 160.0, "tick_center": 2048, "rad_min": -2.79, "rad_max": 2.79},
    {"name": "Jaw",         "id": 6, "deg_min":    0.0, "deg_max":  45.0, "tick_center": 2048, "rad_min":  0.0,  "rad_max": 0.785},
]

DEG_PER_TICK = 360.0 / 4096.0
TICKS_PER_DEG = 4096.0 / 360.0

def ticks_to_mujoco_qpos(ticks_dict):
    """
    Maps physical Feetech STS3215 servo ticks (12-bit, 0..4095)
    to authentic DeepMind MuJoCo trs_so_arm100 joint coordinates (radians).
    - J1 (Rotation): 2048 ticks = 0.0 rad (center forward).
    - J2 (Pitch / Shoulder Lift): 2048 ticks = -1.5708 rad (90° upright vertical). Decreasing folds forward.
    - J3 (Elbow Flex): 2048 ticks = +1.5708 rad (90° flex). Physical rest ~3130 ticks = 3.11 rad (folded).
    - J4 (Wrist Pitch): 2048 ticks = 0.0 rad (inline with forearm). Rest ~2840 ticks = 1.215 rad.
    - J5 (Wrist Roll): 2048 ticks = 0.0 rad (center). (-2.79..2.79 rad).
    - J6 (Jaw / Gripper): 1650 ticks = -0.174 rad (closed, pads touching). 2650 ticks = 1.75 rad (fully open).
      Clamped strictly to [-0.174, 1.75] rad to prevent Moving Jaw from penetrating Fixed Jaw.
    """
    deg_to_rad = math.pi / 180.0
    
    t1 = float(ticks_dict.get(1, 2048))
    q0 = float(np.clip((t1 - 2048.0) * DEG_PER_TICK * deg_to_rad, -1.92, 1.92))
    
    t2 = float(ticks_dict.get(2, 2048))
    q1 = float(np.clip(-1.5708 + (t2 - 2048.0) * DEG_PER_TICK * deg_to_rad, -3.32, 0.174))
    
    t3 = float(ticks_dict.get(3, 2048))
    q2 = float(np.clip(1.5708 + (t3 - 2048.0) * DEG_PER_TICK * deg_to_rad, -0.174, 3.14))
    
    t4 = float(ticks_dict.get(4, 2048))
    q3 = float(np.clip((t4 - 2048.0) * DEG_PER_TICK * deg_to_rad, -1.66, 1.66))
    
    t5 = float(ticks_dict.get(5, 2048))
    q4 = float(np.clip((t5 - 2048.0) * DEG_PER_TICK * deg_to_rad, -2.79, 2.79))
    
    t6 = float(ticks_dict.get(6, 1650))
    alpha = np.clip((t6 - 1650.0) / 1000.0, 0.0, 1.0)
    q5 = float(-0.174 + alpha * 1.924)
    
    return [q0, q1, q2, q3, q4, q5]

def mujoco_qpos_to_ticks(qpos):
    rad_to_deg = 180.0 / math.pi
    
    t1 = int(round(qpos[0] * rad_to_deg * TICKS_PER_DEG + 2048))
    t2 = int(round((qpos[1] + 1.5708) * rad_to_deg * TICKS_PER_DEG + 2048))
    t3 = int(round((qpos[2] - 1.5708) * rad_to_deg * TICKS_PER_DEG + 2048))
    t4 = int(round(qpos[3] * rad_to_deg * TICKS_PER_DEG + 2048))
    t5 = int(round(qpos[4] * rad_to_deg * TICKS_PER_DEG + 2048))
    alpha = (qpos[5] - (-0.174)) / 1.924
    t6 = int(round(1650 + alpha * 1000))
    
    return {
        1: max(0, min(4095, t1)),
        2: max(0, min(4095, t2)),
        3: max(0, min(4095, t3)),
        4: max(0, min(4095, t4)),
        5: max(0, min(4095, t5)),
        6: max(0, min(4095, t6)),
    }

def ticks_to_deg(ticks: float, center: int = 2048) -> float:
    return (float(ticks) - center) * DEG_PER_TICK

def deg_to_ticks(deg: float, center: int = 2048) -> int:
    ticks = int(round(deg / DEG_PER_TICK + center))
    return max(0, min(4095, ticks))


class SO100MujocoEnv:
    def __init__(self, model_path=None):
        if model_path is None:
            base_dir = os.path.dirname(os.path.abspath(__file__))
            model_path = os.path.join(base_dir, "models", "trs_so_arm100", "scene_tabletop.xml")
        
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.data_leader = mujoco.MjData(self.model)

        self.joint_names = ["Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw"]
        self.joint_ids = [self.model.joint(name).id for name in self.joint_names]
        self.actuator_names = ["Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw"]
        self.actuator_ids = [self.model.actuator(name).id for name in self.actuator_names]
        
        self.gripper_site_id = self.model.site("gripper_site").id
        self.target_mocap_id = self.model.body("target_sphere").mocapid[0]
        self.cube_body_id = self.model.body("target_cube").id

        self.bin_positions = {
            "red": np.array([-0.09, 0.22, 0.02]),
            "green": np.array([0.0, 0.26, 0.02]),
            "blue": np.array([0.09, 0.22, 0.02]),
        }
        self.current_target_bin = "green"

        self.task_type = "trajectory_imitation"
        self.reference_trajectory = []
        self.ref_traj_index = 0
        self.generate_default_demonstration()

        self.step_count = 0
        self.max_steps = 250
        self.reset()

    def generate_default_demonstration(self):
        traj = []
        n_points = 120
        for i in range(n_points):
            t = (i / n_points) * 2 * math.pi
            pan = 30.0 * math.sin(t)
            lift = -15.0 + 12.0 * math.cos(t)
            elbow = 35.0 + 10.0 * math.sin(2 * t)
            wrist_flex = 10.0 - 8.0 * math.cos(t)
            wrist_roll = 15.0 * math.sin(t)
            gripper = 25.0 if math.sin(t) > 0.3 else 0.0
            traj.append([pan, lift, elbow, wrist_flex, wrist_roll, gripper])
        self.reference_trajectory = traj

    def set_reference_trajectory(self, trajectory):
        if trajectory and len(trajectory) > 5:
            formatted = []
            for item in trajectory:
                if isinstance(item, dict) and "positions" in item:
                    deg = [ticks_to_deg(item["positions"].get(j, 2048)) for j in range(1, 7)]
                    formatted.append(deg)
                elif isinstance(item, (list, tuple)):
                    formatted.append(list(item)[:6])
            if formatted:
                self.reference_trajectory = formatted
                self.ref_traj_index = 0

    def set_task(self, task_name):
        if task_name in ("trajectory_imitation", "reach", "pick_and_place"):
            self.task_type = task_name
            self.reset()

    def set_actuator_pid(self, servo_id, p_gain, d_gain):
        if 1 <= servo_id <= 6:
            act_idx = servo_id - 1
            kp = float(max(5.0, p_gain * 1.5))
            self.model.actuator_gainprm[act_idx, 0] = kp
            self.model.actuator_biasprm[act_idx, 1] = -kp

    def reset(self, random_target=True):
        mujoco.mj_resetData(self.model, self.data)
        self.step_count = 0
        self.ref_traj_index = 0

        # Authentic resting / parked pose for SO-ARM101
        rest_ticks = {1: 2048, 2: 820, 3: 3130, 4: 2840, 5: 2048, 6: 1650}
        q_rest = ticks_to_mujoco_qpos(rest_ticks)
        for i, j_id in enumerate(self.joint_ids):
            rad = q_rest[i]
            qpos_adr = self.model.jnt_qposadr[j_id]
            self.data.qpos[qpos_adr] = rad
            self.data.ctrl[self.actuator_ids[i]] = rad

        if random_target:
            tx = np.random.uniform(-0.12, 0.12)
            ty = np.random.uniform(0.25, 0.38)
            tz = np.random.uniform(0.08, 0.18)
            self.data.mocap_pos[self.target_mocap_id] = np.array([tx, ty, tz])
            
            cube_qpos_adr = self.model.jnt_qposadr[self.model.joint("cube_joint").id]
            self.data.qpos[cube_qpos_adr : cube_qpos_adr + 3] = np.array([tx, ty, 0.02])
            self.data.qpos[cube_qpos_adr + 3 : cube_qpos_adr + 7] = np.array([1, 0, 0, 0])
        else:
            self.data.mocap_pos[self.target_mocap_id] = np.array([0.08, 0.32, 0.14])

        mujoco.mj_forward(self.model, self.data)
        return self.get_observation()

    def sync_qpos_direct(self, ticks_dict):
        """
        Direct kinematic synchronization of physical Follower arm ticks to MuJoCo solver.
        Eliminates PD controller lag/damping so 100% of real-time micro-movements are mirrored instantly.
        """
        q_targets = ticks_to_mujoco_qpos(ticks_dict)
        for i, j_id in enumerate(self.joint_ids):
            qpos_adr = self.model.jnt_qposadr[j_id]
            self.data.qpos[qpos_adr] = q_targets[i]
            self.data.ctrl[self.actuator_ids[i]] = q_targets[i]
        mujoco.mj_forward(self.model, self.data)

    def step_ticks(self, ticks_dict):
        q_targets = ticks_to_mujoco_qpos(ticks_dict)
        for _ in range(8):
            for i, act_id in enumerate(self.actuator_ids):
                self.data.ctrl[act_id] = q_targets[i]
            mujoco.mj_step(self.model, self.data)

        self.step_count += 1
        obs = self.get_observation()
        reward, is_success, tracking_mse = self.compute_reward(obs)
        done = self.step_count >= self.max_steps or is_success

        info = {
            "step": self.step_count,
            "success": is_success,
            "tracking_mse": float(tracking_mse),
            "distance": float(obs["target_distance"]),
            "task": self.task_type,
            "ee_pos": obs["ee_pos"].tolist(),
            "target_pos": obs["target_pos"].tolist(),
        }
        return obs, reward, done, info

    def step_degrees(self, degrees):
        assert len(degrees) == 6
        ticks_dict = {i + 1: deg_to_ticks(degrees[i]) for i in range(6)}
        return self.step_ticks(ticks_dict)

    def get_observation(self):
        qpos_current = [float(self.data.qpos[self.model.jnt_qposadr[j]]) for j in self.joint_ids]
        joint_ticks_dict = mujoco_qpos_to_ticks(qpos_current)
        joint_ticks = [joint_ticks_dict[i + 1] for i in range(6)]
        joint_deg = [round(ticks_to_deg(joint_ticks[i]), 1) for i in range(6)]
        
        ee_pos = np.copy(self.data.site_xpos[self.gripper_site_id])
        target_pos = np.copy(self.data.mocap_pos[self.target_mocap_id])
        dist = float(np.linalg.norm(ee_pos - target_pos))

        ref_point = self.get_current_reference_target()

        return {
            "joint_degrees": joint_deg,
            "joint_ticks": joint_ticks,
            "ee_pos": ee_pos,
            "target_pos": target_pos,
            "target_distance": dist,
            "reference_point": ref_point,
            "task": self.task_type,
        }

    def get_current_reference_target(self):
        if not self.reference_trajectory:
            return [0.0, -20.0, 45.0, 15.0, 0.0, 0.0]
        idx = min(self.ref_traj_index, len(self.reference_trajectory) - 1)
        return self.reference_trajectory[idx]

    def compute_reward(self, obs):
        current_deg = np.array(obs["joint_degrees"])
        dist = obs["target_distance"]
        tracking_mse = 0.0
        is_success = False

        if self.task_type == "trajectory_imitation":
            ref = np.array(self.get_current_reference_target())
            joint_err = current_deg - ref
            tracking_mse = float(np.mean(joint_err**2))
            
            reward = -0.05 * tracking_mse
            if tracking_mse < 30.0:
                reward += 2.0
                self.ref_traj_index += 1
            if self.ref_traj_index >= len(self.reference_trajectory):
                is_success = True
                reward += 40.0

        elif self.task_type == "reach":
            reward = -5.0 * dist
            is_success = dist < 0.035
            if is_success:
                reward += 50.0

        elif self.task_type == "pick_and_place":
            bin_target = self.bin_positions[self.current_target_bin]
            cube_pos = self.data.xpos[self.cube_body_id]
            cube_dist = float(np.linalg.norm(obs["ee_pos"] - cube_pos))
            bin_dist = float(np.linalg.norm(cube_pos - bin_target))
            reward = -3.0 * cube_dist - 5.0 * bin_dist
            is_success = bin_dist < 0.06
            if is_success:
                reward += 60.0

        return float(reward), bool(is_success), float(tracking_mse)

    def get_state_dict(self):
        obs = self.get_observation()
        
        # Ground-truth physics world transforms mapped to Three.js coordinates
        # T matrix: x_3 = x_m, y_3 = z_m, z_3 = -y_m
        T = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
        body_names = ['Base', 'Rotation_Pitch', 'Upper_Arm', 'Lower_Arm', 'Wrist_Pitch_Roll', 'Fixed_Jaw', 'Moving_Jaw']
        body_transforms = {}
        for name in body_names:
            bid = self.model.body(name).id
            pos_m = self.data.xpos[bid]
            mat_m = self.data.xmat[bid].reshape(3, 3)
            pos_3 = T @ pos_m
            # Forward transform of raw CAD STL link frame: M_3 = T @ R_m
            mat_3 = T @ mat_m
            body_transforms[name] = {
                "pos": [round(float(x), 5) for x in pos_3.tolist()],
                "mat": [round(float(x), 5) for x in mat_3.flatten().tolist()],
            }

        cube_pos_m = self.data.xpos[self.cube_body_id]
        cube_pos_3 = T @ cube_pos_m
        target_pos_3 = T @ obs["target_pos"]
        bin_positions_3 = {name: (T @ pos).round(4).tolist() for name, pos in self.bin_positions.items()}

        return {
            "task": self.task_type,
            "body_transforms": body_transforms,
            "cube_pos": [round(float(x), 4) for x in cube_pos_3.tolist()],
            "target_pos_3d": [round(float(x), 4) for x in target_pos_3.tolist()],
            "bin_positions_3d": bin_positions_3,
            "joints": {
                f"id_{cfg['id']}": {
                    "name": cfg["name"],
                    "deg": round(obs["joint_degrees"][i], 2),
                    "tick": obs["joint_ticks"][i],
                    "min": cfg["deg_min"],
                    "max": cfg["deg_max"],
                }
                for i, cfg in enumerate(JOINT_CONFIGS)
            },
            "ee_pos": [round(float(x), 4) for x in obs["ee_pos"].tolist()],
            "target_pos": [round(float(x), 4) for x in obs["target_pos"].tolist()],
            "target_distance": round(float(obs["target_distance"]), 4),
            "step": self.step_count,
            "ref_index": self.ref_traj_index,
            "ref_total": len(self.reference_trajectory),
        }

    def compute_leader_transforms(self, ticks_dict):
        T = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
        q_leader = ticks_to_mujoco_qpos(ticks_dict)
        for i, j_id in enumerate(self.joint_ids):
            self.data_leader.qpos[self.model.jnt_qposadr[j_id]] = q_leader[i]

        mujoco.mj_forward(self.model, self.data_leader)
        body_names = ['Base', 'Rotation_Pitch', 'Upper_Arm', 'Lower_Arm', 'Wrist_Pitch_Roll', 'Fixed_Jaw', 'Moving_Jaw']
        leader_transforms = {}
        for name in body_names:
            bid = self.model.body(name).id
            pos_m = self.data_leader.xpos[bid]
            mat_m = self.data_leader.xmat[bid].reshape(3, 3)
            pos_3 = T @ pos_m
            mat_3 = T @ mat_m
            leader_transforms[name] = {
                "pos": [round(float(x), 5) for x in pos_3.tolist()],
                "mat": [round(float(x), 5) for x in mat_3.flatten().tolist()],
            }
        return leader_transforms
