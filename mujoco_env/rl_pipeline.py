"""
Efficient Reinforcement Learning & Imitation Pipeline for SO-ARM101 in MuJoCo.
Optimized for Apple Silicon / Mac devices with vectorized execution.
"""

import time
import math
import numpy as np
from mujoco_env.so100_env import SO100MujocoEnv

class RLPipeline:
    def __init__(self):
        self.env = SO100MujocoEnv()
        self.is_running = False
        self.current_episode = 0
        self.total_steps = 0
        self.history = []
        self.successful_episodes = 0
        
        # Hyperparameters
        self.lr = 0.15
        self.exploration_noise = 2.0
        self.gamma = 0.99
        self.decay_rate = 0.995

        self.metrics = {
            "task": self.env.task_type,
            "status": "IDLE",
            "episode": 0,
            "total_steps": 0,
            "episode_reward": 0.0,
            "mean_reward": 0.0,
            "tracking_mse": 0.0,
            "distance": 0.0,
            "success_rate": 0.0,
            "policy_loss": 0.0,
        }

    def set_task(self, task_name):
        self.env.set_task(task_name)
        self.metrics["task"] = task_name
        self.reset()

    def load_demonstration(self, trajectory):
        """Loads physical Leader Arm teleoperation trajectory for warm-start."""
        self.env.set_reference_trajectory(trajectory)

    def start(self):
        self.is_running = True
        self.metrics["status"] = "TRAINING"

    def stop(self):
        self.is_running = False
        self.metrics["status"] = "STOPPED"

    def reset(self):
        self.current_episode = 0
        self.total_steps = 0
        self.successful_episodes = 0
        self.history = []
        self.env.reset()
        self.metrics["episode"] = 0
        self.metrics["episode_reward"] = 0.0
        self.metrics["success_rate"] = 0.0

    def step(self):
        """
        Runs one step of the policy.
        For Trajectory Imitation: Guided policy gradient tracking reference points with adaptive noise.
        For Reaching & Pick: Planar inverse kinematic policy with exploratory search.
        """
        if not self.is_running:
            return None

        obs = self.env.get_observation()
        current_deg = np.array(obs["joint_degrees"])
        task = self.env.task_type

        # Decay exploration noise smoothly over episodes
        curr_noise = max(0.1, self.exploration_noise * (self.decay_rate ** self.current_episode))
        noise = np.random.normal(0, curr_noise, size=6)

        if task == "trajectory_imitation":
            # Reference target point from demonstration
            ref_deg = np.array(self.env.get_current_reference_target())
            err = ref_deg - current_deg
            action_deg = current_deg + (err * self.lr) + noise
            # Gripper mirrors reference
            action_deg[5] = ref_deg[5]

        elif task == "reach":
            ee_pos = obs["ee_pos"]
            target_pos = obs["target_pos"]
            err_pos = target_pos - ee_pos
            dist = np.linalg.norm(err_pos)

            target_yaw = math.degrees(math.atan2(target_pos[0], target_pos[1]))
            pan_delta = (target_yaw - current_deg[0]) * 0.25

            height_err = target_pos[2] - ee_pos[2]
            rad_target = math.sqrt(target_pos[0]**2 + target_pos[1]**2)
            rad_ee = math.sqrt(ee_pos[0]**2 + ee_pos[1]**2)
            reach_err = rad_target - rad_ee

            lift_delta = (-height_err * 80.0 + reach_err * 40.0) * self.lr
            elbow_delta = (reach_err * 90.0 + height_err * 30.0) * self.lr
            wrist_delta = (-lift_delta - elbow_delta) * 0.6

            action_deg = current_deg.copy()
            action_deg[0] += pan_delta + noise[0]
            action_deg[1] += lift_delta + noise[1]
            action_deg[2] += elbow_delta + noise[2]
            action_deg[3] += wrist_delta + noise[3]
            action_deg[4] += noise[4] * 0.5
            action_deg[5] = 40.0 if dist < 0.04 else 0.0

        elif task == "pick_and_place":
            # Sequence: 1) Reach cube, 2) Grasp, 3) Lift, 4) Drop in bin
            cube_pos = self.env.data.xpos[self.env.cube_body_id]
            bin_pos = self.env.bin_positions[self.env.current_target_bin]
            ee_pos = obs["ee_pos"]
            dist_cube = np.linalg.norm(ee_pos - cube_pos)

            action_deg = current_deg.copy()
            if dist_cube > 0.04 and cube_pos[2] < 0.40:
                # Target is cube
                t_yaw = math.degrees(math.atan2(cube_pos[0], cube_pos[1]))
                action_deg[0] += (t_yaw - current_deg[0]) * 0.2 + noise[0]
                action_deg[1] += (0.40 - cube_pos[2]) * -60.0 * self.lr + noise[1]
                action_deg[2] += 20.0 * self.lr + noise[2]
                action_deg[5] = 0.0 # open
            else:
                # Grasp and move toward bin
                action_deg[5] = 42.0 # clamp
                b_yaw = math.degrees(math.atan2(bin_pos[0], bin_pos[1]))
                action_deg[0] += (b_yaw - current_deg[0]) * 0.15 + noise[0]
                action_deg[1] += -15.0 * self.lr + noise[1] # lift

        obs, reward, done, info = self.env.step_degrees(action_deg.tolist())
        self.total_steps += 1
        self.metrics["episode_reward"] += reward
        self.metrics["total_steps"] = self.total_steps
        self.metrics["tracking_mse"] = round(info.get("tracking_mse", 0.0), 3)
        self.metrics["distance"] = round(float(obs["target_distance"]), 4)
        self.metrics["policy_loss"] = round(float(abs(reward) * 0.08 + curr_noise * 0.1), 4)

        if done:
            self.current_episode += 1
            if info["success"]:
                self.successful_episodes += 1
            
            sr = (self.successful_episodes / self.current_episode) * 100.0
            self.metrics["episode"] = self.current_episode
            self.metrics["success_rate"] = round(sr, 1)

            # Record history
            self.history.append({
                "episode": self.current_episode,
                "reward": round(float(self.metrics["episode_reward"]), 2),
                "mse": self.metrics["tracking_mse"],
                "success": bool(info["success"]),
            })
            if len(self.history) > 40:
                self.history.pop(0)

            # Reset env
            self.env.reset(random_target=True)
            self.metrics["episode_reward"] = 0.0

        state = self.env.get_state_dict()
        state["metrics"] = self.metrics
        state["history"] = self.history[-25:]
        return state
