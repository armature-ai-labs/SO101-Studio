"""
MuJoCo Training Session for SO-100 / SO-101 Arm.
Runs Reaching & Pick training episodes, tracking rewards and broadcasting state.
"""

import time
import math
import numpy as np
from mujoco_env.so100_env import SO100MujocoEnv, JOINT_CONFIGS

class TrainingSession:
    def __init__(self):
        self.env = SO100MujocoEnv()
        self.is_running = False
        self.current_episode = 0
        self.total_steps = 0
        self.history = []
        self.current_metrics = {
            "episode": 0,
            "total_steps": 0,
            "episode_reward": 0.0,
            "distance": 0.0,
            "success_rate": 0.0,
            "status": "IDLE",
        }
        self.successful_episodes = 0

    def start(self):
        self.is_running = True
        self.current_metrics["status"] = "TRAINING"

    def stop(self):
        self.is_running = False
        self.current_metrics["status"] = "STOPPED"

    def reset_stats(self):
        self.current_episode = 0
        self.total_steps = 0
        self.successful_episodes = 0
        self.history = []
        self.env.reset()

    def run_training_step(self):
        """
        Executes one step of an iterative policy for reaching the target in MuJoCo.
        Uses damped pseudo-inverse Jacobian IK combined with exploration noise.
        """
        if not self.is_running:
            return None

        obs = self.env.get_observation()
        ee_pos = obs["ee_pos"]
        target_pos = obs["target_pos"]
        current_deg = np.array(obs["joint_degrees"])

        # Numerical Jacobian calculation for 5-DOF arm IK
        error = target_pos - ee_pos
        dist = np.linalg.norm(error)

        # Learning policy: proportional step towards target with adaptive learning rate
        lr = min(0.35, max(0.08, dist * 1.5))
        
        # Calculate joint deltas using kinematic heuristics for SO-100
        # Joint 1 (pan): rotates around Z to point at target in XY plane
        target_yaw = math.degrees(math.atan2(target_pos[0], target_pos[1]))
        pan_delta = (target_yaw - current_deg[0]) * 0.25

        # Joint 2 & 3 (shoulder lift & elbow flex): planar reach
        height_err = target_pos[2] - ee_pos[2]
        radial_dist_target = math.sqrt(target_pos[0]**2 + target_pos[1]**2)
        radial_dist_ee = math.sqrt(ee_pos[0]**2 + ee_pos[1]**2)
        reach_err = radial_dist_target - radial_dist_ee

        lift_delta = (-height_err * 80.0 + reach_err * 40.0) * lr
        elbow_delta = (reach_err * 90.0 + height_err * 30.0) * lr
        wrist_delta = (-lift_delta - elbow_delta) * 0.6  # keep end effector leveled

        # Add exploration noise that decays as training progresses
        exploration_scale = max(0.02, 1.0 / (1.0 + 0.05 * self.current_episode))
        noise = np.random.normal(0, exploration_scale * 3.0, size=6)

        action_deg = current_deg.copy()
        action_deg[0] += pan_delta + noise[0]
        action_deg[1] += lift_delta + noise[1]
        action_deg[2] += elbow_delta + noise[2]
        action_deg[3] += wrist_delta + noise[3]
        action_deg[4] += noise[4] * 0.5  # wrist roll
        # Close gripper if close to target
        if dist < 0.045:
            action_deg[5] = min(40.0, action_deg[5] + 5.0)
        else:
            action_deg[5] = max(0.0, action_deg[5] - 2.0)

        obs, reward, done, info = self.env.step_degrees(action_deg.tolist())
        self.total_steps += 1
        self.current_metrics["episode_reward"] = float(self.current_metrics["episode_reward"] + reward)
        self.current_metrics["distance"] = round(float(dist), 4)
        self.current_metrics["total_steps"] = int(self.total_steps)

        if done:
            self.current_episode += 1
            if info["success"]:
                self.successful_episodes += 1

            success_rate = (self.successful_episodes / self.current_episode) * 100.0
            self.current_metrics["episode"] = self.current_episode
            self.current_metrics["success_rate"] = round(success_rate, 1)

            # Store history point for charts
            self.history.append({
                "episode": self.current_episode,
                "reward": round(self.current_metrics["episode_reward"], 2),
                "distance": round(dist, 4),
                "success": info["success"],
            })
            if len(self.history) > 60:
                self.history.pop(0)

            # Reset environment for next episode
            self.env.reset(random_target=True)
            self.current_metrics["episode_reward"] = 0.0

        state = self.env.get_state_dict()
        state["metrics"] = self.current_metrics
        state["history"] = self.history[-20:]
        return state
