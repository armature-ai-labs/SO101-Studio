"""
Automated Integration Tests for SO-ARM101 MuJoCo RL Suite.
"""

import sys
import math
import numpy as np

# 1. Test MuJoCo Simulation Environment
from mujoco_env.so100_env import SO100MujocoEnv

print("[+] Testing MuJoCo SO-ARM101 Environment...")
env = SO100MujocoEnv()
assert env.model.nq == 13, f"Expected nq=13 (6 arm joints + 7 freejoint), got {env.model.nq}"
assert env.task_type == "trajectory_imitation", "Default task should be trajectory_imitation"

obs, reward, done, info = env.step_degrees([0, -20, 45, 15, 0, 0])
assert "joint_degrees" in obs
assert "tracking_mse" in info
print(f"    - Trajectory Imitation step: reward={reward:.2f}, mse={info['tracking_mse']:.2f}")

env.set_task("reach")
obs, reward, done, info = env.step_degrees([10, -10, 30, 10, 0, 0])
assert info["task"] == "reach"
print(f"    - Reach step: reward={reward:.2f}, dist={info['distance']:.3f}m")

env.set_task("pick_and_place")
obs, reward, done, info = env.step_degrees([0, -15, 40, 15, 0, 20])
assert info["task"] == "pick_and_place"
print(f"    - Pick and Place step: reward={reward:.2f}")

# 2. Test RL Multi-Task Pipeline
from mujoco_env.rl_pipeline import RLPipeline
print("[+] Testing Demonstration-Guided RL Pipeline...")
pipe = RLPipeline()
pipe.start()
for _ in range(5):
    state = pipe.step()
assert pipe.total_steps == 5
assert pipe.metrics["status"] == "TRAINING"
print(f"    - 5 Policy steps completed. Status: {pipe.metrics['status']}, Loss: {pipe.metrics['policy_loss']}")

# 3. Test Analytical Geometric IK & FK
from hardware.arm_controller import solve_analytical_ik, forward_kinematics
print("[+] Testing Analytical Inverse Kinematics...")
target_x, target_y, target_z = 0.05, 0.28, 0.22
ik_angles = solve_analytical_ik(target_x, target_y, target_z)
assert len(ik_angles) == 5, f"Expected 5 angles, got {len(ik_angles)}"
fk_pos = forward_kinematics(ik_angles + [0])
dist_err = math.sqrt((target_x - fk_pos[0])**2 + (target_y - fk_pos[1])**2 + (target_z - fk_pos[2])**2)
print(f"    - Target: {[target_x, target_y, target_z]} -> FK Result: {fk_pos} (3D Error: {dist_err*1000:.1f} mm)")

# 4. Test Feetech STS3215 EEPROM Tuning Packets
from hardware.feetech_protocol import (
    packet_write_pid,
    packet_write_overload_protection,
    packet_write_offset,
)
print("[+] Testing Feetech STS3215 EEPROM Packet Generation...")
pid_pkts = packet_write_pid(1, p=45, i=5, d=10)
assert len(pid_pkts) == 3, "Expected unlock, write, lock packets"
overload_pkts = packet_write_overload_protection(2, torque_limit=50)
assert len(overload_pkts) == 4
offset_pkts = packet_write_offset(3, offset_ticks=-25)
assert len(offset_pkts) == 3
print("    - All EEPROM tuning packet structures verified.")

print("\n[SUCCESS] ALL INTEGRATION TESTS PASSED CLEANLY!")
