// The SO-101's visual parts, copied from mujoco_env/models/so101/so101_new_calib.xml (its class="visual" geoms):
// `body` is the link the part rides on, `pos`/`quat` (w, x, y, z) place the mesh in that body's frame, and `role`
// picks its material. Meshes load from /assets/meshes/so101/ (decimated copies). tests/test_so101_parts.py keeps this
// in step with the model.
export const SO101_PARTS = [
  {"body": "base", "mesh": "base_motor_holder_so101_v1", "role": "link", "pos": [-0.00636471, -9.94414e-05, -0.0024], "quat": [0.5, 0.5, 0.5, 0.5]},
  {"body": "base", "mesh": "base_so101_v2", "role": "link", "pos": [-0.00636471, -8.97657e-09, -0.0024], "quat": [0.5, 0.5, 0.5, 0.5]},
  {"body": "base", "mesh": "sts3215_03a_v1", "role": "motor", "pos": [0.0263353, -8.97657e-09, 0.0437], "quat": [1.0, -2.85511e-16, -9.64433e-17, 6.12908e-16]},
  {"body": "base", "mesh": "waveshare_mounting_plate_so101_v2", "role": "link", "pos": [-0.0309827, -0.000199441, 0.0474], "quat": [0.5, 0.5, 0.5, 0.5]},
  {"body": "shoulder", "mesh": "sts3215_03a_v1", "role": "motor", "pos": [-0.0303992, 0.000422241, -0.0417], "quat": [0.5, 0.5, 0.5, -0.5]},
  {"body": "shoulder", "mesh": "motor_holder_so101_base_v1", "role": "link", "pos": [-0.0675992, -0.000177759, 0.0158499], "quat": [0.5, 0.5, -0.5, 0.5]},
  {"body": "shoulder", "mesh": "rotation_pitch_so101_v1", "role": "accent", "pos": [0.0122008, 2.22413e-05, 0.0464], "quat": [0.707107, -0.707107, -0.0, 8.3163e-34]},
  {"body": "upper_arm", "mesh": "sts3215_03a_v1", "role": "motor", "pos": [-0.11257, -0.0155, 0.0187], "quat": [4.56308e-16, -0.707107, 0.707107, -1.37383e-16]},
  {"body": "upper_arm", "mesh": "upper_arm_so101_v1", "role": "link", "pos": [-0.065085, 0.012, 0.0182], "quat": [0.0, 1.0, 0.0, 0.0]},
  {"body": "lower_arm", "mesh": "under_arm_so101_v1", "role": "link", "pos": [-0.0648499, -0.032, 0.0182], "quat": [0.0, 1.0, 0.0, 0.0]},
  {"body": "lower_arm", "mesh": "motor_holder_so101_wrist_v1", "role": "link", "pos": [-0.0648499, -0.032, 0.018], "quat": [3.92687e-16, -1.0, -1.9186e-15, -6.38378e-16]},
  {"body": "lower_arm", "mesh": "sts3215_03a_v1", "role": "motor", "pos": [-0.1224, 0.0052, 0.0187], "quat": [7.21645e-16, 1.56949e-15, 1.0, -3.33067e-16]},
  {"body": "wrist", "mesh": "sts3215_03a_no_horn_v1", "role": "motor", "pos": [8.32667e-17, -0.0424, 0.0306], "quat": [0.5, 0.5, 0.5, -0.5]},
  {"body": "wrist", "mesh": "wrist_roll_pitch_so101_v2", "role": "accent", "pos": [0.0, -0.028, 0.0181], "quat": [0.5, -0.5, -0.5, -0.5]},
  {"body": "gripper", "mesh": "sts3215_03a_v1", "role": "motor", "pos": [0.0077, 0.0001, -0.0234], "quat": [0.707107, -0.707107, 1.66015e-15, 6.45094e-15]},
  {"body": "gripper", "mesh": "wrist_roll_follower_so101_v1", "role": "link", "pos": [8.32667e-17, -0.000218214, 0.000949706], "quat": [0.0, 1.0, 0.0, 0.0]},
  {"body": "moving_jaw_so101_v1", "mesh": "moving_jaw_so101_v1", "role": "accent", "pos": [-5.55112e-17, -5.55112e-17, 0.0189], "quat": [1.0, -0.0, 3.00524e-16, -2.00834e-17]}
];
