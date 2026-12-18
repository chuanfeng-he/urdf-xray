"""Built-in synthetic URDF robot presets for instant zero-file CLI, Studio, and test demos."""

from __future__ import annotations

PRESET_NAMES: tuple[str, ...] = ("so101_wrist_cam", "flawed_humanoid_arm")

_SO101_WRIST_CAM_URDF = """\
<?xml version="1.0" encoding="utf-8"?>
<robot name="so101_wrist_cam">
  <material name="obsidian_slate">
    <color rgba="0.18 0.22 0.30 1.0"/>
  </material>
  <material name="cobalt_servo">
    <color rgba="0.22 0.52 0.96 1.0"/>
  </material>
  <material name="titanium_arm">
    <color rgba="0.72 0.78 0.86 1.0"/>
  </material>
  <material name="amber_gripper">
    <color rgba="0.96 0.62 0.14 1.0"/>
  </material>
  <material name="cyan_sensor">
    <color rgba="0.06 0.78 0.88 1.0"/>
  </material>

  <!-- Base pedestal (0.85 kg solid cylinder r=0.075, h=0.06) -->
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0.03" rpy="0 0 0"/>
      <mass value="0.85"/>
      <inertia ixx="0.001450" ixy="0.0" ixz="0.0" iyy="0.001450" iyz="0.0" izz="0.002390"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0.03" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.075" length="0.06"/>
      </geometry>
      <material name="obsidian_slate"/>
    </visual>
    <collision>
      <origin xyz="0 0 0.03" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.075" length="0.06"/>
      </geometry>
    </collision>
  </link>

  <!-- 1. Shoulder Pan Turret -->
  <joint name="shoulder_pan" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_pan_link"/>
    <origin xyz="0 0 0.06" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.618" upper="2.618" effort="14.0" velocity="3.2"/>
    <dynamics damping="0.08" friction="0.03"/>
  </joint>

  <link name="shoulder_pan_link">
    <inertial>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <mass value="0.38"/>
      <inertia ixx="0.000340" ixy="0.0" ixz="0.0" iyy="0.000340" iyz="0.0" izz="0.000385"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.045" length="0.07"/>
      </geometry>
      <material name="cobalt_servo"/>
    </visual>
    <collision>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.045" length="0.07"/>
      </geometry>
    </collision>
  </link>

  <!-- 2. Shoulder Lift Upper Arm -->
  <joint name="shoulder_lift" type="revolute">
    <parent link="shoulder_pan_link"/>
    <child link="upper_arm_link"/>
    <origin xyz="0 0 0.07" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.85" upper="1.85" effort="14.0" velocity="3.0"/>
    <dynamics damping="0.09" friction="0.03"/>
  </joint>

  <link name="upper_arm_link">
    <inertial>
      <origin xyz="0 0 0.085" rpy="0 0 0"/>
      <mass value="0.42"/>
      <inertia ixx="0.001090" ixy="0.0" ixz="0.0" iyy="0.001090" iyz="0.0" izz="0.000185"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0.085" rpy="0 0 0"/>
      <geometry>
        <box size="0.044 0.048 0.17"/>
      </geometry>
      <material name="titanium_arm"/>
    </visual>
    <collision>
      <origin xyz="0 0 0.085" rpy="0 0 0"/>
      <geometry>
        <box size="0.044 0.048 0.17"/>
      </geometry>
    </collision>
  </link>

  <!-- 3. Elbow Flex Forearm -->
  <joint name="elbow_flex" type="revolute">
    <parent link="upper_arm_link"/>
    <child link="forearm_link"/>
    <origin xyz="0 0 0.17" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.25" upper="1.95" effort="10.0" velocity="3.5"/>
    <dynamics damping="0.07" friction="0.025"/>
  </joint>

  <link name="forearm_link">
    <inertial>
      <origin xyz="0.075 0 0" rpy="0 0 0"/>
      <mass value="0.32"/>
      <inertia ixx="0.000110" ixy="0.0" ixz="0.0" iyy="0.000655" iyz="0.0" izz="0.000655"/>
    </inertial>
    <visual>
      <origin xyz="0.075 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.15 0.040 0.040"/>
      </geometry>
      <material name="titanium_arm"/>
    </visual>
    <collision>
      <origin xyz="0.075 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.15 0.040 0.040"/>
      </geometry>
    </collision>
  </link>

  <!-- 4. Wrist Pitch -->
  <joint name="wrist_flex" type="revolute">
    <parent link="forearm_link"/>
    <child link="wrist_pitch_link"/>
    <origin xyz="0.15 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.90" upper="1.90" effort="6.0" velocity="4.2"/>
    <dynamics damping="0.05" friction="0.02"/>
  </joint>

  <link name="wrist_pitch_link">
    <inertial>
      <origin xyz="0.032 0 0" rpy="0 0 0"/>
      <mass value="0.19"/>
      <inertia ixx="0.000048" ixy="0.0" ixz="0.0" iyy="0.000088" iyz="0.0" izz="0.000088"/>
    </inertial>
    <visual>
      <origin xyz="0.032 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.064 0.038 0.038"/>
      </geometry>
      <material name="cobalt_servo"/>
    </visual>
    <collision>
      <origin xyz="0.032 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.064 0.038 0.038"/>
      </geometry>
    </collision>
  </link>

  <!-- 5. Wrist Roll -->
  <joint name="wrist_roll" type="revolute">
    <parent link="wrist_pitch_link"/>
    <child link="wrist_roll_link"/>
    <origin xyz="0.064 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-3.1416" upper="3.1416" effort="5.0" velocity="4.8"/>
    <dynamics damping="0.04" friction="0.015"/>
  </joint>

  <link name="wrist_roll_link">
    <inertial>
      <origin xyz="0.022 0 0" rpy="0 0 0"/>
      <mass value="0.15"/>
      <inertia ixx="0.000035" ixy="0.0" ixz="0.0" iyy="0.000042" iyz="0.0" izz="0.000042"/>
    </inertial>
    <visual>
      <origin xyz="0.022 0 0" rpy="0 1.570796 0"/>
      <geometry>
        <cylinder radius="0.021" length="0.044"/>
      </geometry>
      <material name="obsidian_slate"/>
    </visual>
    <collision>
      <origin xyz="0.022 0 0" rpy="0 1.570796 0"/>
      <geometry>
        <cylinder radius="0.021" length="0.044"/>
      </geometry>
    </collision>
  </link>

  <!-- 6. Gripper End-Effector Jaw -->
  <joint name="gripper_jaw" type="revolute">
    <parent link="wrist_roll_link"/>
    <child link="gripper_link"/>
    <origin xyz="0.044 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.15" upper="1.15" effort="4.5" velocity="4.0"/>
    <dynamics damping="0.03" friction="0.015"/>
  </joint>

  <link name="gripper_link">
    <inertial>
      <origin xyz="0.042 0 0" rpy="0 0 0"/>
      <mass value="0.12"/>
      <inertia ixx="0.000028" ixy="0.0" ixz="0.0" iyy="0.000084" iyz="0.0" izz="0.000088"/>
    </inertial>
    <visual>
      <origin xyz="0.042 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.084 0.046 0.026"/>
      </geometry>
      <material name="amber_gripper"/>
    </visual>
    <collision>
      <origin xyz="0.042 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.084 0.046 0.026"/>
      </geometry>
    </collision>
  </link>

  <!-- Wrist RGB-D Camera Mount angled toward gripper workspace -->
  <joint name="wrist_camera_mount" type="fixed">
    <parent link="wrist_roll_link"/>
    <child link="wrist_camera_link"/>
    <origin xyz="0.020 0 0.046" rpy="0 0.32 0"/>
  </joint>

  <link name="wrist_camera_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="0.065"/>
      <inertia ixx="0.000024" ixy="0.0" ixz="0.0" iyy="0.000008" iyz="0.0" izz="0.000025"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.024 0.062 0.022"/>
      </geometry>
      <material name="cyan_sensor"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.024 0.062 0.022"/>
      </geometry>
    </collision>
  </link>

  <gazebo reference="wrist_camera_link">
    <sensor name="wrist_rgbd_cam" type="depth">
      <pose>0.012 0 0 0 0 0</pose>
      <camera>
        <horizontal_fov>1.11701</horizontal_fov>
        <image>
          <width>640</width>
          <height>480</height>
        </image>
        <clip>
          <near>0.035</near>
          <far>0.34</far>
        </clip>
      </camera>
    </sensor>
  </gazebo>
</robot>
"""

_FLAWED_HUMANOID_ARM_URDF = """\
<?xml version="1.0" encoding="utf-8"?>
<robot name="flawed_humanoid_arm">
  <!-- Heavy torso (60.0 kg) -->
  <link name="torso_base_link">
    <inertial>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <mass value="60.0"/>
      <inertia ixx="0.80" ixy="0.0" ixz="0.0" iyy="0.80" iyz="0.0" izz="0.50"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <geometry>
        <box size="0.22 0.28 0.20"/>
      </geometry>
    </visual>
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <geometry>
        <box size="0.22 0.28 0.20"/>
      </geometry>
    </collision>
  </link>

  <!-- URDF001: Disconnected orphan link -->
  <link name="orphan_calibration_marker">
    <visual>
      <geometry>
        <sphere radius="0.02"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <sphere radius="0.02"/>
      </geometry>
    </collision>
  </link>

  <!-- URDF009 (>1000:1 mass ratio 60kg -> 0.02kg) & URDF010 (zero damping/friction) -->
  <joint name="shoulder_yaw" type="revolute">
    <parent link="torso_base_link"/>
    <child link="clavicle_link"/>
    <origin xyz="0 0.15 0.18" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.5" upper="1.5" effort="40.0" velocity="2.5"/>
  </joint>

  <!-- URDF003: Non-SPD inertia tensor (negative determinant / negative iyy) -->
  <link name="clavicle_link">
    <inertial>
      <origin xyz="0 0.05 0" rpy="0 0 0"/>
      <mass value="0.02"/>
      <inertia ixx="0.002" ixy="0.005" ixz="0.0" iyy="-0.001" iyz="0.0" izz="0.002"/>
    </inertial>
    <visual>
      <origin xyz="0 0.05 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.04 0.10 0.04"/>
      </geometry>
    </visual>
    <collision>
      <origin xyz="0 0.05 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.04 0.10 0.04"/>
      </geometry>
    </collision>
  </link>

  <!-- URDF005: Zero-norm joint axis & URDF006: Inverted joint limits (lower > upper) -->
  <joint name="elbow_pitch" type="revolute">
    <parent link="clavicle_link"/>
    <child link="humerus_link"/>
    <origin xyz="0 0.10 0" rpy="0 0 0"/>
    <axis xyz="0 0 0"/>
    <limit lower="1.8" upper="-1.2" effort="20.0" velocity="2.0"/>
    <dynamics damping="0.1" friction="0.02"/>
  </joint>

  <!-- URDF004: SPD tensor that violates triangle inequality (0.01 + 0.01 < 0.08) & URDF007: missing collision -->
  <link name="humerus_link">
    <inertial>
      <origin xyz="0 0 -0.10" rpy="0 0 0"/>
      <mass value="1.2"/>
      <inertia ixx="0.01" ixy="0.0" ixz="0.0" iyy="0.01" iyz="0.0" izz="0.08"/>
    </inertial>
    <visual>
      <origin xyz="0 0 -0.10" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.03" length="0.20"/>
      </geometry>
    </visual>
  </link>

  <!-- Movable wrist joint leading to zero-mass hand with unresolved package:// mesh -->
  <joint name="wrist_pitch" type="revolute">
    <parent link="humerus_link"/>
    <child link="hand_mesh_link"/>
    <origin xyz="0 0 -0.20" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.0" upper="1.0" effort="10.0" velocity="3.0"/>
    <dynamics damping="0.05" friction="0.01"/>
  </joint>

  <!-- URDF002: Zero mass on movable link & URDF008: unresolved package:// URI -->
  <link name="hand_mesh_link">
    <inertial>
      <mass value="0.0"/>
      <inertia ixx="0.001" ixy="0.0" ixz="0.0" iyy="0.001" iyz="0.0" izz="0.001"/>
    </inertial>
    <visual>
      <geometry>
        <mesh filename="package://humanoid_description/meshes/dexterous_hand.stl" scale="1 1 1"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <box size="0.08 0.06 0.12"/>
      </geometry>
    </collision>
  </link>
</robot>
"""


def list_presets() -> tuple[str, ...]:
    """Return available built-in URDF preset identifiers."""
    return PRESET_NAMES


def build_demo_urdf(preset: str = "so101_wrist_cam") -> str:
    """Return synthetic URDF XML string for the requested preset."""
    key = preset.strip().lower()
    if key == "so101_wrist_cam":
        return _SO101_WRIST_CAM_URDF
    if key == "flawed_humanoid_arm":
        return _FLAWED_HUMANOID_ARM_URDF
    valid = ", ".join(PRESET_NAMES)
    raise ValueError(f"Unknown URDF preset {preset!r}. Available presets: {valid}")
