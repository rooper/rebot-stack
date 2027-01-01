# rebot_b601_description

URDF and meshes for the Seeed reBot Arm B601-DM (Damiao motors), plus a ros2_control description.

- `urdf/ReBot_Arm_DM.urdf.xacro`: Seeed's model with measured finger masses; the gripper part only with `tool:=gripper`. Mesh paths use `package://`.
- `urdf/rebot_b601.urdf.xacro`: adds `gripper_tcp` (between the fingertips, +Z = approach) and ros2_control.
  `hardware:=mock` uses `mock_components/GenericSystem`. `hardware:=driver` uses `rebot_hardware/RebotUdpSystem`.

The URDF and meshes are from Seeed Studio's reBot Arm and are licensed CERN-OHL-W-2.0 (see LICENSE).
