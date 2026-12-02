---
robot-md-version: 1
package: so-arm101-actuator
version: 0.3.0
rpn: RPN-000000000002
hardware-class: so-arm101
capabilities:
  - arm.home
  - arm.reach
  - arm.reach_point
  - arm.move_to
  - arm.grip
  - arm.state
  - status.report
  - arm.estop
  - arm.estop.clear
entry-point: so_arm101_actuator.actuator:SOArm101Actuator
gateway-min: 0.5.0a1
license: Apache-2.0
homepage: https://github.com/RobotRegistryFoundation/so-arm101-actuator
cookbook: https://robotmd.dev/cookbook/beat-8/
---

# SO-ARM101 Actuator

Actuator Protocol driver for the SO-ARM101 (Hugging Face / The Robot Studio's
5-DOF + gripper arm), `RPN-000000000002`. Wraps the SCS/STS servo wire protocol
with checked, paced workspace motion and a best-effort software hold (`arm.estop`
— **not** an ISO 13850 hardware E-stop).

## Capabilities

- `arm.home` — move to the manifest's taught `ready` pose (checked & paced).
- `arm.reach` — move to the offset `ready` pose (checked & paced).
- `arm.reach_point` — closed-loop encoder-steered reach within the workspace.
- `arm.move_to` — analytic tool-down Cartesian IK move (checked & paced).
- `arm.grip` — open or close the gripper within its calibrated travel (actuate/commission).
- `arm.state` — read joint angles, forward-kinematics tip pose, and tool name.
- `status.report` — read joint positions and best-effort motor temperatures.
- `arm.estop` — best-effort software hold and latch (read/actuate/commission).
- `arm.estop.clear` — release the software latch (commission tier only).

## Default wiring & config

USB-C from servo bus to host, default port `/dev/ttyACM0` at 1 Mbps. Pass
`port` and `baud` via the gateway actuator config dict (`bearers.yaml` /
`actuator_config`) or `SOArm101Actuator.from_default_port(port=..., baud=...)`.
Envelope tuning overrides use `SO_ARM101_HOME_POSE_RAD`,
`SO_ARM101_SAFE_RANGE_RAD`, `SO_ARM101_MOVE_TOLERANCE_RAD`,
`SO_ARM101_WORKSPACE_MARGIN_MM`, and `SO_ARM101_ADOPT_REFERENCE_TICKS`.

## See also

- Cookbook beat 8: https://robotmd.dev/cookbook/beat-8/
- Case studies: https://robotmd.dev/case-studies/
