# UR5e Dynamic Ball Manipulation
 
A MuJoCo research platform for studying dynamic manipulation: intercepting a falling ping-pong ball with a UR5e arm and a rigidly mounted paddle, and regulating its post-impact trajectory. The project combines physics simulation, analytical and numerical robot kinematics, and classical motion control, as a foundation for a planned reinforcement-learning phase. It is an ongoing personal research project, not a completed autonomous table-tennis system.
 
## Research motivation
 
Dynamic manipulation requires a robot to reason about motion and contact over short time horizons: a controller must place a paddle at the right position, orientation, and velocity to meet a moving ball and shape its outgoing trajectory. Before any contact-timing or learning-based policy can be trusted, the underlying kinematics and pose-control layer have to be correct and verifiable — which is the current focus of this repository.
 
**Research question:** How can a robotic manipulator intercept a moving ball and regulate its post-impact trajectory through coordinated motion control and learning-based manipulation?
 
## Current status
 
Implemented: a six-axis UR5e MJCF model (kinematics preserved from the official description), a rigid paddle end-effector, a free-body ping-pong ball, a combined simulation scene, and model-viewing/posing utilities.
 
Kinematics and control, the current focus:
- **Forward kinematics** — a closed-form Product-of-Exponentials solution (Lynch & Park, *Modern Robotics*, space-frame convention) for the UR5e + paddle, supporting both the paddle-center and wrist-flange frames. Verified against MuJoCo's own forward kinematics to ~1e-15 positional/rotational error over randomized joint configurations, with a repeatable self-test to re-derive and re-verify the model if the robot description changes.
- **Inverse kinematics** — a damped-least-squares (Levenberg–Marquardt-style) numerical solver operating on the site Jacobian at the paddle's hit-center, used to compute feasible joint configurations for a target paddle pose and orientation.
 
Work in progress: generalizing the current pose-to-pose IK solver into a full differential/Cartesian IK controller (joint-velocity tracking of a moving Cartesian target, with explicit joint-limit handling) — the motion-control layer the project needs before the reinforcement-learning phase.
 
Not yet implemented: ball-trajectory prediction, impact planning, a trained Gymnasium environment, reinforcement learning, ROS 2 integration, perception, and hardware validation.
 
## Architecture
 
```mermaid
flowchart LR
  Sim[Ball and robot simulation<br/>implemented] --> Obs[State observation<br/>sim state in scripts]
  Obs --> Pred[Trajectory prediction<br/>planned]
  Pred --> Plan[Impact planning<br/>planned]
  Plan --> Ctrl[Robot control<br/>PoE forward kinematics + Jacobian IK implemented;<br/>differential IK / RL in progress]
  Ctrl --> Arm[UR5e and fixed paddle<br/>implemented]
  Arm --> Contact[Ball-paddle interaction<br/>modeled]
  Contact --> Sim
```
 
## Repository map
 
```text
.
├── README.md
├── docs/                 # project brief, architecture, experiments, roadmap
├── ipynb/                # forward-kinematics (Product of Exponentials) notebook
├── MuJoCo/
│   ├── models/           # UR5e, paddle, objects, composed scenes
│   ├── scripts/          # viewer and pose-IK utilities
│   ├── src/control/kinematics/  # PoE forward-kinematics module
│   ├── configs/          # currently empty
│   ├── results/          # currently empty
│   ├── src/{rl,simulation}/     # currently empty, reserved for the RL phase
│   └── tests/            # currently empty
├── requirements.txt
└── ros2_ws/              # reserved for later ROS 2 integration, not yet populated
```
 
## Model and methods
 
The scene uses a six-revolute-joint UR5e description derived from the ROS-Industrial UR description and converted to MJCF. The paddle is a rigid, zero-DOF body attached below `wrist_3_link`; its hit-center site is `paddle_hit_center`. The ping-pong ball is a free body (20 mm radius, 2.7 g); a separate simplified table model is defined but not included in the current scene. Scene gravity is -9.81 m/s², timestep 0.0005 s, `implicitfast` integrator, and elliptic contact cone. See [technical architecture](docs/TECHNICAL_ARCHITECTURE.md) and [model notes](docs/MODEL_NOTES.md) for detail.
 
## Setup and running
 
Python requirements are pinned in [requirements.txt](requirements.txt). Install them in a virtual environment with `python -m pip install -r requirements.txt`. Commands below assume the repository root and a working graphical MuJoCo viewer where applicable. The model-loading commands in scripts use paths relative to `MuJoCo/`, so run them from that directory:
 
```bash
cd MuJoCo
python scripts/view_and_pose.py
python scripts/solve_ready_pose.py
```
 
`view_and_pose.py` opens the combined scene for interactive control and lets you dump the live pose as an XML `<key>` entry. `solve_ready_pose.py` runs the damped-least-squares Jacobian IK solve for a target paddle pose and prints the resulting joint configuration. `ur5e_view.xml` is the robot-only viewing scene; `ur5e_ball_scene.xml` is the combined experiment scene. A standalone `mujoco.viewer` launch CLI is not configured in this repository.
 
## Limitations and roadmap
 
The present controller is a pose-to-pose damped-least-squares Jacobian IK solve: given a target paddle position and facing direction, it converges to a feasible joint configuration, but it does not yet track a moving Cartesian target, plan impact time, or command paddle velocity. Contact parameters are simulation choices and have not been calibrated against physical hardware. No real-world validation, perception pipeline, sensor model, learning policy, or ROS 2 integration is present.
 
Next stages: extend the current Jacobian IK solver into a differential/Cartesian IK controller; estimate ball state and predict impact; plan impact pose and velocity; evaluate stable repeated bouncing; build a Gymnasium task and train SAC, with PPO as a comparison baseline; test noise, delay, and domain randomization; integrate ROS 2; explore compliant/sensorized paddle hardware. See [research roadmap](docs/RESEARCH_ROADMAP.md).
 
## References and acknowledgements
 
- [MuJoCo documentation](https://mujoco.readthedocs.io/)
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
- Lynch and Park, *Modern Robotics*, [online edition](https://modernrobotics.org/)
- [Gymnasium documentation](https://gymnasium.farama.org/)
- [Stable-Baselines3 documentation](https://stable-baselines3.readthedocs.io/)
- [ROS 2 documentation](https://docs.ros.org/)
- [Universal Robots ROS 2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)
 
The bundled UR5e MJCF identifies its source as ROS-Industrial's public URDF and carries a BSD-3-Clause license. Preserve the upstream [README](MuJoCo/models/robot/ur5e/README.md), [LICENSE](MuJoCo/models/robot/ur5e/LICENSE), and [CHANGELOG](MuJoCo/models/robot/ur5e/CHANGELOG.md) with the model. No repository-wide license is declared.
 