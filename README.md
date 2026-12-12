# UR5e Dynamic Ball Manipulation

A MuJoCo study of intercepting and repeatedly bouncing a ping-pong ball with a UR5e arm and a rigidly mounted paddle. The current repository contains a simulation model, model-viewing utilities, an iterative IK pose solver, and a heuristic bouncing experiment. It is an early experimental platform, not a completed autonomous table-tennis system.

## Research motivation

Dynamic manipulation requires the robot to reason about motion and contact over short time horizons. This project investigates how a manipulator can meet a moving ball with a controlled paddle pose and velocity, then regulate the ball's post-impact trajectory. The current experiment exposes a central challenge: position IK alone does not adequately compensate for ball displacement and paddle velocity at impact. The supplied project status reports roughly 5–6 consecutive bounces before bounce height decays and the ball falls; this result has not been independently reproduced as part of this documentation pass.

**Research question:** How can a robotic manipulator intercept a moving ball and regulate its post-impact trajectory through coordinated motion control and learning-based manipulation?

## Current status

Implemented in the checkout: UR5e MJCF, fixed paddle geometry, ball include, separate table model fragment, combined scene, viewer/pose utilities, damped least-squares site-pose IK, and an interactive heuristic bounce script. Trajectory prediction, differential IK velocity control, a Gymnasium environment, reinforcement learning, ROS 2, vision, and hardware validation are proposed work, not implemented modules here.

## Architecture

```mermaid
flowchart LR
  Sim[Ball and robot simulation<br/>implemented] --> Obs[State observation<br/>sim state in scripts]
  Obs --> Pred[Trajectory prediction<br/>planned]
  Pred --> Plan[Impact planning<br/>planned]
  Plan --> Ctrl[Robot control<br/>position IK / heuristic implemented]
  Ctrl --> Arm[UR5e and fixed paddle<br/>implemented]
  Arm --> Contact[Ball-paddle interaction<br/>modeled]
  Contact --> Sim
```

## Repository map

```text
.
├── README.md
├── docs/                 # project brief, architecture, experiments, roadmap
├── ipynb/                # forward-kinematics notebook
├── MuJoCo/
│   ├── models/           # UR5e, paddle, objects, composed scenes
│   ├── scripts/          # viewer, pose IK, bounce experiments
│   ├── configs/          # currently empty
│   ├── results/          # currently empty
│   ├── src/              # currently empty package areas
│   └── tests/            # currently empty
├── requirements.txt
└── ros2_ws/              # currently empty
```

## Model and methods

The scene uses a six-revolute-joint UR5e description derived from the ROS-Industrial UR description and converted to MJCF. The paddle is a rigid, zero-DOF body attached below `wrist_3_link`; its hit-center site is `paddle_hit_center`. The ping-pong ball is a free body (20 mm radius, 2.7 g); a separate simplified table model is defined but not included in the current scene. Scene gravity is -9.81 m/s², timestep 0.0005 s, `implicitfast` integrator, and elliptic contact cone. See [technical architecture](docs/TECHNICAL_ARCHITECTURE.md) and [model notes](docs/MODEL_NOTES.md) for detail.

## Setup and running

Python requirements are pinned in [requirements.txt](requirements.txt). Install them in a virtual environment with `python -m pip install -r requirements.txt`. Commands below assume the repository root and a working graphical MuJoCo viewer where applicable. The model-loading commands in scripts use paths relative to `MuJoCo/`, so run them from that directory:

```bash
cd MuJoCo
python scripts/view_and_pose.py
python scripts/solve_ready_pose.py
python scripts/ik_bounce_test.py
```

`view_and_pose.py` opens the combined scene for interactive control. `solve_ready_pose.py` runs an iterative damped Jacobian IK calculation and prints a candidate joint pose. `ik_bounce_test.py` runs the heuristic bouncing experiment. `bounce_env.py` is an experimental script, not a Gymnasium environment. `ur5e_view.xml` is the robot-only viewing scene; `ur5e_ball_scene.xml` is the combined experiment scene. A standalone `mujoco.viewer` launch CLI is not configured in this repository.

## Limitations and roadmap

The present controller is a preliminary position-target IK loop with heuristic lift and XY centering. It does not explicitly plan impact time or target paddle velocity, and repeat-bounce stability remains limited. Contact parameters are simulation choices and have not been calibrated against physical hardware. No real-world validation, perception pipeline, sensor model, learning policy, or ROS 2 integration is present.

Next stages: validate contact and reachable workspace; implement Cartesian/differential IK; estimate ball state and predict impact; plan impact pose and velocity; evaluate stable bouncing; build a Gymnasium task and compare SAC/PPO; test noise, delay, and domain randomization; integrate ROS 2; explore compliant/sensorized paddle hardware. See [research roadmap](docs/RESEARCH_ROADMAP.md).

## References and acknowledgements

- [MuJoCo documentation](https://mujoco.readthedocs.io/)
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
- Lynch and Park, *Modern Robotics*, [online edition](https://modernrobotics.org/)
- [Gymnasium documentation](https://gymnasium.farama.org/)
- [Stable-Baselines3 documentation](https://stable-baselines3.readthedocs.io/)
- [ROS 2 documentation](https://docs.ros.org/)
- [Universal Robots ROS 2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)

The bundled UR5e MJCF identifies its source as ROS-Industrial's public URDF and carries a BSD-3-Clause license. Preserve the upstream [README](MuJoCo/models/robot/ur5e/README.md), [LICENSE](MuJoCo/models/robot/ur5e/LICENSE), and [CHANGELOG](MuJoCo/models/robot/ur5e/CHANGELOG.md) with the model. No repository-wide license is declared.
