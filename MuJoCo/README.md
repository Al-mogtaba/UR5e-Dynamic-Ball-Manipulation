# MuJoCo simulation

The simulation assets are grouped under `models/`: `robot/ur5e` contains the UR5e kinematic tree, meshes, and robot-only scene; `end_effector` contains the paddle wrapper and included rigid body; `objects` contains the ball and table fragments; `scenes` composes these elements. `scripts/` contains the viewer and pose-IK utilities. `src/control/kinematics/` contains the Product-of-Exponentials forward-kinematics module. `configs`, `results`, `src/{rl,simulation}`, and `tests` are present but empty in this checkout, reserved for the upcoming control and learning phases.

## How the XML files compose

`scenes/ur5e_ball_scene.xml` sets simulation options and world lighting/ground, includes `objects/ping_pong_ball.xml`, then includes `robot/ur5e/ur5e.xml`. The robot file defines six joints, position-like general actuators, meshes, and keyframes. Inside `wrist_3_link`, it directly includes `end_effector/paddle_body.xml` under `paddle_mount`. `paddle_body.xml` is a body fragment, not a standalone model. `paddle.xml` is a wrapper that declares its defaults/materials and includes that body; the combined robot duplicates those defaults and materials to resolve the fragment in the host model. `objects/table.xml` defines a table body at x=1.5 m.

`robot/ur5e/scene.xml` is a separate robot-only visual environment with its own floor and lighting; it is not included by the combined scene. `scenes/ur5e_view.xml` is an alternative scene file; inspect it before choosing it for an experiment. The robot origin is the world origin; table is translated along +X. Ball and paddle coordinates in the scene are world coordinates after model composition.

## Parameters and contacts

Ball: sphere radius 0.02 m, mass 0.0027 kg, free joint, explicit diagonal inertia 7.2e-7 kg m². Table top half-sizes are (1.37, 0.7625, 0.02) m, centered at local z=0.74 m; table body position is (1.5, 0, 0) m. Paddle assembly declared mass sums to 0.18 kg, with an 84 mm radius cylindrical blade core and rubber faces; rigid attachment is via `paddle_mount` at the wrist site transform. Main scene gravity is (0,0,-9.81), timestep 0.0005 s, integrator `implicitfast`, contact cone `elliptic`. Ball geom uses `condim=6`, friction (0.3, 0.002, 0.0001), `solref="0.004 0.3"`; rubber faces use `solref="0.005 0.2"`, `solimp="0.9 0.99 0.001"`. See model files for complete values.

## Kinematics

`src/control/kinematics/poe_fk.py` implements `UR5ePaddleFK`, a closed-form Product-of-Exponentials forward-kinematics class (Lynch & Park, *Modern Robotics*, space-frame convention) for the UR5e + paddle. It supports the `paddle_center` and `flange` (wrist-3 / attachment-site) frames, with the screw axes and home configuration read directly from MuJoCo's own `xanchor`/`xaxis`/site pose rather than hand-derived. A `self_test()` method cross-validates the module against MuJoCo's own forward kinematics over randomized joint configurations (observed max error on the order of 1e-15) and can be rerun to re-verify the model if the robot description changes.

## Scripts

Run from this directory because model paths are relative to it:

```bash
python scripts/view_and_pose.py
python scripts/solve_ready_pose.py
```

`view_and_pose.py` loads the combined scene and lets the user manipulate actuator controls interactively, with a key command to print the live pose as a ready-to-paste `<key>` entry. `solve_ready_pose.py` computes a candidate joint configuration for a target paddle site pose using the MuJoCo site Jacobian and a damped-least-squares update — the current pose-IK solver, being generalized into a differential/Cartesian controller next. `view_robot_zero.py` loads the robot-only scene at its zero keyframe and prints joint angles and site positions, useful for sanity-checking frame conventions against the kinematics module. `bounce_env.py` is a placeholder Gymnasium `Env` scaffold to be filled in during the reinforcement-learning phase; it is currently empty. `solve_ready_pose.py` computes but does not persist XML changes.

The combined scene contains a correctly sized `home_with_ball` keyframe. The inherited robot-only `home` and `ready` keyframes are not safe reset choices in this combined model because the added ball free joint changes generalized-coordinate layout. Use `home_with_ball` when resetting through scripts. Headless execution and package compatibility were not verified during this documentation pass.