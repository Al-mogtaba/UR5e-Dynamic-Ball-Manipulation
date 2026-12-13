# Technical architecture

## Implemented system

The combined MJCF scene is `MuJoCo/models/scenes/ur5e_ball_scene.xml`. It sets gravity, 0.0005 s timestep, `implicitfast`, elliptic contact cone, ground, and scene lighting. It includes the ball and the robot description. `table.xml` exists but is not included in this scene. MuJoCo compiles the robot's six revolute joints, actuator definitions, mesh visuals, capsule/cylinder collision approximations, and keyframes into one model.

The robot base is at world origin (with the base body's quaternion as specified in XML). If included, the table body is translated +1.5 m along X. The ball's initial body position is (-0.134, 0.492, 0.488) m. The robot wrist defines `attachment_site`; a fixed `paddle_mount` body duplicates that site position and quaternion. The paddle's `paddle_hit_center` site marks the blade center. The body has no joint, so it adds no independent DOF. Paddle blade geometry uses a cylinder core and two face cylinders; its face normal follows the transformed local +Z axis.

The ball is a 20 mm radius free sphere, 2.7 g, with explicit inertia. Ball contact uses six-dimensional contact, friction, priority, and compliant contact parameters. Paddle rubber faces have higher geom priority and their own contact parameters. The scene's ground plane also uses six-dimensional contact. These are simulator parameters, not experimentally calibrated material properties.

## Control and execution flow

`src/control/kinematics/poe_fk.py` provides a closed-form Product-of-Exponentials forward-kinematics map for the same paddle-center and flange frames, independent of a live MuJoCo instance (plain NumPy, no MuJoCo dependency at import time). It is used to cross-validate the numerical IK solve below, not to replace it, and is intended as the analytic backbone when the controller is generalized to track moving Cartesian targets.

`solve_ready_pose.py` selects the six arm DOFs, obtains site translational/rotational Jacobians with `mj_jacSite`, forms a stacked 6x6 Jacobian, and applies a damped least-squares update to joint positions until position and face-direction error tolerances are met or iteration limit is reached. This is an offline pose solve; it does not implement differential IK velocity control. Generalizing it into a Cartesian/differential IK controller is the current work, ahead of the planned RL phase.

```mermaid
flowchart TD
  XML[ MJCF scene and included models ] --> Compile[MuJoCo model/data]
  Compile --> State[Simulator ball and robot state]
  State --> Viewer[Interactive viewer / pose utilities]
  State --> FK[PoE closed-form forward kinematics]
  State --> IK[Site-Jacobian damped least-squares IK]
  FK -. cross-checks .-> IK
  IK --> Target[Joint position targets]
  Target --> Act[UR5e general actuators]
  Act --> Contact[Robot, paddle, ball contact]
  Contact --> Compile
  State -. planned .-> Estimate[Ball state estimation]
  Estimate -. planned .-> Predict[Trajectory and impact prediction]
  Predict -. planned .-> Plan[Impact pose and velocity planning]
  Plan -. planned .-> Control[Differential IK control, then RL]
```

## Planned modules and caveats

Not present as implemented modules: trajectory prediction, impact planner, differential IK controller, observation-delay/noise model, Gymnasium environment, SAC/PPO training, ROS 2 interface, vision, and physical robot interface. `MuJoCo/src/{rl,simulation}` and some workspace directories remain empty; `src/control/kinematics` now holds the PoE forward-kinematics module described above. The robot-only `scene.xml` is separate from the combined experiment scene. Inherited `home` and `ready` robot keyframes are robot-only-sized; the combined scene uses `home_with_ball` to account for the ball's free joint.