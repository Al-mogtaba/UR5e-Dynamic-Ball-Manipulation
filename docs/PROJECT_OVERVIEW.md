# Project brief: dynamic ball manipulation with a UR5e

## Motivation and problem

Repeatedly bouncing a lightweight ball requires a robot to coordinate motion and contact: estimate ball state, predict when and where interception is feasible, move the paddle into position, and shape paddle velocity and orientation at impact. This is a useful focused problem in dynamic manipulation because small errors in timing or contact state can strongly alter the outgoing trajectory.

**Research question:** How can a robotic manipulator intercept a moving ball and regulate its post-impact trajectory through coordinated motion control and learning-based manipulation?

## Objectives and scope

The project aims to establish a simulation platform for studying ball interception and repeated bouncing, characterize the limits of position-based IK with heuristic targets, and develop progressively more capable classical and learning-based controllers. Current scope is a MuJoCo UR5e with a rigid paddle, a free ping-pong ball, and simplified table geometry. The model assumes known simulator state; perception, sensor noise, communication delay, hardware compliance, and sim-to-real transfer remain outside the implemented system.

## Existing implementation and findings

The repository includes a six-axis UR5e MJCF model, paddle body rigidly mounted to the wrist, ping-pong ball and table model fragments, and a combined simulation scene. Python utilities provide interactive visualization, a damped least-squares Jacobian IK pose solve, and a heuristic bouncing experiment. The supplied project status reports approximately five to six consecutive bounces before the ball loses height and falls. The stated limitation is insufficient compensation for ball displacement and required paddle velocity during impact. These observations motivate further experiments; they are not evidence of a solved or robust bounce task.

## Proposed methodology

First validate model loading, reachability, and contact behavior across controlled initial states. Establish a classical baseline using Cartesian velocity control and differential IK, with explicit joint and workspace limits. Add ball state estimation and ballistic trajectory prediction, then plan feasible impact position, timing, paddle orientation, and velocity. Evaluate repeated-bounce consistency. After establishing reproducible baselines, formulate a Gymnasium environment and train SAC, with PPO as a comparison. Introduce observation noise, delay, and domain randomization for robustness studies. ROS 2 and hardware work follow only after simulation behavior is characterized.

## Expected contributions and extensions

Expected outputs are a documented simulation benchmark, an empirical comparison of position IK and velocity-aware impact control, and an evaluation protocol for repeated bouncing under controlled uncertainty. Potential extensions include vision-based state estimation, compliant or sensorized paddle design, sim-to-real transfer, and broader dynamic manipulation tasks. These are intended contributions, not completed results.
