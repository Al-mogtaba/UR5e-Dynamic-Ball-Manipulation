# Experiment log

Entries summarize repository artifacts and supplied project status. Reported outcomes were not independently reproduced during documentation work.

## Robot model and visualization
**Objective:** inspect UR5e geometry and pose. **Setup/method:** UR5e MJCF, mesh visuals, simplified collision geometry; `MuJoCo/scripts/view_and_pose.py`. **Result:** project status reports model preparation and visualization. **Limitations:** no recorded configuration sweep or validation report. **Next:** validate joint ranges and collision geometry.

## Paddle integration
**Objective:** provide a table-tennis end effector. **Setup/method:** fixed body included under `wrist_3_link` via `paddle_mount`; hit center `paddle_hit_center`. **Result:** XML declares 0.18 kg assembly; status reports integration. **Limitations:** hardware fit/inertia unverified. **Next:** check reachable strike poses and tool transform.

## Ball, table, and contact
**Objective:** model flight and contact surfaces. **Setup/method:** free ball included in `ur5e_ball_scene.xml`; `table.xml` exists but is not included. **Result:** project status reports contact testing; no reproducible test harness/data exists in this checkout. **Limitations:** parameters are uncalibrated. **Next:** log controlled drop/impact pre- and post-contact velocities.

## Forward kinematics (Product of Exponentials)
**Objective:** obtain a closed-form forward-kinematics map for the UR5e + paddle. **Method:** space-frame screw axes and home configuration derived directly from MuJoCo's own `xanchor`/`xaxis`/site pose at the zero configuration (`MuJoCo/src/control/kinematics/poe_fk.py`), following Lynch & Park's Product-of-Exponentials formulation. **Result:** `self_test()` cross-validates the closed-form map against MuJoCo's own forward kinematics over 50 randomized joint configurations, for both the paddle-center and wrist-flange frames; reported max position/rotation error on the order of 1e-15. **Limitations:** valid only for the current kinematic description; S/M must be regenerated if link offsets change. **Next:** use this module as the analytic backbone for the differential IK controller.

## Basic IK
**Objective:** solve a target paddle pose. **Method:** `solve_ready_pose.py` uses the site Jacobian and damped least-squares updates over six arm DOFs. **Result:** solver script is present; numerical convergence results are not recorded. **Limitations:** offline pose solve does not plan contact timing or Cartesian velocity. **Next:** generalize into a differential/Cartesian IK controller with joint-velocity tracking, ahead of the Gymnasium/RL phase.