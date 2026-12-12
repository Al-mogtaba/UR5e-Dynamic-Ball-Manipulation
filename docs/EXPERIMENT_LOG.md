# Experiment log

Entries summarize repository artifacts and supplied project status. Reported outcomes were not independently reproduced during documentation work.

## Robot model and visualization
**Objective:** inspect UR5e geometry and pose. **Setup/method:** UR5e MJCF, mesh visuals, simplified collision geometry; `MuJoCo/scripts/view_and_pose.py`. **Result:** project status reports model preparation and visualization. **Limitations:** no recorded configuration sweep or validation report. **Next:** validate joint ranges and collision geometry.

## Paddle integration
**Objective:** provide a table-tennis end effector. **Setup/method:** fixed body included under `wrist_3_link` via `paddle_mount`; hit center `paddle_hit_center`. **Result:** XML declares 0.18 kg assembly; status reports integration. **Limitations:** hardware fit/inertia unverified. **Next:** check reachable strike poses and tool transform.

## Ball, table, and contact
**Objective:** model flight and contact surfaces. **Setup/method:** free ball included in `ur5e_ball_scene.xml`; `table.xml` exists but is not included. **Result:** project status reports contact testing; no reproducible test harness/data exists in this checkout. **Limitations:** parameters are uncalibrated. **Next:** log controlled drop/impact pre- and post-contact velocities.

## Basic IK
**Objective:** solve a target paddle pose. **Method:** `solve_ready_pose.py` uses site Jacobian and damped least-squares updates over six arm DOFs. **Result:** solver script is present; numerical convergence results are not recorded. **Limitations:** offline pose solve does not plan contact timing or Cartesian velocity. **Next:** record errors/convergence and add differential IK baseline.

## Initial bouncing
**Objective:** maintain ball bounce. **Method:** `ik_bounce_test.py` heuristically updates targets and actuator positions. **Result:** supplied status reports about 5–6 consecutive bounces before height decays and the ball falls. **Limitations:** no logged dataset; position IK does not sufficiently compensate for ball displacement and required paddle velocity at impact. **Next:** log contact timing and ball/paddle state, then compare velocity-aware interception.
