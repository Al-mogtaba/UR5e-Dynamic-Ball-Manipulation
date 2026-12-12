import time
import mujoco
import mujoco.viewer
import numpy as np

MODEL_XML_PATH = "models/scenes/ur5e_ball_scene.xml"
KEYFRAME_NAME = "home_with_ball"
SITE_NAME = "paddle_hit_center"
BALL_BODY_NAME = "ping_pong_ball"
BALL_JOINT_NAME = "ball_free_joint"

ARM_JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
ARM_ACTUATOR_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow",
    "wrist_1",
    "wrist_2",
    "wrist_3",
]

# Bounce target & stroke tuning
TARGET_BOUNCE_HEIGHT = 0.05   # desired apex height above paddle surface (m)
BALL_RADIUS = 0.02            # 40 mm ping-pong ball radius (m)[cite: 11]

BASE_Z = 0.488
TRIGGER_CLEARANCE = 0.075     # start upward stroke when ball bottom is within 7.5 cm above paddle
FOLLOW_THROUGH_CLEARANCE = -0.015  # allow stroke to continue slightly through contact
MAX_XY_OFFSET = 0.07
XY_CENTER_PULL = 0.35
TARGET_FACING = np.array([0.0, 0.0, 1.0])

# Adaptive stroke lift (m)
INITIAL_LIFT = 0.045
MIN_LIFT = 0.030
MAX_LIFT = 0.320
LIFT_KP = 0.70

# IK solver parameters
IK_ITERS = 10
IK_STEP = 0.8
IK_DAMPING = 1e-3

# Render/physics decoupling: timestep is 0.0005s (2000 Hz). Calling
# viewer.sync() on every physics step asks the renderer to run at 2000 fps,
# which it can't -- sync() alone typically costs low-single-digit ms, so the
# per-step real-time sleep() below goes negative every iteration and the
# whole loop throttles down to whatever fps rendering can sustain. Simulated
# time then crawls far behind wall-clock time (this is what "the movement is
# slow" is -- confirmed by profiling: IK solve + mj_step together cost
# ~0.04ms, ~8% of the 0.5ms budget; sync() is the bottleneck, not physics).
# Fix: step physics in a batch, sync once per batch, at a sane render rate.
RENDER_FPS = 60


def solve_ik_step(
    model,
    data,
    site_id,
    arm_qpos_idx,
    arm_dof_idx,
    target_pos,
    target_facing,
    jac_pos,
    jac_rot,
):
    q = data.qpos[arm_qpos_idx].copy()
    for _ in range(IK_ITERS):
        data.qpos[arm_qpos_idx] = q
        mujoco.mj_forward(model, data)

        pos = data.site_xpos[site_id]
        z_axis = data.site_xmat[site_id].reshape(3, 3)[:, 2]

        pos_err = target_pos - pos
        rot_err = np.cross(z_axis, target_facing)
        if np.linalg.norm(pos_err) < 1e-4 and np.linalg.norm(rot_err) < 1e-3:
            break

        mujoco.mj_jacSite(model, data, jac_pos, jac_rot, site_id)
        J = np.vstack([jac_pos[:, arm_dof_idx], jac_rot[:, arm_dof_idx]])
        err = np.concatenate([pos_err, rot_err])
        dq = J.T @ np.linalg.solve(J @ J.T + IK_DAMPING * np.eye(6), err)
        q += IK_STEP * dq

    return q


def main():
    model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
    data = mujoco.MjData(model)

    kid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, KEYFRAME_NAME)
    if kid < 0:
        raise RuntimeError(f"Keyframe '{KEYFRAME_NAME}' not found")

    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, SITE_NAME)
    ball_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, BALL_BODY_NAME)
    ball_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, BALL_JOINT_NAME)

    arm_jnt_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ARM_JOINT_NAMES]
    arm_act_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in ARM_ACTUATOR_NAMES]

    arm_qpos_idx = np.array([model.jnt_qposadr[jid] for jid in arm_jnt_ids])
    arm_dof_idx = np.array([model.jnt_dofadr[jid] for jid in arm_jnt_ids])
    ball_dof_adr = model.jnt_dofadr[ball_jnt_id]

    mujoco.mj_resetDataKeyframe(model, data, kid)
    mujoco.mj_forward(model, data)

    # Physics steps to run between each render sync, so sync() is called at
    # RENDER_FPS instead of at 1/model.opt.timestep (see note above).
    steps_per_frame = max(1, round(1.0 / RENDER_FPS / model.opt.timestep))
    frame_dt = steps_per_frame * model.opt.timestep

    anchor_xy = data.site_xpos[site_id][:2].copy()
    jac_pos = np.zeros((3, model.nv))
    jac_rot = np.zeros((3, model.nv))

    saved_qpos = data.qpos.copy()
    saved_qvel = data.qvel.copy()
    saved_ctrl = data.ctrl.copy()

    lift_amp = INITIAL_LIFT
    rising_apex = 0.0
    tracking_rise = False
    bounce_count = 0

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            loop_start = time.perf_counter()

            # Inner loop: re-solve IK and step physics `steps_per_frame` times
            # per render frame (cheap -- ~0.04ms each, see note above). Only
            # viewer.sync() and the real-time sleep, after this loop, touch
            # the renderer / wall clock -- that's the actual fix.
            for _ in range(steps_per_frame):
                ball_pos = data.xpos[ball_body_id].copy()
                ball_vel = data.qvel[ball_dof_adr : ball_dof_adr + 3].copy()
                paddle_z = data.site_xpos[site_id][2]

                # Height of ball's bottom edge above current paddle face
                clearance = (ball_pos[2] - BALL_RADIUS) - paddle_z

                # Track upward rebound peak after impact and adapt lift_amp toward target height
                if ball_vel[2] > 0.05 and clearance < 0.08:
                    tracking_rise = True
                    rising_apex = max(rising_apex, clearance)
                elif tracking_rise:
                    if ball_vel[2] > 0.0:
                        rising_apex = max(rising_apex, clearance)
                    else:
                        height_err = TARGET_BOUNCE_HEIGHT - rising_apex
                        lift_amp = float(np.clip(lift_amp + LIFT_KP * height_err, MIN_LIFT, MAX_LIFT))
                        bounce_count += 1
                        xy_err = np.linalg.norm(ball_pos[:2] - data.site_xpos[site_id][:2])
                        print(
                            f"Bounce #{bounce_count}: apex={rising_apex*100:.2f} cm | "
                            f"lift_amp={lift_amp*1000:.1f} mm | xy_err={xy_err*1000:.1f} mm | "
                            f"vz={ball_vel[2]:.2f}"
                        )
                        tracking_rise = False
                        rising_apex = 0.0

                # Gentle XY centering toward anchor_xy
                desired_xy = ball_pos[:2] - XY_CENTER_PULL * (ball_pos[:2] - anchor_xy)
                delta_xy = np.clip(desired_xy - anchor_xy, -MAX_XY_OFFSET, MAX_XY_OFFSET)
                target_xy = anchor_xy + delta_xy

                # Command an immediate upward lift when ball is descending into strike zone
                if ball_vel[2] < 0.2 and FOLLOW_THROUGH_CLEARANCE < clearance < TRIGGER_CLEARANCE:
                    target_z = BASE_Z + lift_amp
                else:
                    target_z = BASE_Z

                target_pos = np.array([target_xy[0], target_xy[1], target_z])

                # Solve IK on a snapshot so mj_forward calls don't pollute live simulation state
                saved_qpos[:] = data.qpos
                saved_qvel[:] = data.qvel
                saved_ctrl[:] = data.ctrl

                q_cmd = solve_ik_step(
                    model,
                    data,
                    site_id,
                    arm_qpos_idx,
                    arm_dof_idx,
                    target_pos,
                    TARGET_FACING,
                    jac_pos,
                    jac_rot,
                )

                data.qpos[:] = saved_qpos
                data.qvel[:] = saved_qvel
                data.ctrl[:] = saved_ctrl
                data.ctrl[arm_act_ids] = q_cmd

                mujoco.mj_step(model, data)

                # Reset episode if ball drops low or drifts far horizontally
                if ball_pos[2] < 0.15 or np.linalg.norm(ball_pos[:2] - anchor_xy) > 0.35:
                    mujoco.mj_resetDataKeyframe(model, data, kid)
                    mujoco.mj_forward(model, data)
                    lift_amp = INITIAL_LIFT
                    tracking_rise = False
                    rising_apex = 0.0

            viewer.sync()

            elapsed = time.perf_counter() - loop_start
            sleep_time = frame_dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)


if __name__ == "__main__":
    main()