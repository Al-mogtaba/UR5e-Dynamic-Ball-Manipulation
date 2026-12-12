import numpy as np
import mujoco

MODEL_XML_PATH = "models/scenes/ur5e_ball_scene.xml"

# --- EDIT THESE -------------------------------------------------------
TARGET_POS = np.array([-0.134, 0.492, 0.488])
TARGET_FACING_DIR = np.array([0.0, 0.0, 1.0])  # paddle face pointing straight up (+Z)

SITE_NAME = "paddle_hit_center"
ARM_JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
SEED_QPOS = np.array([-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])
MAX_ITERS = 500
POS_TOL = 1e-4
ROT_TOL = 1e-3
STEP_SCALE = 0.5
DAMPING = 1e-2
# -----------------------------------------------------------------------

model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
data = mujoco.MjData(model)

# Optional: start from home_with_ball so ball qpos is already valid
key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home_with_ball")
if key_id >= 0:
    mujoco.mj_resetDataKeyframe(model, data, key_id)

arm_jnt_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ARM_JOINT_NAMES]
if any(jid < 0 for jid in arm_jnt_ids):
    raise RuntimeError("One or more UR5e joint names were not found in model")

arm_qpos_idx = np.array([model.jnt_qposadr[jid] for jid in arm_jnt_ids])
arm_dof_idx = np.array([model.jnt_dofadr[jid] for jid in arm_jnt_ids])

data.qpos[arm_qpos_idx] = SEED_QPOS
mujoco.mj_forward(model, data)

site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, SITE_NAME)
if site_id < 0:
    raise RuntimeError(f"Site '{SITE_NAME}' not found in model")

target_facing = TARGET_FACING_DIR / np.linalg.norm(TARGET_FACING_DIR)

jac_pos = np.zeros((3, model.nv))
jac_rot = np.zeros((3, model.nv))


def site_pose():
    pos = data.site_xpos[site_id].copy()
    mat = data.site_xmat[site_id].reshape(3, 3).copy()
    return pos, mat


for it in range(MAX_ITERS):
    mujoco.mj_forward(model, data)
    pos, mat = site_pose()
    current_z = mat[:, 2]

    pos_err = TARGET_POS - pos
    rot_err = np.cross(current_z, target_facing)

    if np.linalg.norm(pos_err) < POS_TOL and np.linalg.norm(rot_err) < ROT_TOL:
        print(f"Converged in {it} iterations.")
        break

    mujoco.mj_jacSite(model, data, jac_pos, jac_rot, site_id)
    # Slice columns to only the 6 UR5e joint DOFs
    J = np.vstack([jac_pos[:, arm_dof_idx], jac_rot[:, arm_dof_idx]])
    err = np.concatenate([pos_err, rot_err])

    JT = J.T
    dq_arm = JT @ np.linalg.solve(J @ JT + DAMPING * np.eye(6), err)
    data.qpos[arm_qpos_idx] += STEP_SCALE * dq_arm
else:
    print("WARNING: did not fully converge, showing best effort result")

pos, mat = site_pose()
arm_qpos = data.qpos[arm_qpos_idx].copy()
print("\nFinal paddle_hit_center world pos:", pos)
print("Final paddle face normal (local +Z world):", mat[:, 2])
print("Target pos:", TARGET_POS, " Target facing:", target_facing)

print("\n--- Paste into <key name=\"ready\"> in ur5e.xml (6 arm DOFs) ---")
print(
    f'<key name="ready" qpos="{" ".join(f"{v:.6f}" for v in arm_qpos)}" '
    f'ctrl="{" ".join(f"{v:.6f}" for v in arm_qpos)}/>'
)