
import mujoco
import mujoco.viewer
from pathlib import Path

# --------------------------------------------------
# Model
# --------------------------------------------------

MODEL_PATH = (
    Path(__file__).resolve().parents[1]
    / "models"
    / "scenes"
    / "ur5e_view.xml"
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

# --------------------------------------------------
# Initialize zero pose
# --------------------------------------------------

zero_key = mujoco.mj_name2id(
    model,
    mujoco.mjtObj.mjOBJ_KEY,
    "zero"
)

mujoco.mj_resetDataKeyframe(model, data, zero_key)
mujoco.mj_forward(model, data)

# --------------------------------------------------
# Print information
# --------------------------------------------------

joint_names = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

print("=" * 55)
print("UR5e + Ping Pong Paddle | ZERO POSE")
print("=" * 55)

for name in joint_names:
    joint_id = mujoco.mj_name2id(
        model,
        mujoco.mjtObj.mjOBJ_JOINT,
        name
    )

    qpos_address = model.jnt_qposadr[joint_id]
    angle = data.qpos[qpos_address]

    print(f"{name:25s}: {angle: .4f} rad")

print("-" * 55)

for name in ["attachment_site", "paddle_hit_center"]:
    site_id = mujoco.mj_name2id(
        model,
        mujoco.mjtObj.mjOBJ_SITE,
        name
    )

    print(f"{name:25s}: {data.site_xpos[site_id]}")

print("=" * 55)
print("Opening MuJoCo viewer...")

# --------------------------------------------------
# Interactive viewer
# --------------------------------------------------


with mujoco.viewer.launch_passive(model, data) as viewer:

    # Show rotational joint axes
    viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = True

    # Show coordinate frames attached to robot bodies
    viewer.opt.frame = mujoco.mjtFrame.mjFRAME_BODY

    # Show joint names
    viewer.opt.label = mujoco.mjtLabel.mjLABEL_JOINT

    while viewer.is_running():
        viewer.sync()


