"""
Interactive viewer for ur5e_ball_scene.xml with live joint control.

Run from the repo root:
    python3 scripts/view_and_pose.py

Controls in the viewer window:
  - Press the keyframe number keys (if your MuJoCo build supports it) or
    use the on-screen "Simulation" tab in the right panel to load a keyframe
    (home, ready, home_with_ball, ready_with_ball, etc.) by selecting it
    from the dropdown and clicking "Load".
  - Space: pause/unpause physics.
  - Ctrl+Right-click-drag: apply a force to a body (great for nudging the
    ball or testing paddle contact).
  - Right panel -> "Control" tab: six sliders, one per actuator
    (shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3) --
    drag these to pose the arm live and read off the resulting angles in
    radians directly from the sliders.
  - Right panel -> "Joint" tab: shows qpos directly, including the ball's
    free joint if you want to manually place the ball too.

To print the current pose to the terminal, press 'P' in the viewer
(custom key callback below) -- it dumps a ready-to-paste <key> line using
whatever qpos the sliders are currently at, including the ball if present.
"""
import numpy as np
import mujoco
import mujoco.viewer

MODEL_XML_PATH = "models/scenes/ur5e_ball_scene.xml"


def print_current_pose(model, data):
    qpos = data.qpos.copy()
    ctrl = data.ctrl.copy()
    print("\n--- current qpos ---")
    print(" ".join(f"{v:.6f}" for v in qpos))
    print("--- current ctrl (paste into a <key ctrl=.../> if same as joint target) ---")
    print(" ".join(f"{v:.6f}" for v in ctrl))
    print(
        f'<key name="my_pose" qpos="{" ".join(f"{v:.6f}" for v in qpos)}" '
        f'ctrl="{" ".join(f"{v:.6f}" for v in ctrl)}"/>\n'
    )


def main():
    model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
    data = mujoco.MjData(model)

    # Start from a named keyframe if present, else default qpos.
    key_name = "home_with_ball"
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, key_name)
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
        print(f"Loaded keyframe '{key_name}'")
    else:
        print(f"Keyframe '{key_name}' not found, using default qpos")

    def key_callback(keycode):
        # 'P' key -> print current pose
        if keycode == ord("P"):
            print_current_pose(model, data)

    print("\nTip: drag the Control sliders (right panel) to pose the robot live.")
    print("Press 'P' in the viewer window to print the current qpos/ctrl as a <key> line.\n")

    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()


if __name__ == "__main__":
    main()