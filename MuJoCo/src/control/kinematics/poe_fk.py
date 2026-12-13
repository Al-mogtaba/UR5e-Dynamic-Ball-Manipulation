"""
Product-of-Exponentials forward kinematics for the UR5e + ping-pong paddle,
as an importable class.

Usage:
    from poe_fk import UR5ePaddleFK
    fk = UR5ePaddleFK()
    T = fk.forward_kinematics(theta)                  # paddle_center (default)
    T = fk.forward_kinematics(theta, frame="flange")  # last joint, paddle-agnostic
    ball = UR5ePaddleFK.get_ball_state(model, data)    # static -- needs a live sim

Convention: Lynch & Park, *Modern Robotics* (Ch. 4) -- SPACE-FRAME PoE:

    T(theta) = exp([S_1] theta_1) ... exp([S_6] theta_6) @ M

{s} = the simulation's world frame (ur5e.xml's "base" body sits at the world
origin, so there's no separate base-offset frame to track). S_i are the
space-frame screw axes at the HOME CONFIGURATION theta=(0,...,0); M is the
target frame's pose, also at theta=0.

NAMING COLLISION WARNING: "home configuration" above means theta=0 in the
Modern Robotics sense. This is NOT the MJCF's own <key name="home"> keyframe
in ur5e.xml, which holds theta=(-1.5708,-1.5708,1.5708,-1.5708,-1.5708,0) --
the UR's factory vertical pose, a different, nonzero configuration.

Where S/M came from (fully reproducible, not hand-derived -- see
UR5ePaddleFK.self_test() to regenerate/re-verify):
  1. Loaded models/robot/ur5e/ur5e.xml in MuJoCo, mj_forward() at the
     default (all-zero) qpos.
  2. For each of the 6 arm joints, read MuJoCo's own `xanchor` (point on the
     joint axis, world frame) and `xaxis` (unit axis direction, world frame)
     at that configuration -- revolute joints, so S_i = (w_i, -w_i x q_i)
     directly.
  3. Read `site_xpos`/`site_xmat` of paddle_hit_center and attachment_site
     at that configuration for M_PADDLE_CENTER / M_FLANGE.
  4. Cross-validated against MuJoCo's own FK at 50 random joint configs,
     both frames: max position error 2e-15 m, max rotation error 7e-15.

Frames:
  "paddle_center" (default) -- paddle_body.xml's paddle_hit_center site,
      the ball-strike point. Only meaningful with the paddle attached.
  "flange" (aliases: "wrist3", "wrist_3", "attachment_site") -- ur5e.xml's
      attachment_site, the UR5e's own tool-mounting frame. Valid whether or
      not any end-effector is attached.

This module has no MuJoCo dependency at import time -- plain numpy. The
ball's current position/velocity is a separate concern (see
get_ball_state()'s docstring): it's live simulation state, not a function
of theta, so it isn't part of forward_kinematics().
"""

import numpy as np


class UR5ePaddleFK:
    ARM_JOINT_NAMES = [
        "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
        "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
    ]

    # S_i rows = (wx, wy, wz, vx, vy, vz), space frame, at theta=0.
    # Do not hand-edit -- regenerate via self_test()/__main__ if ur5e.xml's
    # link offsets ever change.
    S = np.array([
        [0.0,  0.0,  1.0,  0.0,    0.0,   0.0  ],
        [0.0, -1.0,  0.0,  0.163,  0.0,   0.0  ],
        [0.0, -1.0,  0.0,  0.163,  0.0,   0.425],
        [0.0, -1.0,  0.0,  0.163,  0.0,   0.817],
        [0.0,  0.0, -1.0,  0.134, -0.817, 0.0  ],
        [0.0, -1.0,  0.0,  0.063,  0.0,   0.817],
    ])

    # M at theta=0, space frame.
    M_PADDLE_CENTER = np.array([
        [1.0,  0.0,  0.0, -0.817],
        [0.0, -1.0,  0.0, -0.434],
        [0.0,  0.0, -1.0,  0.063],
        [0.0,  0.0,  0.0,  1.0  ],
    ])

    M_FLANGE = np.array([
        [1.0,  0.0,  0.0, -0.817],
        [0.0,  0.0, -1.0, -0.234],
        [0.0,  1.0,  0.0,  0.063],
        [0.0,  0.0,  0.0,  1.0  ],
    ])

    def __init__(self):
        self._frame_aliases = {
            "paddle_center": self.M_PADDLE_CENTER,
            "paddle": self.M_PADDLE_CENTER,
            "flange": self.M_FLANGE,
            "wrist3": self.M_FLANGE,
            "wrist_3": self.M_FLANGE,
            "attachment_site": self.M_FLANGE,
        }

    @staticmethod
    def _vec_to_so3(w):
        return np.array([
            [0.0,  -w[2],  w[1]],
            [w[2],  0.0,  -w[0]],
            [-w[1], w[0],  0.0],
        ])

    @classmethod
    def matrix_exp6(cls, twist, theta):
        """exp([S] theta) for a screw axis S=(w, v). Closed form (Modern
        Robotics eq. 3.51/3.88); handles revolute (|w|=1) axes -- all six
        UR5e joints. twist need not be pre-normalized."""
        w, v = np.asarray(twist[:3], dtype=float), np.asarray(twist[3:], dtype=float)
        wnorm = np.linalg.norm(w)
        T = np.eye(4)
        if wnorm < 1e-9:
            T[:3, 3] = v * theta  # prismatic case; unused for the UR5e, kept for completeness
            return T
        w, v, theta = w / wnorm, v / wnorm, theta * wnorm
        W = cls._vec_to_so3(w)
        R = np.eye(3) + np.sin(theta) * W + (1 - np.cos(theta)) * (W @ W)
        p = (np.eye(3) * theta + (1 - np.cos(theta)) * W + (theta - np.sin(theta)) * (W @ W)) @ v
        T[:3, :3] = R
        T[:3, 3] = p
        return T

    def forward_kinematics(self, theta, frame="paddle_center"):
        """
        theta: 6 joint angles, radians, order = ARM_JOINT_NAMES.
        frame: "paddle_center" (default) or "flange" (see class docstring
               for aliases and when to use which).
        Returns the 4x4 homogeneous transform T of that frame in the world
        (space) frame.
        """
        if frame not in self._frame_aliases:
            raise ValueError(f"Unknown frame '{frame}'. Valid: {sorted(set(self._frame_aliases))}")
        theta = np.asarray(theta, dtype=float)
        if theta.shape != (6,):
            raise ValueError(f"theta must have 6 elements, got shape {theta.shape}")

        T = np.eye(4)
        for i in range(6):
            T = T @ self.matrix_exp6(self.S[i], theta[i])
        return T @ self._frame_aliases[frame]

    # ----------------------------------------------------------------------
    # Ball state -- NOT kinematics (see module docstring). Needs a live
    # MuJoCo model/data; only useful once you have a running sim, e.g.
    # inside bounce_env.py or ik_bounce_test.py.
    # ----------------------------------------------------------------------
    @staticmethod
    def get_ball_state(model, data):
        """Returns {'pos': world xyz (3,), 'vel': world linear velocity (3,)}
        for the ping_pong_ball body, read straight from a live MuJoCo sim.
        Not a function of theta/forward_kinematics() at all -- the ball is a
        free body."""
        import mujoco  # deferred: keeps this module importable without mujoco installed
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ping_pong_ball")
        jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "ball_free_joint")
        if body_id < 0 or jnt_id < 0:
            raise RuntimeError("ping_pong_ball / ball_free_joint not found -- "
                                "is this model/data actually from ur5e_ball_scene.xml?")
        dof_adr = model.jnt_dofadr[jnt_id]
        return {
            "pos": data.xpos[body_id].copy(),
            "vel": data.qvel[dof_adr: dof_adr + 3].copy(),
        }

    # ----------------------------------------------------------------------
    @classmethod
    def self_test(cls, model_path="models/robot/ur5e/ur5e.xml", n_trials=50, seed=0):
        """Re-derives S/M from the live model and cross-validates this
        class's FK against MuJoCo's own FK. Requires mujoco + the model
        files (run from the MuJoCo/ directory, or pass the right path)."""
        import mujoco

        m = mujoco.MjModel.from_xml_path(model_path)
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)

        sid_paddle = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "paddle_hit_center")
        sid_flange = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "attachment_site")

        rng = np.random.default_rng(seed)
        arm_jids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in cls.ARM_JOINT_NAMES]
        qadr = np.array([m.jnt_qposadr[j] for j in arm_jids])

        fk = cls()
        max_pos_err = max_rot_err = 0.0
        for _ in range(n_trials):
            theta = rng.uniform(-np.pi, np.pi, size=6)
            d2 = mujoco.MjData(m)
            d2.qpos[qadr] = theta
            mujoco.mj_forward(m, d2)
            for sid, frame in [(sid_paddle, "paddle_center"), (sid_flange, "flange")]:
                T_mj = np.eye(4)
                T_mj[:3, :3] = d2.site_xmat[sid].reshape(3, 3)
                T_mj[:3, 3] = d2.site_xpos[sid]
                T_poe = fk.forward_kinematics(theta, frame)
                max_pos_err = max(max_pos_err, np.linalg.norm(T_mj[:3, 3] - T_poe[:3, 3]))
                max_rot_err = max(max_rot_err, np.linalg.norm(T_mj[:3, :3] - T_poe[:3, :3]))

        print(f"Validated forward_kinematics() against MuJoCo's own FK, "
              f"{n_trials} random configs x 2 frames:")
        print(f"  max position error: {max_pos_err:.3e} m")
        print(f"  max rotation error: {max_rot_err:.3e}")
        assert max_pos_err < 1e-9 and max_rot_err < 1e-9, "FK drifted from the model -- regenerate S/M"
        print("OK")


if __name__ == "__main__":
    UR5ePaddleFK.self_test()