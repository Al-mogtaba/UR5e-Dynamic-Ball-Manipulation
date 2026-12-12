# Model notes

## Provenance and license

The bundled UR5e MJCF README identifies a simplified description by Universal Robots derived from the public ROS-Industrial `ur_e_description`; mesh conversion used Blender and `obj2mjcf`, followed by MJCF edits. The bundle carries BSD-3-Clause terms in `MuJoCo/models/robot/ur5e/LICENSE`. Retain that license, README, changelog, and attribution. This repository declares no overall license.

## Robot and frames

Six revolute joints: shoulder pan/lift, elbow, and three wrist joints. Nested links run from `base` through shoulder, upper arm, forearm, and wrist links. Mesh visuals are non-colliding; simplified capsules/cylinders provide collision geometry. `attachment_site` is on `wrist_3_link` at local position (0, 0.1, 0) and quaternion (-1, 1, 0, 0); MuJoCo normalizes quaternions when compiling. Units are metres and radians, gravity is along -Z, and robot base is at world origin.

## Paddle

`paddle_body.xml` defines `paddle_fixed_gripper` with no joint, included below `paddle_mount` on the wrist. The mount duplicates the attachment site's local pose. Declared mass sums to 0.18 kg: adapter 0.04, handle 0.035, core 0.045, each rubber face 0.03 kg. Blade core is a cylinder with radius 0.084 m and half-thickness 0.003 m; rubber faces are thin cylinders. Geometry is a model assumption, not verified hardware dimensions. Mounting is rigid with no compliance or sensing.

## Ball, table, and contacts

Ball radius 0.02 m, mass 0.0027 kg, free joint, diagonal inertia 7.2e-7 kg m². Initial position (-0.134, 0.492, 0.488) m. Table top half-size (1.37, 0.7625, 0.02) m, local center z=0.74 m; body at (1.5,0,0) m. A box support is included; no net is modeled.

Scene timestep 0.0005 s, `implicitfast`, gravity (0,0,-9.81), elliptic cone. Ball contact: `condim=6`, priority 1, friction (0.3, 0.002, 0.0001), `solref="0.004 0.3"`, `solimp="0.9 0.99 0.001"`. Table top has priority 0; paddle rubber faces priority 2 and `solref="0.005 0.2"`. Parameters are uncalibrated simulation proxies. XML comments describe historical stability trials; they were not rerun here.

## Limitations

The table/paddle are simplified rigid collision models. Self-collision and workspace accuracy are not verified. Upstream README requires MuJoCo 2.3.3 or later; requirements pin 4.1.0, compatibility is unverified. Solver iteration/tolerance settings are unspecified and remain MuJoCo defaults. Hardware masses, dimensions, restitution, and friction are **Not yet measured**.
