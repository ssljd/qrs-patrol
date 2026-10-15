# ANYmal C model provenance

- Upstream repository: `https://github.com/leggedrobotics/legged_gym.git`
- Upstream revision: `8fa29acc6fd1910c3d9659eef6310bdd301cde0a`
- Source path: `resources/robots/anymal_c/`
- Robot asset copyright: Copyright 2020 ANYbotics AG
- Robot asset license: BSD-3-Clause; see `ANYmal_c_license.txt`

The URDF mesh references are rewritten from relative paths to
`package://qrs_patrol_description/models/anymal_c/meshes/` so Gazebo and RViz
resolve the vendored files independently of the process working directory.
The twelve internal drive links gain a `_DRIVE` suffix because the upstream
Isaac Gym URDF gives each drive link and actuated joint the same name; Gazebo's
URDF-to-SDF conversion requires unique frame names. Actuated joint names,
geometry, textures, masses and inertias remain unchanged. The upstream URDF
omits lower and upper position bounds on its twelve revolute joints because
Isaac Gym supplies those bounds separately; the vendored Gazebo copy adds the
explicit conservative range `[-2.7, 2.7] rad` so URDF-to-SDF does not convert
every actuator into a zero-travel joint. QRS-specific ROS
aliases, sensors and transmissions live in
`urdf/qrs_anymal_c.urdf.xacro` rather than in the upstream asset.

The upstream camera and LiDAR meshes remain visible. The simulated QRS payload
frames are separate fixed children of `base_link`, preserving the previously
validated forward optical and zero-angle LiDAR directions instead of inheriting
the upstream robot's model-specific sensor rotations.
