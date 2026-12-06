# T3-M4 physical description — initial simulation baseline

Target: ROS 2 Jazzy / Gazebo Harmonic. Replace the existing `t3_m4_description/urdf/` files with the six Xacro files in this archive. Existing meshes remain in place. No additional mesh assets are required. `common.xacro` and the top-level Xacro are unchanged.

## Collision geometry

- All 30 physical links have collision and inertial definitions; all 29 original joints, visual mesh references, transforms, material definitions and limits are preserved.
- 79 primitive collision shapes: compound boxes for the body and foot housings, oriented boxes for the arms, cylindrical shoulder and neck approximations, layered head cylinders and separate eye/antenna/tool shapes. Each wheel has a centered 0.04 m radius, 0.04 m wide cylinder aligned with the existing Y-axis joint.
- Mesh coordinates were converted from millimeters to meters and transformed with each existing visual origin before fitting shapes.
- At the all-zero joint configuration, the 12 wheel collision bottoms are at Z = -0.2798 m relative to base_link; the lowest non-wheel collision is at -0.2700 m. Nominal clearance is 9.8 mm. This is a geometric check, not a dynamic stability test.
- Compound shapes approximate exterior envelopes, not every recess, pivot, or opening. Some shapes fill internal voids or overlap around joints. Self-collision is not enabled or validated; inspect and refine clearances before enabling it or relying on motion planning through narrow gaps.

## Mass and inertia

- Estimated total mass: 76.82 kg. These are provisional simulated masses, not measured hardware specifications.
- Effective density assumptions (kg/m³): shell 500; dark 650; rubber 1050; colored eye materials 350. These are illustrative bulk densities for the supplied geometry, not measured material densities or verified infill fractions.
- Each mesh contributes mass, center of mass and its full inertia tensor. The transformed part tensors are combined about the link center of mass using the parallel-axis theorem. The inertia axes are aligned with the link frame (RPY = 0).
- Five non-watertight part instances use their convex hull for mass/inertia integration: probe_front.stl, left_shoulder.stl, right_shoulder.stl, neck_swivel.stl and head_middle.stl. This can overestimate enclosed material or fill cavities. Independently integrated overlapping parts may also double-count material. Actual motors, battery, electronics, fasteners and material distribution were not supplied and are not separately modeled.
- `physics_properties.json` records per-link masses, center of mass, inertia matrices and fallback meshes.

## Validation performed

- All edited XML files parse; source visuals and joint definitions were verified unchanged.
- All physical links have exactly one inertia macro call and at least one collision macro call. The link/joint tree has 30 links and 29 joints.
- All serialized inertia matrices are symmetric, positive definite and satisfy the principal moment triangle inequalities. All primitive dimensions and masses are positive.
- The native ROS 2 Xacro processor, URDF parser and Gazebo are not installed in the editing environment. Runtime behavior, URDF-to-SDF conversion, self-collision, and stable contact dynamics have not been tested.

## Local validation

From the description package's `urdf` directory, with ROS 2 Jazzy sourced:

```bash
xacro t3_m4.urdf.xacro > /tmp/t3_m4.urdf
check_urdf /tmp/t3_m4.urdf
```

Use `check_urdf` if installed. Next inspect collision geometry in RViz and spawn the robot into Gazebo paused. The neutral-pose base height is approximately 0.280 m above the floor; a slightly greater initial height provides clearance. Existing effort limits (1.0) were retained; the leg joints are not yet actively supported by controllers. Do not interpret collapse under gravity as proof of incorrect inertia or collision geometry. Actuator limits, control, joint damping, friction and contact tuning are separate future work.
