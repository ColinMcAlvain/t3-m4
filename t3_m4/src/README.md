# Ebon Hawk / Docking Hangar — environment revision 2

Target: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8), SDFormat 1.10, Ogre2. This is an original procedural reconstruction based on the supplied T3-M4 simulation assets, not extracted KOTOR game geometry or textures.

## Installation in your existing ROS workspace (recommended)

Extract the ZIP outside your workspace. Back up your existing `src/t3_m4_gazebo` package (or commit it to Git), then copy the included `t3_m4_gazebo` package into the workspace's `src` directory. If your repository nests the packages differently, replace the package at its existing location instead. The supplied package retains `config/bridge.yaml`, `CMakeLists.txt`, and the original unrelated worlds. No changes to `t3_m4_bringup`, robot description, controllers, localization, or SLAM are required.

Example, assuming workspace `~/ros2_ws` and this archive extracted to `~/Downloads/ebon_hawk_upgrade`:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
cp -a ~/Downloads/ebon_hawk_upgrade/t3_m4_gazebo/. src/t3_m4_gazebo/
colcon build --symlink-install --packages-select t3_m4_gazebo
source install/setup.bash
ros2 launch t3_m4_bringup simulation.launch.py world:=hangar_cutaway
```

The package install path must be under the active workspace. If building a fresh workspace from the complete snapshot rather than replacing an existing package, put all six `t3_m4_*` packages in `src/` and use `colcon build --symlink-install` without `--packages-select`. This assumes the dependencies of the original robot are installed.

## World variants

| World argument | Ship roof | Hangar ceiling | Intended use |
| --- | --- | --- | --- |
| `hangar_cutaway` | Removed | Removed (trusses retained) | Navigation development and visual debugging |
| `hangar` | Present | Removed (trusses retained) | Exterior and interior testing |
| `hangar_enclosed` | Present | Present | Fully roofed hangar; the main portal stays open |

```bash
ros2 launch t3_m4_bringup simulation.launch.py world:=hangar
ros2 launch t3_m4_bringup simulation.launch.py world:=hangar_enclosed
```

The original spawn defaults remain `(0, 0, 1.8)` for all three worlds, above the 1.50 m ship deck. For a boarding test from the apron, spawn outside the ship facing aft (-X):

```bash
ros2 launch t3_m4_bringup simulation.launch.py world:=hangar spawn_x:=25.0 spawn_y:=-10.925 spawn_z:=0.30 spawn_yaw:=3.141593
```

For an initial performance baseline, turn off RViz and the articulation GUI (the original launch still starts the robot and sensors):

```bash
ros2 launch t3_m4_bringup simulation.launch.py world:=hangar_cutaway rviz:=false gui:=false
```

## Gazebo only (no robot or ROS workspace build)

From the extracted archive's root directory:

```bash
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="$PWD/t3_m4_gazebo/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r "$PWD/t3_m4_gazebo/worlds/hangar.sdf"
```

All custom models and maps are local. No network downloads, Fuel assets, or extra runtime plugins are required for the environment. To validate on your installation:

```bash
for world in hangar_cutaway hangar hangar_enclosed; do
    gz sdf -k "$PWD/t3_m4_gazebo/worlds/$world.sdf"
done
```

## Changes and design decisions

- Exterior: off-white and oxide-red worn hull, custom layered faceted armor, asymmetric cockpit crown, raised twin drive cowls, radiator recesses, dorsal access hatches, turret detailing, sensor assembly, running lights, landing gear details, boarding-ramp indicators.
- Interior: retained full deck layout; added modular bulkhead panels, scuff plates, door lintels, furnishings, display surfaces, an astrogation display, communications readouts, holotable detailing, crew bunk textures, cargo case details, engineering banks and machinery. Windows and hologram-like displays are opaque visual approximations, not transparent glazing or volumetric holograms.
- Hangar: structural braces, service conduits, cargo container reinforcement, utility panels, fuel tank bands, portal markings, landing-pad markings, ceiling details, supplemental lighting, and seven prop placements outside the central boarding lane.
- Reusable model library: `hawk_service_cart`, `hawk_power_terminal`, `hawk_cargo_pallet`. All are static models with collision geometry for their main bodies; handles and other small decorative pieces are visual-only. Doorways remain fixed open, and the landed ship is static. Nothing changes the robot's ROS interfaces.
- Rendering: 117 material-batched UV-mapped Collada meshes, approximately 112k visual triangles in the seven distinct models, 114 procedural PNG maps (albedo, normal, and roughness), plus inherited and custom STL collision meshes. Colliders are largely retained or primitive; decorative details intentionally do not all have colliders. The GPU lidar can see visual detail that physics colliders omit.
- Coordinate convention: +X forward, +Y port, Z up. The deck is 1.50 m above the hangar floor. Hull planform approximately 42.1 m long and 37 m wide (excluding any protrusions). The boarding ramp is 9 m long horizontally and gains 1.5 m elevation, approximately 9.46 degrees. This retains the supplied simulation's scale for interior navigation rather than forcing the roughly 24 m lore exterior length onto the larger playable interior.

## Verification performed

`validation_report.txt` records offline XML checks, local URI resolution, Collada source arrays and triangle indices, STL binary sizes, PNG signatures, world names and required plugin declarations. `geometry_statistics.json` reports per-model mesh, collider and lighting counts. `deck_clearance_report.txt` records a 4 cm grid cross-section check at global Z=2.30 m using the physical ship collision shapes. In that simplified single-height test, a circular footprint of radius 0.40 m could reach the sampled points in all rooms and the top of the ramp from the existing spawn. Larger footprints had restricted sample access. This is not proof of whole-body navigation, articulation clearance, wheel traction, or passage over the ramp transition.

`previews/` contains CPU-rendered orthographic geometry previews using the exported geometry and basic material colors. These are not screenshots of Gazebo and do not display the actual Ogre2 textures, shadows, or PBR lighting.

Gazebo / ROS 2 runtime was not available in the authoring environment. The assets were not tested using `gz sdf -k`, Ogre2, a running robot, or physics. In particular, verify the Collada importer, texture path resolution, lighting with the roof installed, boarding-ramp transitions, and real-time factor on the target machine. Because assets use new PBR materials, visual appearance may need adjustment after the first runtime render.

## Editing

`editable_source/<model>/geometry.xml` contains the pre-batching visual primitives and their collision geometry. The `_family` attribute is build metadata, not standard SDF; these intermediate XML files are not meant for direct launch. Runtime-ready files are under `t3_m4_gazebo/models/`. Original collision meshes, original paint/roof meshes and added STL housings are included in the package. For direct SDF editing, use the runtime model files; individual decorative primitives have been combined into material meshes to reduce rendering entity overhead.

## Lore references consulted

- Ebon Hawk overview and layout: https://starwars.fandom.com/wiki/Ebon_Hawk
- KOTOR room descriptions: https://strategywiki.org/wiki/Star_Wars%3A_Knights_of_the_Old_Republic/Ebon_Hawk
- KOTOR II room arrangement: https://strategywiki.org/wiki/Star_Wars_Knights_of_the_Old_Republic_II%3A_The_Sith_Lords/Ebon_Hawk
- Freighter proportions and exterior paint: https://swrpggm.com/the-ebon-hawk/
- SDFormat material elements: https://sdformat.org/spec/1.10/link/

The overall layout and recognizable design features are grounded in those references and your original model. Exact panel locations, equipment, textures, and hangar architecture are original interpretations, not verified one-to-one game geometry. The hangar is a generic Old Republic-era maintenance bay, not an exact recreation of a named game location.
