# citysim

A city for Gazebo Fortress (ignition-gazebo 6): streets, sidewalks, houses and
shops, trees, parked cars, stop lights, walking people and an ocean around it.
Pilsbot's simulation uses it as `world:=citysim` (pilsbot_simulation).

It started as Open Robotics' citysim for Gazebo Classic (Apache-2.0, see
LICENSE) and was ported to Fortress for pilsbot
([pilsbot_simulation#7](https://github.com/pilsbot/pilsbot_simulation/issues/7),
after the spike in
[pilsbot_simulation#4](https://github.com/pilsbot/pilsbot_simulation/issues/4)).

## Worlds

| World file | World name | What |
|---|---|---|
| `worlds/simple_city.sdf` | `citysim` | The full city, 638 models. Sun without shadows. |
| `worlds/simple_city_block.sdf` | `citysim_block` | A cropped block around the robot's spawn road (x −60…30, y −30…30), for perception and mapping: about 0.23 real-time factor with the robot's cameras on a laptop, where the full city reaches 0.18–0.20. No moving cars. |

Both step physics at 4 ms (Classic citysim: 2 ms; see the Fortress port's
note on physics speed). Street level is z = 5.01;
a point on a road: x −35, y −1.8 (road_x_3, right lane).

**Location:** both worlds are at Bremen Marktplatz, the sim's site origin
([pilsbot_simulation#20](https://github.com/pilsbot/pilsbot_simulation/issues/20)):
`<spherical_coordinates>` WGS84, latitude 53.0758, longitude 8.8072,
elevation 0, world frame ENU with heading 0, so x points east and y north,
as the robot's `map`. They load Fortress's NavSat and IMU systems, which the
robot's `navsat` and `imu` sensors need; the sensors themselves are in the
robot's description. A NavSat sensor reports the origin's latitude and
longitude plus its world position east and north (local tangent plane); its
altitude is the elevation plus z (street level: 5.01 m). The two systems cost
the block world with the robot's cameras about 2 % of its real-time factor
(0.198 to 0.194, measured in the spike pilsbot_simulation#19).

## Build and run

    colcon build --packages-up-to citysim
    source install/setup.bash
    ign gazebo $(ros2 pkg prefix citysim)/share/citysim/worlds/simple_city.sdf

The package's environment hook adds its models to `IGN_GAZEBO_RESOURCE_PATH`,
its systems (`lib/citysim`) to `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` and its GUI
plugin to `IGN_GUI_PLUGIN_PATH` (and the `GZ_SIM_*`/`GZ_GUI_*` variables for
Garden and later). The build generates city_terrain's meshes from its
heightmap (needs `python3-pil`) and builds the worlds' systems and GUI plugin
against Fortress (`libignition-gazebo6-dev`, `libignition-rendering6-dev`
with its OGRE-Next, `libignition-gui6-dev`, Qt 5). It also builds with CMake 4:
the CMakeLists sets `CMAKE_POLICY_VERSION_MINIMUM` for Fortress's old jsoncpp
config.

**First launch:** the 54 external models (buildings, trees, cars, street
furniture) are OpenRobotics models on [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics),
referenced by URI and downloaded to `~/.ignition/fuel` on first use: about
110 MB, two minutes. Later launches load from that cache (about 20 s for the
full city). Nothing of them is copied into this repository.

**Keyboard:** the GUI has the KeyPublisher plugin: key presses go to the gz
topic `/keyboard/keypress` (Qt key codes). The robot itself is driven through
ROS `joy`, as on the real robot.

**Traffic lights:** in the GUI, a key switches a group of stop lights, as in
Classic citysim. Q/A, W/S, E/D and R/F each flip a group between red and
green (the block world has the stop lights of Q/A and W/S). The keys and colours are the world's `citysim::TrafficLights`
system config:

    <plugin filename="citysim-traffic-lights-system" name="citysim::TrafficLights">
      <key value="113" model="stop_light_post_475" color="red" />
      ...
    </plugin>

`value` is the key: ASCII as in Classic (q = 113), or the KeyPublisher's Qt
key code (Q = 81); a lower-case letter matches its upper case. `color` (red,
yellow, green) lights on both lights of the stop light post `model`, the
other two colours go dark. Without the GUI:

    ign topic -t /keyboard/keypress -m ignition.msgs.Int32 -p 'data: 81'

**Bloom:** every camera's image gets Classic citysim's bloom: bright parts
of the image glow into their surroundings. The sensor cameras (the robot's
RGB and mono cameras; not depth, thermal, segmentation or lidar) get it from
the world's `citysim::Bloom` system, the GUI's 3D view from the `CitysimBloom`
GUI plugin in the world's `<gui>`. Both take Classic's weights:

    <plugin filename="citysim-bloom-system" name="citysim::Bloom">
      <original_image_weight>1.0</original_image_weight>
      <blur_weight>0.2</blur_weight>
    </plugin>

The result is `image * original_image_weight + blurred bright pass *
blur_weight`; a higher `blur_weight` glows more. For images without bloom
(perception tests that want the plain render), remove the system from the
world (and `CitysimBloom` from `<gui>` for the 3D view). It costs the cameras
next to nothing: the block world with one 1280x720 camera at 30 Hz ran at a
real-time factor of 0.713 with it and 0.727 without, on an Intel HD 520.

How it works: Fortress's ign-rendering 6 has no bloom pass, so
`src/BloomPass.cc` is one, an ogre2 render pass (an OGRE-Next compositor
node, chained between a camera's scene pass and its final pass, as
ign-rendering's own Gaussian noise pass). It runs Classic's chain at 5 % of
the image size: bright pass, vertical and horizontal Gaussian blur, blend
(Classic's GLSL programs, ported to GLSL 3.30 in `src/BloomShaders.hh`). Two
things differ from Classic: ogre2 cameras render into sRGB textures, so the
programs convert to and from the sRGB-encoded values that Classic's threshold
and weights act on; and the bright pass samples the image bilinearly
(Classic: unfiltered), so that small bright spots do not flicker.
Mono (L8) cameras get the same bloom as RGB ones, but their images are
darker: ign-rendering 6 renders every camera in sRGB colour and makes the
L8 image by decoding it to linear, the halo included.

Two Fortress details that the system handles, for whoever touches it:

- It looks for new cameras at the start of every rendered frame through an
  OGRE frame listener. The Sensors system's `PreRender` event would be the
  obvious hook, but while anything is connected to it, the Sensors system
  updates the scene at every physics step: that cost the block world 40 % of
  its real-time factor. The event is used once, to set up the listener in the
  render thread.
- ign-rendering loads its ogre2 engine from its engine plugin directory, a
  second file of `libignition-rendering6-ogre2.so.6`. The plugins link that
  library (the pass is an `Ogre2RenderPass`), and their run path points at the
  engine plugin directory, so that a process has one copy of it, not two with
  two render engines.

**Moving cars:** the full city's 8 moving cars drive from one end of their
road to the other and start again, as in Classic citysim. Each is a static
car model with the `citysim::WaypointMover` model system in its `<include>`:

    <plugin filename="citysim-waypoint-mover-system" name="citysim::WaypointMover">
      <loop>true</loop>  <!-- the default; false: stop at the last waypoint -->
      <collision_update_rate>10</collision_update_rate>  <!-- the default -->
      <waypoint><time>0</time><pose>-43.15 -90.0 5.01 0 0 1.5708</pose></waypoint>
      <waypoint><time>47</time><pose>-43.15 100.0 5.01 0 0 1.5708</pose></waypoint>
    </plugin>

A waypoint is a sim time in seconds and the model's world pose then (the
trajectories are Classic's, with the car's quarter turn that Classic's
actors added). In between, the position is linear and the rotation a slerp;
after the last waypoint the car jumps back to the first. Kinematic, no
forces, the car stays static:

- What cameras and the GUI see moves at every step: the system sets the
  model's pose.
- Its collisions follow `collision_update_rate` times per second of sim
  time, through the model's `WorldPoseCmd` (as `set_pose` does), which the
  Physics system applies; in between they lag up to one period's travel
  behind a car, at 10 Hz 0.87 m for the fastest (car_628, 8.7 m/s).
  Moving a static model through the Physics system is what costs: at every
  2 ms step, the 8 cars took the full city (server only) from a real-time
  factor of 0.27 to 0.18; at 10 Hz it is 0.266.
- A box dropped onto a car lands on its roof where the car is. What stands
  in a car's way is not pushed aside, though: the car has no velocity, only
  a new pose, and passes through it (tried with a box on the ground in a
  car's path: it did not move).

**On Harmonic:** Harmonic (gz-rendering 8) has no bloom pass either. The
port carries over with the renames (`ignition::` to `gz::`, `ign-rendering6`
to `gz-rendering8`, `IGN_GUI_PLUGIN_PATH` to `GZ_GUI_PLUGIN_PATH`); the
render pass and compositor API stay. Check whether gz-sim 8's Sensors system
still forces scene updates for `PreRender` subscribers. Harmonic does ship a
lens flare (gz-rendering's `LensFlarePass`, the `gz-sim-lens-flare-system`),
which replaces Classic citysim's LensFlare plugin there
([#10](https://github.com/pilsbot/pilsbot_simulation/issues/10)).

## Differences from Classic citysim

The worlds' `.sdf` files are the source now. They were converted once from
the generated Classic `simple_city.world` by `tools/classic_to_fortress.py`
(in the git history, with every workaround commented); the Ruby template
`simple_city.world.erb` and the Classic worlds are gone.

- **Roads** are flat grey boxes (Fortress does not render `<road>`); no
  collision, as in Classic.
- **Materials:** ogre2 ignores OGRE material scripts. Sidewalks and roads have
  plain colours, the asphalt planes a PBR texture from Fuel, the ocean a plain
  blue. Fuel models that colour their mesh with a script (houses 1–3, fast
  food, gas station, dumpster, stop sign, RoboCup field) rendered black and
  come through wrapper models in `models/` that use the same Fuel mesh with
  its texture as a PBR albedo map.
- **Terrain:** the heightmap visual rendered black in sensor cameras; it is a
  mesh of the same heightmap now (`tools/heightmap_to_mesh.py`, generated at
  build time). The collision is the plane at street level, as before.
- **All scenery is static.** Resting dynamic meshes (cones, boxes, dumpsters)
  cost the physics most of its step.
- **Wrapper models** for Fuel models that Fortress cannot load as they are:
  `stop_light` and the jersey barriers and blue cylinder are `model://`
  dependencies of other Fuel models, which the Fuel client does not
  download; the power plant's collision mesh crashes DART (visual only); the
  jersey barriers' and the blue cylinder's own mesh URIs do not resolve; the
  RoboCup field collides as a `<plane>`, which DART makes infinite: it lifted
  the whole city's ground 6 cm above the streets (now a 30 m x 20 m slab).
  Fortress logs `Unable to find file with URI [... DRC Practice:// ...]` once
  for each of these three meshes; they load and render.
- **Physics speed with hundreds of static models:** the trees and poles
  alone are ~340 of them, and DART checks every collision object on every
  step. The Fuel pine and oak trees collide with their whole visual mesh,
  foliage included; the wrapper models `pine_tree` and `oak_tree` have the
  same visuals and a cylinder around the trunk as collision. Empty
  `simple_city`, 2 ms step, real-time factor (mean of 3 runs, 8-core
  desktop):

  | collision detector | Fuel trees | trunk cylinders |
  |---|---|---|
  | ode (DART's default) | 0.58 | 0.67 |
  | bullet | 0.84 | 0.92 |

  With ode, it reaches 0.95 without the trees and 0.98 without the physics
  system (single runs).

  **Both worlds keep DART's default collision detector (ODE's)**, although
  Bullet's is faster in the empty city: with Bullet's, the robot's wheel
  cylinders slip on the ground plane
  ([#24](https://github.com/pilsbot/pilsbot_simulation/issues/24)). 20 m
  driven by odometry at 1 m/s, the robot actually drove 28-42 % less at
  4 ms, 26 % less at 3 ms, 8-22 % less at 2 ms, and its odometry yaw drifted
  against the truth; with ode, within 0.01 % and 0.2 deg on a 206 deg turn.
  With the robot driving at 4 ms, the detector is a small part of the step:
  ode costs nothing in `simple_city_block` and 5-10 % of the real-time
  factor in `simple_city` with the robot's cameras (shared 4-core laptop:
  0.30-0.33 against 0.34). Fortress's dartsim reads no other contact setting
  from `<physics>` than the detector and the solver type (dantzig, pgs; pgs
  does not stop the slip).

  **The step is 4 ms**, twice Classic's. Most of a step's cost does not
  depend on its length, and much of it is not physics: Fortress's
  `SimulationRunner::ProcessRecreateEntitiesRemove` scans every entity at
  every step (about 1 ms in the full city), and the Physics system's pose
  update for a moving model scans by entity too. So a moving robot costs
  more the more entities the world has: in the full city about 1.7 ms per
  step, on a flat world 0.2 ms. pilsbot's `sim.launch.py world:=citysim`
  (robot, controllers, no cameras) ran at RTF 0.58 with a 2 ms step and at
  real time with 4 ms; with its cameras, 0.43 and 0.63. These four numbers
  were measured with Bullet's collision detector, which the worlds no longer
  use; for the cost of the shipped detector see the paragraph above.
- **Actors:** waypoints are world poses with the skin's hip height (Fortress
  composes an actor's `<pose>` with its waypoints), no trajectory lasts 0 s
  (stalls the render thread), and the skins carry the walking animation
  (Fortress crashes on a skin without one).
- **The 8 moving cars are static models** moved by a system along their
  Classic trajectories (see above): Fortress actors cannot carry a model
  ([#11](https://github.com/pilsbot/pilsbot_simulation/issues/11)). Their
  motion is Classic's; with more than two waypoints Classic's actors
  followed a spline, the system is piecewise linear.
- **Plugins:** Joy is gone (the robot uses ROS `joy`), KeyboardGUI is the
  KeyPublisher. TrafficLights is a world system now instead of a GUI plugin
  ([#8](https://github.com/pilsbot/pilsbot_simulation/issues/8)), with the
  same `<key>` config; it also works headless. Bloom is a world system plus
  a GUI plugin instead of a visual plugin on the `shaderbox` model
  ([#9](https://github.com/pilsbot/pilsbot_simulation/issues/9), see above).
  LensFlare waits for Harmonic, which ships one
  ([#10](https://github.com/pilsbot/pilsbot_simulation/issues/10)); its
  Classic source in `plugins/` is not built.
- **No sky and no clouds** (a plain grey background).

Some Fuel models borrow textures of other models: the Bus, the Fire truck and
the Hatchback look for `model://suv/...` and `model://hatchback/...`, which no
Fuel download provides. `models/suv` and `models/hatchback` hold just these
textures (from the Fuel models SUV and Hatchback, CC0), so the cars' wheels
are textured. Known leftovers in the log: Fuel meshes look for their textures
by bare name first, then find them next to the mesh.

## Tests

    colcon test --packages-select citysim
    colcon test-result --verbose

- `test_world_config`: the worlds' SDF without Gazebo (physics step,
  collision detector, shadows, GUI, nothing of Classic left, every URI from
  Fuel or this package, static scenery, actors, Classic's traffic light keys,
  Bloom with Classic's weights for the sensors and the GUI, the moving cars'
  Classic trajectories, the Bremen origin in ENU, the NavSat and IMU systems)
  and the environment hook's system and GUI plugin paths; also the ENU to
  latitude and longitude conversion that `test_world_load` checks the NavSat
  fixes with.
- `test_world_load` (label `gazebo`, a few minutes): each world runs headless
  with a camera sensor; the test checks that sim time advances, the camera
  publishes, every model is in the running world, a box dropped at the
  robot's spawn point rests on the street (5.01 m), a NavSat sensor on the
  box reports the Bremen origin plus the box's offset east and north (within
  5e-8°, about 6 mm) and its IMU measures gravity, and the log has no SDF
  error or unresolved model or mesh. Fortress exits 0 on SDF errors, and some
  failures only show once a camera renders, so the exit code is not enough.
  Two render checks: the terrain is lit, and every model of this package
  renders and is not black. Skipped, with a message, when Fuel models are
  missing from the cache and Fuel is unreachable; also skipped without `ign`
  or with `PILSBOT_SKIP_GAZEBO_TESTS=1`. `--ctest-args -LE gazebo` leaves it
  out.
- `test_traffic_lights` (label `gazebo`, about 30 s): two stop light posts in
  front of cameras; `ign topic` presses Q (Qt code) and a (ASCII), and the
  cameras must show the configured colour lit on both lights of each post.
  Skipped like `test_world_load`.
- `test_bloom` (label `gazebo`, about a minute): a camera looks at a bright
  and a dim box in front of a black wall, with and without `citysim::Bloom`:
  with it, the wall next to the bright box gets a halo, everything far from
  it (the dim box too) stays as it was, a higher `blur_weight` glows more, and
  a camera spawned while the world runs gets the same halo. The GUI plugin
  gets a load check in an offscreen `ign gui` (needs `DISPLAY`). Skipped like
  `test_world_load`.
- `test_waypoint_mover` (label `gazebo`, about 15 s, no Fuel): box cars with
  `citysim::WaypointMover` in their `<include>`. Every pose on the world's
  `pose/info` is the trajectory's pose at its sim time: a looping car with a
  turn starts again after its last waypoint, one without loop stops there.
  The collision moves with the car: a box on its roof falls once it leaves,
  a box dropped on it at its last waypoint lands on its roof. Bad waypoints
  (times going back, a waypoint without `<time>` or `<pose>`) are reported
  and the car stays. Skipped like `test_world_load`.
