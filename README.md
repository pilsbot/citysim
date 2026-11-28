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
| `worlds/simple_city_block.sdf` | `citysim_block` | A cropped block around the robot's spawn road (x −60…30, y −30…30), for perception and mapping: about 0.23 real-time factor with the robot's cameras on a laptop, where the full city reaches 0.18–0.20. |

Both step physics at 2 ms, as Classic citysim did. Street level is z = 5.01;
a point on a road: x −35, y −1.8 (road_x_3, right lane).

## Build and run

    colcon build --packages-up-to citysim
    source install/setup.bash
    ign gazebo $(ros2 pkg prefix citysim)/share/citysim/worlds/simple_city.sdf

The package's environment hook adds its models to `IGN_GAZEBO_RESOURCE_PATH`
and its systems (`lib/citysim`) to `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` (and the
`GZ_SIM_*` variables for Garden and later). The build generates
city_terrain's meshes from its heightmap (needs `python3-pil`) and builds the
worlds' systems against Fortress (`libignition-gazebo6-dev`). With CMake 4,
pass `--cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5` (Fortress's CMake
config files declare an old minimum).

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
- **Actors:** waypoints are world poses with the skin's hip height (Fortress
  composes an actor's `<pose>` with its waypoints), no trajectory lasts 0 s
  (stalls the render thread), and the skins carry the walking animation
  (Fortress crashes on a skin without one).
- **The 8 moving cars are parked** at their start poses: Fortress actors
  cannot carry a model. A waypoint mover is
  [pilsbot_simulation#11](https://github.com/pilsbot/pilsbot_simulation/issues/11).
- **Plugins:** Joy is gone (the robot uses ROS `joy`), KeyboardGUI is the
  KeyPublisher. TrafficLights is a world system now instead of a GUI plugin
  ([#8](https://github.com/pilsbot/pilsbot_simulation/issues/8)), with the
  same `<key>` config; it also works headless. Bloom
  ([#9](https://github.com/pilsbot/pilsbot_simulation/issues/9)) is being
  ported; LensFlare waits for Harmonic, which ships one
  ([#10](https://github.com/pilsbot/pilsbot_simulation/issues/10)). Their
  Classic sources in `plugins/` and `media/` are not built.
- **No sky and no clouds** (a plain grey background).

Known leftovers in the log: some Fuel models look for textures of other models
(`model://suv/...`, `model://hatchback/...`, house normal maps) or by relative
names first; the wheels of a few cars stay untextured.

## Tests

    colcon test --packages-select citysim
    colcon test-result --verbose

- `test_world_config`: the worlds' SDF without Gazebo (physics step, shadows,
  GUI, nothing of Classic left, every URI from Fuel or this package, static
  scenery, actors, Classic's traffic light keys) and the environment hook's
  system plugin path.
- `test_world_load` (label `gazebo`, a few minutes): each world runs headless
  with a camera sensor; the test checks that sim time advances, the camera
  publishes, every model is in the running world, a box dropped at the
  robot's spawn point rests on the street (5.01 m), and the log has no SDF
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
