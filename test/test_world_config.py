# Static checks of the citysim worlds' SDF (no Gazebo needed).
#
# They pin the decisions of the Fortress port (pilsbot/pilsbot_simulation#7)
# that a load test cannot see: the physics step, the full city's sun without
# shadows, the GUI config and that nothing of Gazebo Classic is left. And the
# TrafficLights system's config (pilsbot/pilsbot_simulation#8): the Classic
# key mapping, and the environment hook that puts the system on the plugin path.
# Bloom (pilsbot/pilsbot_simulation#9): on in both worlds, for the sensor
# cameras (a system) and the GUI's camera (a GUI plugin), with Classic's
# weights; the hook puts the GUI plugin on the GUI's plugin path.
# The moving cars (pilsbot/pilsbot_simulation#11): the WaypointMover system on
# each of Classic's 8 car actors, with its trajectory.
# Localisation (pilsbot/pilsbot_simulation#20): both worlds at the Bremen
# origin, with the NavSat and IMU systems for the robot's GNSS and IMU.
# And the ENU to WGS84 conversion that test_world_load checks the NavSat
# fixes with, here so that it runs without Gazebo.
# The collision detector (pilsbot/pilsbot_simulation#24): DART's default,
# because the robot's wheels slip with Bullet's.
import math
import os
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest


def installed_share():
    # What ships: the installed worlds and models, the generated terrain mesh
    # among them. CMake passes the install prefix; a sourced workspace works too.
    return Path(os.environ.get('CITYSIM_SHARE') or get_package_share_directory('citysim'))


PKG = installed_share()
WORLDS = {'citysim': PKG / 'worlds' / 'simple_city.sdf',
          'citysim_block': PKG / 'worlds' / 'simple_city_block.sdf'}
MODELS = PKG / 'models'
FUEL = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/'
# The Gazebo systems this package builds, by library name (lib<name>.so).
TRAFFIC_LIGHTS = 'citysim-traffic-lights-system'
BLOOM = 'citysim-bloom-system'
OWN_SYSTEMS = {TRAFFIC_LIGHTS, BLOOM}
# The model systems, in a model's <include>.
WAYPOINT_MOVER = 'citysim-waypoint-mover-system'
OWN_MODEL_SYSTEMS = {WAYPOINT_MOVER}
# The GUI plugins this package builds, by library name.
BLOOM_GUI = 'CitysimBloom'
OWN_GUI_PLUGINS = {BLOOM_GUI}


# The sim worlds' site origin (pilsbot/pilsbot_vscode_ws#41): Bremen
# Marktplatz, WGS84. The world frame is ENU there (x east, y north, heading
# 0), as `map` of the robot's localisation.
BREMEN_MARKTPLATZ = {'latitude_deg': 53.0758, 'longitude_deg': 8.8072, 'elevation': 0.0}
# The Fortress systems that the robot's sensors need, by library name.
NAVSAT = ('ignition-gazebo-navsat-system', 'ignition::gazebo::systems::NavSat')
IMU = ('ignition-gazebo-imu-system', 'ignition::gazebo::systems::Imu')
# WGS84: semi-major axis [m] and first eccentricity squared.
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def enu_to_lat_lon(x, y, origin=BREMEN_MARKTPLATZ):
    """Latitude and longitude [deg] of a point x east, y north [m] of the origin.

    WGS84's meridian and prime vertical radii at the origin: within a
    millimetre over the few hundred metres of the city.
    """
    lat = math.radians(origin['latitude_deg'])
    w = 1 - WGS84_E2 * math.sin(lat) ** 2
    meridian = WGS84_A * (1 - WGS84_E2) / w ** 1.5
    prime_vertical = WGS84_A / w ** 0.5
    return (origin['latitude_deg'] + math.degrees(y / meridian),
            origin['longitude_deg'] + math.degrees(x / (prime_vertical * math.cos(lat))))


def hook_paths(variable):
    """The directories that the package's installed environment hook adds to a variable."""
    prefix = PKG.parent.parent
    hook = PKG / 'environment' / 'citysim.dsv'
    return [prefix / value for kind, name, value in
            (line.split(';', 2) for line in hook.read_text().splitlines() if line.strip())
            if name == variable and kind.startswith('prepend')]


def world_of(name):
    return ET.parse(WORLDS[name]).getroot().find('world')


def sdf_files():
    """Every world and model SDF of the package."""
    return list(WORLDS.values()) + sorted(MODELS.glob('*/model.sdf'))


@pytest.mark.parametrize('name', WORLDS)
def test_world_name(name):
    assert world_of(name).get('name') == name


@pytest.mark.parametrize('name', WORLDS)
def test_physics_step_is_4ms(name):
    # Twice Classic citysim's 2 ms: a step costs about the same wall time
    # whatever its length, so the step size scales the real-time factor
    # (README, physics speed).
    physics = world_of(name).findall('physics')
    assert len(physics) == 1
    assert float(physics[0].find('max_step_size').text) == pytest.approx(0.004)


@pytest.mark.parametrize('name', WORLDS)
def test_collision_detection_is_darts_default(name):
    # With Bullet's collision detection the robot's wheel cylinders slip on
    # the ground plane: odometry overestimates the distance by 8-33 % at 2-4 ms
    # steps, DART's default (ODE's) keeps it within 0.01 %
    # (pilsbot/pilsbot_simulation#24, README, physics speed).
    physics = world_of(name).find('physics')
    assert physics.find('dart/collision_detector') is None


@pytest.mark.parametrize('name', WORLDS)
def test_world_is_at_bremen_marktplatz_in_enu(name):
    coordinates = world_of(name).findall('spherical_coordinates')
    assert len(coordinates) == 1
    values = {child.tag: child.text.strip() for child in coordinates[0]}
    assert values.pop('surface_model') == 'EARTH_WGS84'
    assert values.pop('world_frame_orientation') == 'ENU'
    assert float(values.pop('heading_deg')) == 0
    assert {k: float(v) for k, v in values.items()} == pytest.approx(BREMEN_MARKTPLATZ)


def test_enu_to_lat_lon_at_bremen():
    # Reference: the exact local tangent plane (ENU offset added in ECEF,
    # converted back to WGS84), as Gazebo's SphericalCoordinates computes it.
    # 1e-8 degrees: about a millimetre.
    assert enu_to_lat_lon(0, 0) == (53.0758, 8.8072)
    assert enu_to_lat_lon(0, 100) == pytest.approx((53.076698572, 8.8072), abs=1e-8)
    assert enu_to_lat_lon(100, 0) == pytest.approx((53.075799991, 8.808692101), abs=1e-8)
    assert enu_to_lat_lon(-35, -1.8) == pytest.approx((53.075783825, 8.806677765), abs=1e-8)


@pytest.mark.parametrize('system', [NAVSAT, IMU], ids=lambda s: s[0])
@pytest.mark.parametrize('name', WORLDS)
def test_world_loads_the_robots_sensor_systems(name, system):
    # Once each: the robot's xacro does not load them (they are world systems).
    plugins = [(p.get('filename'), p.get('name')) for p in world_of(name).findall('plugin')]
    assert plugins.count(system) == 1, plugins


def test_full_city_sun_casts_no_shadows():
    # Shadows cost the full city's cameras 8 % of the real-time factor.
    sun = world_of('citysim').find("light[@name='sun']")
    assert sun.find('cast_shadows').text.strip() == 'false'


# The plugins of Fortress's default GUI config, ignition-gazebo6's
# gui/gui.config: the 3D view, its toolbar (shapes, lights, transform,
# screenshot, copy/paste), world control and stats, inspector and entity tree.
FORTRESS_GUI_DEFAULTS = {
    'MinimalScene', 'EntityContextMenuPlugin', 'GzSceneManager', 'InteractiveViewControl',
    'CameraTracking', 'MarkerManager', 'SelectEntities', 'Spawn', 'VisualizationCapabilities',
    'WorldControl', 'WorldStats', 'Shapes', 'Lights', 'TransformControl', 'Screenshot',
    'CopyPaste', 'ComponentInspector', 'EntityTree'}
FORTRESS_GUI_CONFIG = Path('/usr/share/ignition/ignition-gazebo6/gui/gui.config')


@pytest.mark.parametrize('name', WORLDS)
def test_gui_is_fortress_default_plus_key_publisher_and_bloom(name):
    # A world's <gui> replaces Fortress's default GUI config, so it lists the
    # defaults along with the KeyPublisher (keyboard to /keyboard/keypress)
    # and Bloom for the GUI's camera.
    gui = world_of(name).find('gui')
    assert gui is not None
    plugins = [p.get('filename') for p in gui.findall('plugin')]
    assert len(plugins) == len(set(plugins))
    assert sorted(set(plugins) ^ (FORTRESS_GUI_DEFAULTS | {'KeyPublisher'} | OWN_GUI_PLUGINS)) \
        == []


@pytest.mark.skipif(not FORTRESS_GUI_CONFIG.is_file(),
                    reason=f'{FORTRESS_GUI_CONFIG} is not installed')
def test_fortress_gui_defaults_are_those_of_the_installed_fortress():
    installed = set(re.findall(r'<plugin\s+filename="([^"]+)"',
                               FORTRESS_GUI_CONFIG.read_text()))
    assert installed == FORTRESS_GUI_DEFAULTS


@pytest.mark.parametrize('name', WORLDS)
def test_world_systems_are_fortress_systems(name):
    for plugin in world_of(name).findall('plugin'):
        filename = plugin.get('filename')
        assert filename.startswith('ignition-gazebo-') or filename in OWN_SYSTEMS, filename


# Fortress finds a world's systems on IGN_GAZEBO_SYSTEM_PLUGIN_PATH (Garden and
# later: GZ_SIM_SYSTEM_PLUGIN_PATH); the package's hook adds its library dir.
@pytest.mark.parametrize('variable', ['IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
                                      'GZ_SIM_SYSTEM_PLUGIN_PATH'])
@pytest.mark.parametrize('system', sorted(OWN_SYSTEMS | OWN_MODEL_SYSTEMS))
def test_own_systems_are_on_the_hooks_plugin_path(variable, system):
    paths = hook_paths(variable)
    assert [p for p in paths if (p / f'lib{system}.so').is_file()], \
        f'lib{system}.so is in none of {variable}: {[str(p) for p in paths]}'


# Fortress's GUI finds plugins on IGN_GUI_PLUGIN_PATH (Garden and later:
# GZ_GUI_PLUGIN_PATH).
@pytest.mark.parametrize('variable', ['IGN_GUI_PLUGIN_PATH', 'GZ_GUI_PLUGIN_PATH'])
@pytest.mark.parametrize('plugin', sorted(OWN_GUI_PLUGINS))
def test_own_gui_plugins_are_on_the_hooks_gui_plugin_path(variable, plugin):
    paths = hook_paths(variable)
    assert [p for p in paths if (p / f'lib{plugin}.so').is_file()], \
        f'lib{plugin}.so is in none of {variable}: {[str(p) for p in paths]}'


# Classic citysim's bloom: the BloomVisualPlugin on the city's `shaderbox`,
# which put the Bloom compositor on every camera with its BloomBlend2 weights
# (Bloom2.material): the image as it is plus a fifth of the blurred bright pass.
CLASSIC_BLOOM_WEIGHTS = {'original_image_weight': 1.0, 'blur_weight': 0.2}


def bloom_weights(plugin):
    return {w: float(plugin.findtext(w)) for w in CLASSIC_BLOOM_WEIGHTS}


@pytest.mark.parametrize('name', WORLDS)
def test_bloom_is_on_for_the_sensor_cameras_with_classic_weights(name):
    plugins = [p for p in world_of(name).findall('plugin') if p.get('filename') == BLOOM]
    assert len(plugins) == 1, f'{len(plugins)} Bloom systems'
    assert plugins[0].get('name') == 'citysim::Bloom'
    assert bloom_weights(plugins[0]) == pytest.approx(CLASSIC_BLOOM_WEIGHTS)


@pytest.mark.parametrize('name', WORLDS)
def test_bloom_is_on_for_the_gui_camera_with_the_weights_of_the_sensors(name):
    world = world_of(name)
    gui = [p for p in world.find('gui').findall('plugin') if p.get('filename') == BLOOM_GUI]
    assert len(gui) == 1, f'{len(gui)} Bloom GUI plugins'
    system = next(p for p in world.findall('plugin') if p.get('filename') == BLOOM)
    assert bloom_weights(gui[0]) == pytest.approx(bloom_weights(system))


# The stop lights of Classic citysim's TrafficLightsGUIPlugin config
# (simple_city.world.erb): (key, stop light post, colour). The keys are ASCII
# codes of lower-case letters, as Classic's keyboard plugin sent them; the
# Fortress system also takes the KeyPublisher's Qt key codes (upper case).
CLASSIC_TRAFFIC_LIGHT_KEYS = [
    # Q
    (113, 'stop_light_post_475', 'red'),
    (113, 'stop_light_post_482', 'green'),
    (113, 'stop_light_post_485', 'green'),
    (113, 'stop_light_post_479', 'red'),
    # A
    (97, 'stop_light_post_475', 'green'),
    (97, 'stop_light_post_482', 'red'),
    (97, 'stop_light_post_485', 'red'),
    (97, 'stop_light_post_479', 'green'),
    # W
    (119, 'stop_light_post_476', 'red'),
    (119, 'stop_light_post_483', 'green'),
    (119, 'stop_light_post_480', 'red'),
    # S
    (115, 'stop_light_post_476', 'green'),
    (115, 'stop_light_post_483', 'red'),
    (115, 'stop_light_post_480', 'green'),
    # E
    (101, 'stop_light_post_477', 'red'),
    (101, 'stop_light_post_486', 'green'),
    (101, 'stop_light_post_481', 'red'),
    # D
    (100, 'stop_light_post_477', 'green'),
    (100, 'stop_light_post_486', 'red'),
    (100, 'stop_light_post_481', 'green'),
    # R
    (114, 'stop_light_post_478', 'red'),
    (114, 'stop_light_post_484', 'green'),
    (114, 'stop_light_post_487', 'green'),
    # F
    (102, 'stop_light_post_478', 'green'),
    (102, 'stop_light_post_484', 'red'),
    (102, 'stop_light_post_487', 'red'),
]


def traffic_light_keys(name):
    """The (key, model, colour) list of a world's TrafficLights system."""
    plugins = [p for p in world_of(name).findall('plugin') if p.get('filename') == TRAFFIC_LIGHTS]
    assert len(plugins) == 1, f'{len(plugins)} TrafficLights systems'
    assert plugins[0].get('name') == 'citysim::TrafficLights'
    return [(int(k.get('value')), k.get('model'), k.get('color'))
            for k in plugins[0].findall('key')]


def stop_light_posts(name):
    return {i.findtext('name').strip() for i in world_of(name).findall('include')
            if i.findtext('uri').strip() == FUEL + 'Stop light post'}


def test_full_city_keeps_the_classic_traffic_light_keys():
    assert traffic_light_keys('citysim') == CLASSIC_TRAFFIC_LIGHT_KEYS


def test_block_has_the_classic_keys_of_its_stop_lights():
    posts = stop_light_posts('citysim_block')
    assert traffic_light_keys('citysim_block') == \
        [k for k in CLASSIC_TRAFFIC_LIGHT_KEYS if k[1] in posts]


@pytest.mark.parametrize('name', WORLDS)
def test_traffic_lights_switch_stop_light_posts_of_the_world(name):
    keys = traffic_light_keys(name)
    assert keys
    assert {model for _, model, _ in keys} <= stop_light_posts(name)
    assert {color for _, _, color in keys} <= {'red', 'yellow', 'green'}


@pytest.mark.parametrize('path', sdf_files(), ids=lambda p: p.relative_to(PKG).as_posix())
def test_no_classic_elements(path):
    root = ET.parse(path).getroot()
    # Fortress renders no <road>, ogre2 no OGRE material scripts, and a model
    # cannot be an actor.
    assert root.find('.//road') is None
    assert root.find('.//material/script') is None
    assert root.find('.//actor/include') is None
    assert root.find('.//sky/clouds') is None


def test_no_ogre_material_scripts_are_installed():
    # ogre2 reads no OGRE material scripts or shader programs, and no SDF of
    # the package refers to one any more.
    leftovers = sorted(p.relative_to(PKG).as_posix() for p in MODELS.rglob('*')
                       if p.suffix in {'.material', '.program', '.vert', '.frag', '.glsl'})
    assert leftovers == []


@pytest.mark.parametrize('path', sdf_files(), ids=lambda p: p.relative_to(PKG).as_posix())
def test_no_spike_markers(path):
    assert 'SPIKE' not in path.read_text()


@pytest.mark.parametrize('path', sdf_files(), ids=lambda p: p.relative_to(PKG).as_posix())
def test_uris_are_fuel_or_this_package(path):
    # Models, meshes, skins and textures: an OpenRobotics Fuel URI, or a file
    # of this package's models (Classic's media/ and gazebo-11's models are
    # not there on Fortress).
    text = path.read_text()
    for uri in re.findall(r'<uri>\s*([^<]*?)\s*</uri>', text):
        assert uri.startswith(('model://', FUEL)), uri
    for uri in re.findall(r'model://[^<>"\s]+', text):
        assert (MODELS / uri[len('model://'):]).exists(), uri
    assert 'file://' not in text


@pytest.mark.parametrize('name', WORLDS)
def test_all_scenery_is_static(name):
    # Resting mesh bodies cost DART most of the step (RTF 0.017 for 24 of them).
    world = world_of(name)
    for element in world.findall('include') + world.findall('model'):
        static = element.find('static')
        uri = element.findtext('uri', '').strip()
        if static is None and uri.startswith('model://'):
            # This package's models say it themselves.
            static = ET.parse(MODELS / uri[len('model://'):] / 'model.sdf').find('.//static')
        assert static is not None and static.text.strip() == 'true', \
            element.findtext('name') or element.get('name')


@pytest.mark.parametrize('name', WORLDS)
def test_actors_have_no_pose_and_no_zero_length_trajectory(name):
    # Fortress composes an actor's <pose> with its waypoints (people float),
    # and a trajectory of 0 s stalls the render thread.
    for actor in world_of(name).findall('actor'):
        assert actor.find('pose') is None, actor.get('name')
        for trajectory in actor.iter('trajectory'):
            times = {float(t.text) for t in trajectory.iter('time')}
            assert len(times) > 1, actor.get('name')


def test_block_is_a_crop_of_the_full_city():
    full = {i.findtext('name') for i in world_of('citysim').findall('include')}
    block = {i.findtext('name') for i in world_of('citysim_block').findall('include')}
    assert block < full
    assert len(block) < len(full) / 4


# Classic citysim's moving cars (simple_city.world.erb, `moving_cars`): an
# <actor> each, wrapping a car model turned by a quarter turn (the cars'
# meshes face +y, Classic's trajectories run along their yaw 0), driving
# from one end of a road to the other and starting again (<script> loops by
# default). Car: (waypoints as (time [s], (x, y, z, yaw)) of the actor).
CLASSIC_CAR_YAW = math.pi / 2
CLASSIC_MOVING_CARS = {
    'car_622': [(0, (-43.15, -90, 5.01, 0)), (47, (-43.15, 100, 5.01, 0))],
    'car_624': [(0, (-46.85, 100, 5.01, math.pi)), (41, (-46.85, -90, 5.01, math.pi))],
    'car_626': [(0, (-15, -100, 5.01, 0)), (32, (-15, 100, 5.01, 0))],
    'car_628': [(0, (45, 100, 5.01, math.pi)), (23, (45, -100, 5.01, math.pi))],
    'car_630': [(0, (108.15, 100, 5.01, math.pi)), (46, (108.15, -100, 5.01, math.pi))],
    'car_632': [(0, (111.85, 100, 5.01, math.pi)), (30, (111.85, -100, 5.01, math.pi))],
    'car_634': [(0, (118.15, -100, 5.01, 0)), (31, (118.15, 100, 5.01, 0))],
    'car_636': [(0, (121.85, -100, 5.01, 0)), (34, (121.85, 100, 5.01, 0))],
}


def pose_of(text):
    """(x, y, z, yaw) of an SDF pose without roll and pitch."""
    x, y, z, roll, pitch, yaw = map(float, text.split())
    assert (roll, pitch) == (0, 0)
    return x, y, z, math.remainder(yaw, 2 * math.pi)


def model_plugins(world):
    """Per model of the world (an <include> or <model>), its <plugin>s."""
    return {(e.findtext('name') or e.get('name')).strip(): e.findall('plugin')
            for e in world.findall('include') + world.findall('model')}


def waypoint_movers(name):
    """Per moving model of a world: (loop, [(time, (x, y, z, yaw))])."""
    movers = {}
    for model, plugins in model_plugins(world_of(name)).items():
        for plugin in plugins:
            if plugin.get('filename') != WAYPOINT_MOVER:
                continue
            assert plugin.get('name') == 'citysim::WaypointMover'
            assert model not in movers, f'{model}: two WaypointMovers'
            loop = plugin.findtext('loop', 'true').strip() == 'true'
            movers[model] = (loop, [(float(w.findtext('time')), pose_of(w.findtext('pose')))
                                    for w in plugin.findall('waypoint')])
    return movers


@pytest.mark.parametrize('name', WORLDS)
def test_model_systems_are_own_systems(name):
    for model, plugins in model_plugins(world_of(name)).items():
        for plugin in plugins:
            assert plugin.get('filename') in OWN_MODEL_SYSTEMS, (model, plugin.get('filename'))


def test_full_city_moves_the_classic_cars_along_their_trajectories():
    # The WaypointMover's waypoints are the model's world poses: Classic's
    # actor poses with the car's quarter turn.
    expected = {car: (True, [(t, (x, y, z, math.remainder(yaw + CLASSIC_CAR_YAW, 2 * math.pi)))
                             for t, (x, y, z, yaw) in waypoints])
                for car, waypoints in CLASSIC_MOVING_CARS.items()}
    movers = waypoint_movers('citysim')
    assert sorted(movers) == sorted(expected)
    for car, (loop, waypoints) in expected.items():
        assert movers[car][0] == loop, car
        assert len(movers[car][1]) == len(waypoints), car
        for (t, pose), (et, epose) in zip(movers[car][1], waypoints):
            assert t == pytest.approx(et), car
            assert pose == pytest.approx(epose), car


@pytest.mark.parametrize('name', WORLDS)
def test_moving_cars_start_where_they_stand(name):
    # The include's pose is the first waypoint: the car does not jump at the
    # first step.
    world = world_of(name)
    poses = {i.findtext('name').strip(): pose_of(i.findtext('pose'))
             for i in world.findall('include')}
    for car, (_, waypoints) in waypoint_movers(name).items():
        assert waypoints[0][0] == 0, car
        assert poses[car] == pytest.approx(waypoints[0][1]), car
