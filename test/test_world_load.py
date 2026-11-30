# Headless load tests of the citysim worlds on Gazebo Fortress.
#
# Each world runs in `ign gazebo -s -r --iterations N` with a camera sensor
# added. The exit code says little: Fortress logs SDF errors and exits 0
# without a world, and the actor crashes and stalls of the port only happen
# once a sensor renders the scene. So the test checks what a user would see:
# sim time advances on the world's stats topic, the camera publishes images,
# every model of the SDF is in the running world, and the log has no SDF error
# and no unresolved model or mesh. Texture lookups inside Fuel models (house
# normal maps, car wheel textures) are known and tolerated.
#
# The box dropped at the robot's spawn point carries a NavSat and an IMU
# sensor: the world's NavSat system puts it at the Bremen origin's latitude and
# longitude plus its offset in ENU, and the IMU system measures gravity.
#
# Two render checks look at what the cameras see: the terrain is lit, and
# every model of this package renders, textured rather than black (Fuel
# models coloured by OGRE material scripts render black on ogre2).
#
# The worlds come from the installed package, with its models on the resource
# path and its systems (TrafficLights) on the system plugin path. The Fuel
# models are downloaded to the Fuel cache on first use (about 110 MB, two
# minutes); without a network and with an incomplete cache the world tests are
# skipped and say so. Skipped where Gazebo Fortress (ign) is missing, or with
# PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args -LE gazebo` leaves
# them out as well.
import codecs
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
from test_world_config import BREMEN_MARKTPLATZ, hook_paths


def installed_share():
    # What ships: the installed worlds and models, the generated terrain mesh
    # among them. CMake passes the install prefix; a sourced workspace works too.
    return Path(os.environ.get('CITYSIM_SHARE') or get_package_share_directory('citysim'))


PKG = installed_share()
WORLDS = {'citysim': PKG / 'worlds' / 'simple_city.sdf',
          'citysim_block': PKG / 'worlds' / 'simple_city_block.sdf'}
MODELS = PKG / 'models'
FUEL_HOST = 'fuel.gazebosim.org'
FUEL_MODELS = f'https://{FUEL_HOST}/1.0/OpenRobotics/models/'

ITERATIONS = 2500           # 5 s of sim time at the worlds' 2 ms step
MIN_SIM_TIME = 2.0          # [s] the stats must reach
MIN_IMAGES = 5
CAMERA_TOPIC = 'citysim_test/camera'
CAMERA_SIZE = (64, 48)
# A box dropped on the street at the robot's spawn point (sim.launch.py
# x:=-35 y:=-1.8 z:=5.03) must come to rest on the street, 5.01 m up.
PROBE = 'citysim_test_probe'
PROBE_POSE = '-35 -1.8 5.2 0 0 0'
PROBE_HEIGHT = 0.1
STREET_LEVEL = 5.01
NAVSAT_TOPIC = 'citysim_test/navsat'
IMU_TOPIC = 'citysim_test/imu'
MIN_NAVSAT_FIXES = 3
MIN_IMU_SAMPLES = 20
GRAVITY = 9.8
# WGS84: semi-major axis [m] and first eccentricity squared.
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3

# A broken world: SDF errors (sdformat), an include or a mesh that does not
# resolve, a failed Fuel download, a crash, a system that does not load or
# reports an error (TrafficLights: a stop light it cannot find).
LOG_ERRORS = [
    r'Error Code \d+',
    r'Unable to find uri\[',
    r'Unable to find file with URI \[[^\]]*\.(dae|obj|stl)\]',
    r'\[Err\].*[Dd]ownload',
    r'\[Err\] \[MeshManager',
    r'[Ff]ailed to load (a )?(mesh|geometry)',
    r'Segmentation fault',
    r'Stack trace',
    r'Failed to load system plugin',
    r'\[Err\].*\[citysim::',
]
# Fortress logs a Fuel URI with a colon in the model name ("DRC Practice: ...")
# as not found, then resolves it through the Fuel client: the mesh renders.
# Only for the exact owner and model name, as this package's wrapper models
# write it; the Fuel models' own lower-case URIs do not resolve.
LOG_NOISE = [
    r'Unable to find file with URI \[fuel\.gazebosim\.org/1\.0/OpenRobotics/models/'
    r'DRC Practice:// ',
]


def gazebo_unavailable():
    """Why this machine cannot run the test, or None."""
    if os.environ.get('PILSBOT_SKIP_GAZEBO_TESTS', '') not in ('', '0'):
        return 'PILSBOT_SKIP_GAZEBO_TESTS is set'
    if shutil.which('ign') is None:
        return 'Gazebo Fortress (ign) is not installed'
    return None


pytestmark = pytest.mark.skipif(gazebo_unavailable() is not None,
                                reason=str(gazebo_unavailable()))


def fuel_cache():
    default = Path.home() / '.ignition' / 'fuel'
    return Path(os.environ.get('IGN_FUEL_CACHE_PATH', default)) / FUEL_HOST / 'openrobotics' \
        / 'models'


def cached_fuel_sdf(name):
    """The model.sdf of the newest cached version of a Fuel model, or None."""
    versions = [p for p in (fuel_cache() / name.lower()).glob('*/model.sdf')
                if p.parent.name.isdigit()]
    return max(versions, key=lambda p: int(p.parent.name), default=None)


def fuel_models_of(path, seen=None):
    """
    Names of the Fuel models a world or model needs.

    Also those that this package's models need, and those that cached Fuel
    models need: they include this package's models too (Stop Light Post
    includes model://stop_light, house 3 and the 45 degree barriers others).
    """
    seen = set() if seen is None else seen
    text = path.read_text()
    names = {u.split('/')[0] for u in re.findall(re.escape(FUEL_MODELS) + r'([^<]+)', text)}
    found = set(names)
    nested = [('fuel:' + n.lower(), cached_fuel_sdf(n)) for n in names] + [
        ('model:' + m, MODELS / m / 'model.sdf')
        for m in set(re.findall(r'model://([^/<\s]+)', text))]
    for key, sdf in nested:
        if key not in seen and sdf is not None and sdf.is_file():
            seen.add(key)
            found |= fuel_models_of(sdf, seen)
    return found


def uncached_fuel_models(path):
    return sorted(n for n in fuel_models_of(path) if not (fuel_cache() / n.lower()).is_dir())


def fuel_reachable():
    try:
        socket.create_connection((FUEL_HOST, 443), timeout=5).close()
        return True
    except OSError:
        return False


def camera_model(name, pose, fov, far, topic=CAMERA_TOPIC, size=CAMERA_SIZE, fmt='R8G8B8'):
    """A static model with one camera sensor, as SDF: RGB, or mono with fmt L8."""
    width, height = size
    return ET.fromstring(f'''
<model name="{name}">
  <static>true</static>
  <pose>{pose}</pose>
  <link name="link">
    <sensor name="camera" type="camera">
      <topic>{topic}</topic>
      <update_rate>10</update_rate>
      <always_on>true</always_on>
      <camera>
        <horizontal_fov>{fov}</horizontal_fov>
        <image><width>{width}</width><height>{height}</height><format>{fmt}</format></image>
        <clip><near>0.1</near><far>{far}</far></clip>
      </camera>
    </sensor>
  </link>
</model>''')


def probe_model(name=PROBE, pose=PROBE_POSE, height=PROBE_HEIGHT):
    """A small dynamic box with a NavSat and an IMU sensor at its centre, as SDF."""
    return ET.fromstring(f'''
<model name="{name}">
  <pose>{pose}</pose>
  <link name="link">
    <inertial>
      <mass>10</mass>
      <inertia><ixx>0.2</ixx><iyy>0.2</iyy><izz>0.3</izz></inertia>
    </inertial>
    <collision name="collision">
      <geometry><box><size>0.4 0.4 {height}</size></box></geometry>
    </collision>
    <sensor name="navsat" type="navsat">
      <topic>{NAVSAT_TOPIC}</topic>
      <update_rate>5</update_rate>
      <always_on>true</always_on>
    </sensor>
    <sensor name="imu" type="imu">
      <topic>{IMU_TOPIC}</topic>
      <update_rate>50</update_rate>
      <always_on>true</always_on>
    </sensor>
  </link>
</model>''')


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


def empty_world(name):
    """An SDF world with citysim's Gazebo systems, physics, scene and sun, and nothing in it."""
    city = ET.parse(WORLDS['citysim']).getroot().find('world')
    sdf = ET.Element('sdf', version='1.8')
    world = ET.SubElement(sdf, 'world', name=name)
    # Not this package's systems: TrafficLights would miss the city's stop lights.
    systems = [p for p in city.findall('plugin')
               if p.get('filename').startswith('ignition-gazebo-')]
    for element in systems + city.findall('physics') + [
            city.find('scene'), city.find("light[@name='sun']")]:
        world.append(element)
    return sdf, world, city


def grey_levels(image):
    """Per pixel, the mean of an RGB image's channels, or a mono (L8) image's level."""
    width, height, data = image
    if len(data) == width * height:
        return list(data)
    assert len(data) == width * height * 3
    return [sum(data[i:i + 3]) / 3 for i in range(0, len(data), 3)]


def parse_images(text):
    """The complete RGB (R8G8B8) or mono (L8) images in `ign topic -e` output, as
    (width, height, bytes)."""
    images = [(int(w), int(h), codecs.escape_decode(d.encode('latin-1'))[0])
              for w, h, d in re.findall(
                  r'width: (\d+)\s*height: (\d+)\s*(?:\w+: \S+\s*)*?data: "((?:[^"\\]|\\.)*)"',
                  text)]
    return [(w, h, d) for w, h, d in images if len(d) in (w * h, w * h * 3)]


def save_ppm(image, path):
    """Keep an image next to the test's logs, for a look when the test fails."""
    width, height, data = image
    kind = b'P5' if len(data) == width * height else b'P6'  # mono or RGB
    path.write_bytes(kind + b' %d %d 255\n' % (width, height) + data)


def run_env(name):
    """The environment of a test's Gazebo processes.

    Its own transport partition, so that parallel runs don't hear each other,
    and the installed package as the hook sets it up: its models on the
    resource path, its systems on the system plugin path.
    """
    env = dict(os.environ)
    env['IGN_PARTITION'] = env['GZ_PARTITION'] = f'citysim_test_{os.getpid()}_{name}'
    for variable, paths in (('IGN_GAZEBO_RESOURCE_PATH', [MODELS]),
                            ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
                             hook_paths('IGN_GAZEBO_SYSTEM_PLUGIN_PATH'))):
        env[variable] = os.pathsep.join(
            [str(p) for p in paths] + [p for p in [os.environ.get(variable)] if p])
    return env


class Run:
    """One headless `ign gazebo` run, with subscribers on its stats and cameras."""

    def __init__(self, world_sdf, world_name, tmp, timeout, on_running=None,
                 cameras=(CAMERA_TOPIC,), poses=False, topics=()):
        self.env = run_env(world_name)
        self.tmp = Path(tmp)
        self.log_path = self.tmp / 'server.log'
        self.stats_path = self.tmp / 'stats.txt'
        self.images_paths = {t: self.tmp / f'images_{i}.txt' for i, t in enumerate(cameras)}
        self.poses_path = self.tmp / 'dynamic_poses.txt'
        self.topic_paths = {t: self.tmp / f'topic_{i}.txt' for i, t in enumerate(topics)}
        self.models = None
        # Fortress renders a camera only while someone subscribes to it.
        subs = [self.start(['ign', 'topic', '-e', '-t', f'/world/{world_name}/stats'],
                           self.stats_path)] + [
            self.start(['ign', 'topic', '-e', '-t', f'/{t}'], path)
            for t, path in self.images_paths.items()] + [
            self.start(['ign', 'topic', '-e', '-t', f'/world/{world_name}/dynamic_pose/info'],
                       self.poses_path) for _ in range(poses)] + [
            self.start(['ign', 'topic', '-e', '-t', f'/{t}'], path)
            for t, path in self.topic_paths.items()]
        server = self.start(['ign', 'gazebo', '-s', '-r', '--headless-rendering', '-v', '3',
                             '--iterations', str(ITERATIONS), str(world_sdf)], self.log_path)
        deadline = time.monotonic() + timeout
        try:
            while server.poll() is None and time.monotonic() < deadline:
                if on_running and not self.models and self.sim_times():
                    # The full city's state service times out at times: retry.
                    self.models = on_running(self)
                time.sleep(1.0)
            self.timed_out = server.poll() is None
            self.returncode = server.poll()
        finally:
            for process in [server] + subs:
                self.stop(process)
        # Without the terminal colours, which split the messages.
        self.log = re.sub(r'\x1b\[[0-9;]*m', '', self.log_path.read_text(errors='replace'))

    def start(self, cmd, output):
        return subprocess.Popen(cmd, env=self.env, stdout=open(output, 'wb'),
                                stderr=subprocess.STDOUT, start_new_session=True)

    @staticmethod
    def stop(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()

    def sim_times(self):
        text = self.stats_path.read_text(errors='replace')
        return [int(s or 0) + int(n or 0) * 1e-9 for s, n in re.findall(
            r'sim_time \{\s*(?:sec: (\d+)\s*)?(?:nsec: (\d+)\s*)?\}', text)]

    def images(self, camera=CAMERA_TOPIC):
        """A camera's images as (width, height, bytes)."""
        return parse_images(self.images_paths[camera].read_text(errors='replace'))

    def last_position(self, model):
        """A dynamic model's last (x, y, z) on the world's dynamic_pose/info, or None."""
        found = re.findall(
            r'name: "' + re.escape(model) + r'"\s*id: \d+\s*position \{\s*'
            r'(?:x: (\S+)\s*)?(?:y: (\S+)\s*)?(?:z: (\S+)\s*)?\}',
            self.poses_path.read_text(errors='replace'))
        return tuple(float(v or 0) for v in found[-1]) if found else None

    def messages(self, topic):
        """The text of the messages on one of the run's other topics, as `ign topic -e` prints them."""
        return self.topic_paths[topic].read_text(errors='replace')

    def log_errors(self):
        return [line for line in self.log.splitlines()
                if any(re.search(p, line) for p in LOG_ERRORS)
                and not any(re.search(p, line) for p in LOG_NOISE)]

    def check_ran(self):
        times = self.sim_times()
        assert not self.timed_out, \
            f'sim stalled: still running after the timeout, last sim time ' \
            f'{max(times, default=None)}\n{self.tail()}'
        assert self.returncode == 0, f'ign gazebo exited with {self.returncode}\n{self.tail()}'
        assert max(times, default=0.0) >= MIN_SIM_TIME, \
            f'sim time did not advance: {times[-5:]}\n{self.tail()}'
        for camera in self.images_paths:
            assert len(self.images(camera)) >= MIN_IMAGES, \
                f'{camera} published {len(self.images(camera))} images\n{self.tail()}'

    def tail(self, lines=40):
        return '\n'.join(self.log.splitlines()[-lines:])


def list_models(run):
    try:
        out = subprocess.run(['ign', 'model', '--list'], env=run.env, capture_output=True,
                             text=True, timeout=60).stdout
    except subprocess.TimeoutExpired:
        return None
    return set(re.findall(r'^\s*- (\S+)\s*$', out, re.M))


def expected_models(world):
    return {e.findtext('name').strip() for e in world.findall('include')} | \
        {e.get('name') for e in world.findall('model')}


def parse_navsat(text):
    """The (latitude, longitude, altitude) of each NavSat message in `ign topic -e` output."""
    return [(float(lat), float(lon), float(alt or 0)) for lat, lon, alt in re.findall(
        r'latitude_deg: (\S+)\s*longitude_deg: (\S+)\s*(?:altitude: (\S+))?', text)]


def parse_imu_accelerations(text):
    """The linear acceleration (x, y, z) of each IMU message in `ign topic -e` output."""
    return [tuple(float(v or 0) for v in found) for found in re.findall(
        r'linear_acceleration \{\s*(?:x: (\S+)\s*)?(?:y: (\S+)\s*)?(?:z: (\S+)\s*)?\}',
        text)]


def test_enu_to_lat_lon_at_bremen():
    # Reference: the exact local tangent plane (ENU offset added in ECEF,
    # converted back to WGS84), as Gazebo's SphericalCoordinates computes it.
    # 1e-8 degrees: about a millimetre.
    assert enu_to_lat_lon(0, 0) == (53.0758, 8.8072)
    assert enu_to_lat_lon(0, 100) == pytest.approx((53.076698572, 8.8072), abs=1e-8)
    assert enu_to_lat_lon(100, 0) == pytest.approx((53.075799991, 8.808692101), abs=1e-8)
    assert enu_to_lat_lon(-35, -1.8) == pytest.approx((53.075783825, 8.806677765), abs=1e-8)


def test_missing_fuel_models_include_those_of_cached_fuel_models(tmp_path, monkeypatch):
    # Fuel models include this package's models: Stop Light Post includes
    # model://stop_light, the wrapper of Fuel's Stop light. With the post in
    # the cache and the light not, the light is missing (the tests skip
    # offline rather than fail on its download).
    cache = tmp_path / 'fuel'
    post = cache / FUEL_HOST / 'openrobotics' / 'models' / 'stop light post' / '3'
    post.mkdir(parents=True)
    (post / 'model.sdf').write_text(
        '<sdf version="1.6"><model name="post"><include><uri>model://stop_light</uri>'
        '</include></model></sdf>')
    world = tmp_path / 'world.sdf'
    world.write_text(f'<sdf version="1.8"><world name="w"><include>'
                     f'<uri>{FUEL_MODELS}Stop Light Post</uri></include></world></sdf>')
    monkeypatch.setenv('IGN_FUEL_CACHE_PATH', str(cache))
    assert uncached_fuel_models(world) == ['Stop light']


@pytest.mark.parametrize('name', WORLDS)
def test_world_loads_and_runs_with_a_camera(name, tmp_path):
    missing = uncached_fuel_models(WORLDS[name])
    if missing and not fuel_reachable():
        pytest.skip(f'{len(missing)} Fuel models are not in the cache ({fuel_cache()}) and '
                    f'{FUEL_HOST} is not reachable: {", ".join(missing)}')
    if missing:
        print(f'downloading {len(missing)} Fuel models to {fuel_cache()}')

    tree = ET.parse(WORLDS[name])
    world = tree.getroot().find('world')
    expected = expected_models(world)
    # On the road at the robot's spawn point, looking along it.
    world.append(camera_model('citysim_test_camera', '-45 -1.8 6.5 0 0.1 0', 1.4, 300))
    world.append(probe_model())
    world_sdf = tmp_path / 'world.sdf'
    tree.write(world_sdf)

    run = Run(world_sdf, name, tmp_path, timeout=900 if missing else 400,
              on_running=list_models, poses=True, topics=(NAVSAT_TOPIC, IMU_TOPIC))
    run.check_ran()
    assert run.log_errors() == []
    assert run.models, 'the model list was not taken while the sim ran'
    assert sorted(expected - run.models) == []
    # The street carries the robot: no other collision above it. A collision
    # <plane> is infinite in DART, whatever its <size>, so one in any model of
    # the world lifts the ground everywhere.
    position = run.last_position(PROBE)
    assert position is not None, f'no pose of {PROBE} on dynamic_pose/info'
    assert position[2] - PROBE_HEIGHT / 2 == pytest.approx(STREET_LEVEL, abs=0.01), \
        f'{PROBE} came to rest at {position} on the street at the spawn point'

    # The world is at the Bremen origin, in ENU: the probe's fix is the
    # origin's latitude and longitude plus its position east and north.
    fixes = parse_navsat(run.messages(NAVSAT_TOPIC))
    assert len(fixes) >= MIN_NAVSAT_FIXES, f'{len(fixes)} NavSat fixes\n{run.tail()}'
    lat, lon, altitude = fixes[-1]
    expected_lat, expected_lon = enu_to_lat_lon(position[0], position[1])
    # 1e-7 degrees: about a centimetre north, 7 mm east.
    assert (lat, lon) == pytest.approx((expected_lat, expected_lon), abs=1e-7), \
        f'fix {lat, lon} for the probe at {position}'
    assert altitude == pytest.approx(BREMEN_MARKTPLATZ['elevation'] + position[2], abs=0.01)
    # The IMU system runs: the probe at rest measures gravity, upwards.
    accelerations = parse_imu_accelerations(run.messages(IMU_TOPIC))
    assert len(accelerations) >= MIN_IMU_SAMPLES, \
        f'{len(accelerations)} IMU samples\n{run.tail()}'
    assert accelerations[-1] == pytest.approx((0, 0, GRAVITY), abs=0.1)


def test_terrain_renders_lit(tmp_path):
    # Fortress's ogre2 heightmap renders black in sensor cameras whatever its
    # textures. A camera high above city_terrain, looking down, alone in a
    # world with citysim's scene and sun: the terrain fills the image and must
    # be lit and textured (no Fuel needed).
    sdf, world, city = empty_world('terrain_test')
    world.append(next(i for i in city.findall('include')
                      if i.findtext('uri').strip() == 'model://city_terrain'))
    # Centre of the terrain (x 40, y -20), 200 m up: an 80 m x 60 m patch of
    # the 500 m terrain.
    world.append(camera_model('citysim_test_camera', '40 -20 200 0 1.5708 0', 0.4, 400))
    world_sdf = tmp_path / 'world.sdf'
    ET.ElementTree(sdf).write(world_sdf)

    run = Run(world_sdf, 'terrain_test', tmp_path, timeout=300)
    run.check_ran()
    save_ppm(run.images()[-1], tmp_path / 'terrain.ppm')
    grey = grey_levels(run.images()[-1])
    dark = sum(1 for g in grey if g < 15) / len(grey)
    mean = sum(grey) / len(grey)
    assert dark < 0.05, f'{dark:.0%} of the terrain is black (mean grey {mean:.1f})'
    assert mean > 40, f'terrain too dark: mean grey {mean:.1f}'


# This package's models that a camera can look at, with the camera's distance
# and height [m] so that the model fills a good part of the image. The camera
# looks at it diagonally, from -x -y, so that flat models (the stop sign)
# show a face. stop_light only renders inside the Fuel model that includes it
# (as in the worlds): the stop light post.
VIEWS = {
    'drc_practice_blue_cylinder': (4, 0.5),
    'drc_practice_orange_jersey_barrier': (5, 0.5),
    'drc_practice_white_jersey_barrier': (5, 0.5),
    'dumpster': (6, 1.0),
    'stop_sign': (3, 1.2),
    'stop_light': (14, 3.0, FUEL_MODELS + 'Stop Light Post'),
    'house_1': (30, 5.0),
    'house_2': (30, 5.0),
    'house_3': (30, 5.0),
    'fast_food': (40, 4.0),
    'gas_station': (40, 4.0),
    'powerplant': (120, 15.0),
    'robocup_3Dsim_field': (30, 5.0),
}
# Traffic lights are black: they only have to render.
BLACK_BY_DESIGN = {'stop_light'}


def test_every_model_view_is_known():
    # city_terrain, ocean: the terrain test and the world tests; actor: not a model.
    models = {p.parent.name for p in MODELS.glob('*/model.sdf')}
    assert models - {'city_terrain', 'ocean', 'actor'} == set(VIEWS)


def test_models_render_textured(tmp_path):
    # Each model alone in front of its own camera, 300 m apart, in one run:
    # the pixels that differ from the background are the model. It must be
    # there (meshes resolve) and not black (materials render on ogre2).
    missing = sorted({n for m in VIEWS for n in uncached_fuel_models(MODELS / m / 'model.sdf')} |
                     {v[2][len(FUEL_MODELS):] for v in VIEWS.values() if len(v) > 2
                      and not (fuel_cache() / v[2][len(FUEL_MODELS):].lower()).is_dir()})
    if missing and not fuel_reachable():
        pytest.skip(f'{len(missing)} Fuel models are not in the cache ({fuel_cache()}) and '
                    f'{FUEL_HOST} is not reachable: {", ".join(missing)}')
    sdf, world, _ = empty_world('models_test')
    cameras = {}
    for i, (model, (distance, height, *uri)) in enumerate(sorted(VIEWS.items())):
        y = 300 * i
        include = ET.SubElement(world, 'include')
        ET.SubElement(include, 'name').text = model
        ET.SubElement(include, 'pose').text = f'0 {y} 0 0 0 0'
        ET.SubElement(include, 'uri').text = uri[0] if uri else f'model://{model}'
        cameras[model] = f'citysim_test/{model}'
        d = distance / 2 ** 0.5
        world.append(camera_model(f'camera_{model}', f'{-d} {y - d} {height} 0 0 0.7854', 1.0,
                                  distance * 4, topic=cameras[model], size=(80, 60)))
    world_sdf = tmp_path / 'world.sdf'
    ET.ElementTree(sdf).write(world_sdf)

    run = Run(world_sdf, 'models_test', tmp_path, timeout=900 if missing else 300,
              cameras=list(cameras.values()))
    run.check_ran()
    assert run.log_errors() == []
    problems = []
    for model, camera in cameras.items():
        image = run.images(camera)[-1]
        save_ppm(image, tmp_path / f'{model}.ppm')
        grey = grey_levels(image)
        background = grey[0]   # top left: no ground in this world
        shown = [g for g in grey if abs(g - background) > 8]
        black = sum(1 for g in shown if g < 15) / max(len(shown), 1)
        if len(shown) < 0.02 * len(grey):
            problems.append(f'{model}: not rendered ({len(shown)} pixels)')
        elif black > 0.3 and model not in BLACK_BY_DESIGN:
            problems.append(f'{model}: {black:.0%} black')
    assert problems == []
