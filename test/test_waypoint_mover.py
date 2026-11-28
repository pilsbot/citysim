# The WaypointMover moves a static model along its waypoints (pilsbot/pilsbot_simulation#11).
#
# Classic citysim drove its 8 moving cars as <actor>s wrapping a car model;
# Fortress actors cannot carry a model. The citysim::WaypointMover system
# sets a static model's pose at every step instead, from waypoints (sim time,
# world pose) as Classic's <script> had them, and loops like Classic's.
#
# A headless run of an empty world with box "cars", included as the worlds
# include their Fuel cars, the system in the <include>. The world's
# pose/info topic gives every model's pose with its sim time stamp; each one
# must be the trajectory's pose at that time:
# - mover_turn: three waypoints with a turn on the spot (position linear,
#   rotation interpolated), looping: after its 6 s it starts again.
# - mover_push: no loop; it stops at its last waypoint. Its collision moves
#   with it: a box on its roof falls to the ground once the car has left
#   (no collision left behind at the start pose), and a box dropped on it
#   at its last waypoint, spawned once it is there, lands on its roof.
# - Bad waypoints: the system reports them, once and naming the model, and
#   leaves the model where it is. mover_bad: waypoint times going back;
#   mover_no_time: a waypoint without <time>; mover_no_pose: a waypoint
#   whose <pose> is misspelt <pse>. sdformat gives a missing element its
#   default (time 0, the world origin) without a word.
#
# Needs the installed package (the system on the hook's plugin path), no
# Fuel models. Skipped like test_world_load: without `ign`, with
# PILSBOT_SKIP_GAZEBO_TESTS=1, or with `colcon test --ctest-args -LE gazebo`.
import math
import re
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest
from test_world_config import WAYPOINT_MOVER
from test_world_load import empty_world, gazebo_unavailable, probe_model, Run, run_env

pytestmark = pytest.mark.skipif(gazebo_unavailable() is not None,
                                reason=str(gazebo_unavailable()))

WORLD = 'waypoint_mover_test'
ITERATIONS = 5000           # 10 s of sim time at the 2 ms step
TIMEOUT = 180.0             # [s] wall time; the world runs at real time
CAR_SIZE = (2.0, 1.0, 1.0)  # [m] a box, standing on the ground
HALF_PI = math.pi / 2
# name: (loop, [(time [s], (x, y, z, yaw))]); the cars 50 m apart.
CARS = {
    'mover_turn': (True, [(0.0, (0.0, 50.0, 0.5, 0.0)),
                          (2.0, (4.0, 50.0, 0.5, HALF_PI)),
                          (6.0, (4.0, 58.0, 0.5, HALF_PI))]),
    'mover_push': (False, [(0.0, (0.0, 0.0, 0.5, 0.0)),
                           (4.0, (8.0, 0.0, 0.5, 0.0))]),
}
# name: (waypoints, what the error says). A waypoint is (time, pose) or
# (time, pose, time tag, pose tag); a None leaves its element out.
BAD_CARS = {
    'mover_bad': ([(0.0, (0.0, -50.0, 0.5, 0.0)), (4.0, (8.0, -50.0, 0.5, 0.0)),
                   (2.0, (4.0, -50.0, 0.5, 0.0))], 'must not go back'),
    'mover_no_time': ([(0.0, (20.0, -50.0, 0.5, 0.0)), (None, (28.0, -50.0, 0.5, 0.0))],
                      'waypoint 2 has no <time>'),
    'mover_no_pose': ([(0.0, (40.0, -50.0, 0.5, 0.0)),
                       (4.0, (48.0, -50.0, 0.5, 0.0), 'time', 'pse')],
                      'waypoint 2 has no <pose>'),
}
# A box on mover_push's roof at the start, and one dropped on it at its
# last waypoint once it is there.
PROBE_HEIGHT = 0.2
ROOF_PROBE = ('roof_probe', f'0 0 {CAR_SIZE[2] + PROBE_HEIGHT} 0 0 0')
LATE_PROBE = ('late_probe', f'8 0 {CAR_SIZE[2] + PROBE_HEIGHT} 0 0 0')
LATE_PROBE_AFTER = 5.0      # [s] sim time; mover_push arrives at 4 s
POSITION_TOLERANCE = 1e-3   # [m]
YAW_TOLERANCE = 1e-3        # [rad]
# Samples this close to a waypoint or the loop's end are not compared: there
# the pose jumps or turns, and a rounding of the time decides which side.
EDGE = 0.005                # [s]


def trajectory_pose(loop, waypoints, t):
    """(x, y, z, yaw) at sim time t: linear between waypoints, the yaw too
    (the shorter way), looping over the last waypoint's time or holding it."""
    end = waypoints[-1][0]
    if loop and end > 0:
        t = math.fmod(t, end)
    if t >= end:
        return waypoints[-1][1]
    for (t0, p0), (t1, p1) in zip(waypoints, waypoints[1:]):
        if t0 <= t < t1:
            s = (t - t0) / (t1 - t0)
            dyaw = math.remainder(p1[3] - p0[3], 2 * math.pi)
            return tuple(a + s * (b - a) for a, b in zip(p0[:3], p1[:3])) + (p0[3] + s * dyaw,)
    return waypoints[0][1]


def near_edge(loop, waypoints, t):
    end = waypoints[-1][0]
    times = [w[0] for w in waypoints]
    if loop:
        t = math.fmod(t, end)
        times.append(end)
    return any(abs(t - w) < EDGE for w in times) or (loop and t > end - EDGE)


def test_trajectory_pose_interpolates_loops_and_holds():
    loop, waypoints = CARS['mover_turn']
    assert trajectory_pose(loop, waypoints, 1.0) == pytest.approx((2.0, 50.0, 0.5, HALF_PI / 2))
    assert trajectory_pose(loop, waypoints, 4.0) == pytest.approx((4.0, 54.0, 0.5, HALF_PI))
    assert trajectory_pose(loop, waypoints, 7.0) == pytest.approx((2.0, 50.0, 0.5, HALF_PI / 2))
    loop, waypoints = CARS['mover_push']
    assert trajectory_pose(loop, waypoints, 9.0) == pytest.approx((8.0, 0.0, 0.5, 0.0))


def pose_sdf(pose):
    x, y, z, yaw = pose
    return f'{x} {y} {z} 0 0 {yaw}'


def car_model(tmp_path):
    """A static box of the car's size, as a model directory to include."""
    size = ' '.join(map(str, CAR_SIZE))
    path = tmp_path / 'box_car'
    path.mkdir()
    (path / 'model.config').write_text(
        '<?xml version="1.0"?><model><name>box_car</name><version>1.0</version>'
        '<sdf version="1.8">model.sdf</sdf></model>')
    (path / 'model.sdf').write_text(f'''<?xml version="1.0"?>
<sdf version="1.8">
  <model name="box_car">
    <static>true</static>
    <link name="link">
      <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>{size}</size></box></geometry></visual>
    </link>
  </model>
</sdf>''')
    return path


def include_car(world, uri, name, loop, waypoints):
    """The car as the worlds have theirs: an <include> with the system in it."""
    include = ET.SubElement(world, 'include')
    ET.SubElement(include, 'name').text = name
    ET.SubElement(include, 'pose').text = pose_sdf(waypoints[0][1])
    ET.SubElement(include, 'uri').text = str(uri)
    plugin = ET.SubElement(include, 'plugin', filename=WAYPOINT_MOVER,
                           name='citysim::WaypointMover')
    ET.SubElement(plugin, 'loop').text = str(loop).lower()
    for t, pose, *tags in waypoints:
        time_tag, pose_tag = tags or ('time', 'pose')
        waypoint = ET.SubElement(plugin, 'waypoint')
        if t is not None:
            ET.SubElement(waypoint, time_tag).text = str(t)
        if pose is not None:
            ET.SubElement(waypoint, pose_tag).text = pose_sdf(pose)


def mover_world(tmp_path):
    sdf, world, _ = empty_world(WORLD)
    world.append(ET.fromstring('''
<model name="ground">
  <static>true</static>
  <link name="link">
    <collision name="collision">
      <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
    </collision>
  </link>
</model>'''))
    uri = car_model(tmp_path)
    for name, (loop, waypoints) in CARS.items():
        include_car(world, uri, name, loop, waypoints)
    for name, (waypoints, _) in BAD_CARS.items():
        include_car(world, uri, name, True, waypoints)
    world.append(probe_model(*ROOF_PROBE, PROBE_HEIGHT))
    path = tmp_path / 'world.sdf'
    ET.ElementTree(sdf).write(path)
    return path


def parse_pose_info(text):
    """The `ign topic -e` messages of a pose/info topic: [(sim time, {name: (x, y, z, yaw)})],
    with the roll and pitch of each as {name: (roll, pitch)} beside."""
    samples = []
    for chunk in text.split('header {')[1:]:
        stamp = re.search(r'stamp \{\s*(?:sec: (\d+)\s*)?(?:nsec: (\d+)\s*)?\}', chunk)
        if not stamp:
            continue
        t = int(stamp.group(1) or 0) + int(stamp.group(2) or 0) * 1e-9
        poses = {}
        for name, position, orientation in re.findall(
                r'name: "([^"]+)"\s*id: \d+\s*position \{([^}]*)\}\s*orientation \{([^}]*)\}',
                chunk):
            p = {k: float(v) for k, v in re.findall(r'(\w): (\S+)', position)}
            q = {k: float(v) for k, v in re.findall(r'(\w): (\S+)', orientation)}
            qx, qy, qz, qw = (q.get(k, 0.0) for k in 'xyzw')
            yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            tilt = math.hypot(qx, qy)
            poses[name] = (p.get('x', 0.0), p.get('y', 0.0), p.get('z', 0.0), yaw, tilt)
        samples.append((t, poses))
    return samples


def last_sim_time(path):
    stamps = re.findall(r'stamp \{\s*(?:sec: (\d+)\s*)?(?:nsec: (\d+)\s*)?\}',
                        path.read_text(errors='replace')[-20000:])
    return int(stamps[-1][0] or 0) + int(stamps[-1][1] or 0) * 1e-9 if stamps else 0.0


def spawn(env, model):
    """Spawn a model into the running world; True once it is."""
    sdf = f"<sdf version='1.8'>{ET.tostring(model, encoding='unicode')}</sdf>"
    sdf = sdf.replace('\n', ' ').replace('"', "'")
    result = subprocess.run(
        ['ign', 'service', '-s', f'/world/{WORLD}/create', '--reqtype',
         'ignition.msgs.EntityFactory', '--reptype', 'ignition.msgs.Boolean',
         '--timeout', '5000', '--req', f'sdf: "{sdf}"'],
        env=env, capture_output=True, text=True, timeout=30)
    return 'data: true' in result.stdout


@pytest.fixture(scope='module')
def run(tmp_path_factory):
    tmp = tmp_path_factory.mktemp('waypoint_mover')
    world_sdf = mover_world(tmp)
    env = run_env('mover')
    poses_path = tmp / 'pose_info.txt'
    log_path = tmp / 'server.log'
    sub = subprocess.Popen(['ign', 'topic', '-e', '-t', f'/world/{WORLD}/pose/info'], env=env,
                           stdout=open(poses_path, 'wb'), stderr=subprocess.STDOUT,
                           start_new_session=True)
    server = subprocess.Popen(['ign', 'gazebo', '-s', '-r', '-v', '3', '--iterations',
                               str(ITERATIONS), str(world_sdf)], env=env,
                              stdout=open(log_path, 'wb'), stderr=subprocess.STDOUT,
                              start_new_session=True)
    deadline = time.monotonic() + TIMEOUT
    spawned = False
    try:
        while server.poll() is None and time.monotonic() < deadline:
            if not spawned and last_sim_time(poses_path) > LATE_PROBE_AFTER:
                spawned = spawn(env, probe_model(*LATE_PROBE, PROBE_HEIGHT))
            time.sleep(0.5)
        timed_out = server.poll() is None
    finally:
        for process in (server, sub):
            Run.stop(process)
    log = re.sub(r'\x1b\[[0-9;]*m', '', log_path.read_text(errors='replace'))
    assert not timed_out, f'still running after {TIMEOUT} s\n{log[-3000:]}'
    samples = parse_pose_info(poses_path.read_text(errors='replace'))
    assert samples, f'nothing on pose/info\n{log[-3000:]}'
    assert spawned, f'{LATE_PROBE[0]} was not spawned\n{log[-3000:]}'
    return samples, log


def car_errors(samples, name):
    """The samples where a car's pose is not its trajectory's, and how many were compared."""
    loop, waypoints = CARS[name]
    wrong, compared = [], 0
    for t, poses in samples:
        if name not in poses or near_edge(loop, waypoints, t):
            continue
        compared += 1
        x, y, z, yaw, tilt = poses[name]
        ex, ey, ez, eyaw = trajectory_pose(loop, waypoints, t)
        if math.dist((x, y, z), (ex, ey, ez)) > POSITION_TOLERANCE or \
                abs(math.remainder(yaw - eyaw, 2 * math.pi)) > YAW_TOLERANCE or \
                tilt > YAW_TOLERANCE:
            wrong.append((round(t, 3), (x, y, z, yaw), (ex, ey, ez, eyaw)))
    return wrong, compared


@pytest.mark.parametrize('name', CARS)
def test_car_follows_its_waypoints(run, name):
    samples, log = run
    loop, waypoints = CARS[name]
    wrong, compared = car_errors(samples, name)
    end = waypoints[-1][0]
    # Samples over the whole run: past the trajectory's end (a second loop,
    # or holding the last waypoint), and on every segment of the first.
    times = [t for t, poses in samples if name in poses]
    assert max(times, default=0.0) > end + 2.0, \
        f'last sample at {max(times, default=None)} s\n{log[-3000:]}'
    for (t0, _), (t1, _) in zip(waypoints, waypoints[1:]):
        assert any(t0 < t < t1 for t in times), f'no sample between {t0} and {t1} s'
    assert compared > 100
    assert wrong == [], f'{len(wrong)} of {compared} poses off the trajectory: {wrong[:10]}'


def test_looping_car_starts_again_after_its_last_waypoint(run):
    samples, _ = run
    loop, waypoints = CARS['mover_turn']
    end = waypoints[-1][0]
    second = [(t, poses['mover_turn']) for t, poses in samples
              if 'mover_turn' in poses and end + 0.5 < t < end + 1.5]
    assert second, 'no samples in the second loop'
    # Back on the first segment, near the start, not at the last waypoint.
    for t, (x, y, *_) in second:
        assert y == pytest.approx(50.0, abs=POSITION_TOLERANCE), (t, x, y)
        assert x < 4.0, (t, x, y)


def last_pose(samples, name):
    return next((poses[name] for _, poses in reversed(samples) if name in poses), None)


def test_collision_moves_with_the_car(run):
    samples, log = run
    roof = last_pose(samples, ROOF_PROBE[0])
    late = last_pose(samples, LATE_PROBE[0])
    assert roof is not None and late is not None, log[-3000:]
    # The roof box fell to the ground when the car left: nothing of the car
    # is left at its start pose.
    assert roof[2] == pytest.approx(PROBE_HEIGHT / 2, abs=0.02), \
        f'{ROOF_PROBE[0]} rests at {roof[:3]}'
    # The late box rests on the car's roof where the car is now.
    assert late[:3] == pytest.approx((8.0, 0.0, CAR_SIZE[2] + PROBE_HEIGHT / 2), abs=0.02), \
        f'{LATE_PROBE[0]} rests at {late[:3]}'


def names_bad_car(line):
    return any(f'[{name}]' in line for name in BAD_CARS)


@pytest.mark.parametrize('name', BAD_CARS)
def test_bad_waypoints_are_reported_and_the_model_stays(run, name):
    samples, log = run
    waypoints, message = BAD_CARS[name]
    errors = [line for line in log.splitlines()
              if '[Err]' in line and '[citysim::WaypointMover]' in line and f'[{name}]' in line]
    assert len(errors) == 1, errors
    assert message in errors[0]
    pose = last_pose(samples, name)
    assert pose is not None
    assert pose[:3] == pytest.approx(waypoints[0][1][:3], abs=POSITION_TOLERANCE)


def test_no_other_errors(run):
    _, log = run
    errors = [line for line in log.splitlines()
              if 'Failed to load system plugin' in line or 'Segmentation fault' in line
              or ('[Err]' in line and not names_bad_car(line))]
    assert errors == []
