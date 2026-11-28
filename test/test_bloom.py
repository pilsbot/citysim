# Bloom on the sensor cameras (pilsbot/pilsbot_simulation#9).
#
# A camera looks at a black wall with two boxes in front of it: a bright one
# (emissive white) in the middle and a dim one (emissive dark grey, below the
# bright pass's threshold) in a corner, far from it. The world has citysim's
# systems, scene and sun. Headless runs with the citysim::Bloom system and
# without it; the last image of each run is compared:
#
# - without bloom, the wall around the bright box is black;
# - with bloom, a halo: the wall next to the bright box is brighter;
# - with bloom, the dim box and the wall far from the bright box are as they
#   were (bloom adds the blurred bright parts, it does not change the rest);
# - a higher <blur_weight> gives a brighter halo;
# - a camera spawned while the world runs gets bloom too (the robot's cameras
#   come with the robot, after the world started).
#
# The headless sensor images have no sky and no sun disk, so a bright box
# stands in for the sun of Classic's test scenes.
#
# The GUI plugin for the GUI's camera only gets a load check: `ign gui` with
# it alone, offscreen (Qt's offscreen platform; GTK still wants a display, so
# it is skipped without DISPLAY). Rendering the GUI's camera needs a window.
#
# Needs the installed package (the system on the hook's plugin path), no Fuel.
# Skipped like test_world_load: without `ign`, with PILSBOT_SKIP_GAZEBO_TESTS=1,
# or with `colcon test --ctest-args -LE gazebo`.
import os
import re
import subprocess
import xml.etree.ElementTree as ET

import pytest
from test_world_config import BLOOM, BLOOM_GUI, hook_paths
from test_world_load import (camera_model, CAMERA_TOPIC, empty_world, gazebo_unavailable,
                             grey_levels, Run, run_env, save_ppm)

pytestmark = pytest.mark.skipif(gazebo_unavailable() is not None,
                                reason=str(gazebo_unavailable()))

WORLD = 'bloom_test'
SIZE = (160, 120)
# The camera at 1 m height looks along +x (horizontal field of view 1 rad):
# at x = 4 the image spans y -2.2..2.2, z -0.6..2.6.
CAMERA_POSE = '0 0 1 0 0 0'
FOV = 1.0
# (name, pose, size, emissive): the bright box covers the middle of the image
# (about 36 x 36 px), the dim box a strip at the left edge (about 12 x 30 px),
# more than FAR px away from it.
WALL = ('wall', '5 0 1 0 0 0', '0.1 20 20', '0 0 0 1')
BRIGHT = ('bright_box', '4 0 1 0 0 0', '0.1 1 1', '1 1 1 1')
DIM = ('dim_box', '4 2.0 1.9 0 0 0', '0.1 0.3 0.8', '0.05 0.05 0.05 1')

BRIGHT_LEVEL = 250   # the bright box's pixels, without bloom
BLACK_LEVEL = 10     # the wall's, without bloom
HALO = (2, 6)        # [px] the halo ring around the bright box, from its edge
FAR = 45             # [px] farther than this from the bright box: no bloom
MIN_HALO_GAIN = 8.0  # grey levels the ring gains with Classic's weights
MAX_FAR_CHANGE = 3.0  # grey levels a pixel far from the bright box may change
TIMEOUT = 300        # [s] per run


def box(name, pose, size, emissive):
    """A static box with an unlit (black diffuse) material and an emissive colour."""
    return ET.fromstring(f'''
<model name="{name}">
  <static>true</static>
  <pose>{pose}</pose>
  <link name="link">
    <visual name="visual">
      <geometry><box><size>{size}</size></box></geometry>
      <material>
        <ambient>0 0 0 1</ambient>
        <diffuse>0 0 0 1</diffuse>
        <specular>0 0 0 1</specular>
        <emissive>{emissive}</emissive>
      </material>
    </visual>
  </link>
</model>''')


# Another camera, there from the start, for the run that spawns the test's
# camera later: it looks at the wall beside the boxes.
EARLY_TOPIC = 'citysim_test/early_camera'
EARLY_POSE = '0 -3 1 0 0 -0.5'


def watching_camera():
    return camera_model('camera', CAMERA_POSE, FOV, 20, size=SIZE)


def bloom_world(tmp_path, weights=None, spawn_later=False):
    """The test world, with the Bloom system and these weights, or without it (None).

    With spawn_later, the test's camera is not in it, another camera is.
    """
    sdf, world, _ = empty_world(WORLD)
    if weights is not None:
        plugin = ET.SubElement(world, 'plugin', filename=BLOOM, name='citysim::Bloom')
        for name, value in weights.items():
            ET.SubElement(plugin, name).text = str(value)
    for spec in (WALL, BRIGHT, DIM):
        world.append(box(*spec))
    if spawn_later:
        world.append(camera_model('early_camera', EARLY_POSE, FOV, 20, topic=EARLY_TOPIC,
                                  size=SIZE))
    else:
        world.append(watching_camera())
    path = tmp_path / 'world.sdf'
    ET.ElementTree(sdf).write(path)
    return path


def spawn_test_camera(run):
    """Spawn the test's camera into the running world; True once it is."""
    model = ET.tostring(watching_camera(), encoding='unicode')
    sdf = f"<sdf version='1.8'>{model}</sdf>".replace('\n', ' ').replace('"', "'")
    result = subprocess.run(
        ['ign', 'service', '-s', f'/world/{WORLD}/create', '--reqtype',
         'ignition.msgs.EntityFactory', '--reptype', 'ignition.msgs.Boolean',
         '--timeout', '5000', '--req', f'sdf: "{sdf}"'],
        env=run.env, capture_output=True, text=True, timeout=30)
    return 'data: true' in result.stdout


def last_image(tmp_path, name, weights, spawn_later=False):
    run_dir = tmp_path / name
    run_dir.mkdir()
    if spawn_later:
        run = Run(bloom_world(run_dir, weights, spawn_later=True), WORLD, run_dir,
                  timeout=TIMEOUT, on_running=spawn_test_camera,
                  cameras=(CAMERA_TOPIC, EARLY_TOPIC))
        assert run.models, f'the camera was not spawned\n{run.tail()}'
    else:
        run = Run(bloom_world(run_dir, weights), WORLD, run_dir, timeout=TIMEOUT)
    run.check_ran()
    assert run.log_errors() == [], run.tail()
    image = run.images()[-1]
    save_ppm(image, tmp_path / f'{name}.ppm')
    return grey_levels(image)


def distances(mask, width, height):
    """Per pixel, the chessboard distance [px] to the nearest pixel of the mask."""
    big = width + height
    dist = [0 if m else big for m in mask]
    # Two passes of a chamfer transform with unit steps (8-neighbourhood).
    for order in (range(len(dist)), range(len(dist) - 1, -1, -1)):
        step = 1 if order.step == 1 else -1
        for i in order:
            x, y = i % width, i // width
            for dx, dy in ((-step, 0), (-step, -step), (0, -step), (step, -step)):
                nx, ny = x + dx, y + dy
                if 0 <= nx < width and 0 <= ny < height:
                    dist[i] = min(dist[i], dist[ny * width + nx] + 1)
    return dist


def mean(values):
    return sum(values) / len(values)


@pytest.fixture(scope='module')
def images(tmp_path_factory):
    tmp_path = tmp_path_factory.mktemp('bloom')
    return {
        'off': last_image(tmp_path, 'off', None),
        'on': last_image(tmp_path, 'on', {'original_image_weight': 1.0, 'blur_weight': 0.2}),
        'strong': last_image(tmp_path, 'strong',
                             {'original_image_weight': 1.0, 'blur_weight': 0.6}),
        'later': last_image(tmp_path, 'later',
                            {'original_image_weight': 1.0, 'blur_weight': 0.2},
                            spawn_later=True),
    }


@pytest.fixture(scope='module')
def regions(images):
    """Pixel indices of the bright box, the halo ring around it and the far wall."""
    off = images['off']
    bright = [g >= BRIGHT_LEVEL for g in off]
    assert 300 < sum(bright) < len(off) / 4, f'{sum(bright)} bright pixels without bloom'
    dist = distances(bright, *SIZE)
    return {
        'bright': [i for i, b in enumerate(bright) if b],
        'halo': [i for i, d in enumerate(dist) if HALO[0] <= d <= HALO[1]],
        'far': [i for i, d in enumerate(dist) if d > FAR],
    }


def levels(image, pixels):
    return [image[i] for i in pixels]


def test_without_bloom_the_wall_around_the_bright_box_is_black(images, regions):
    halo = levels(images['off'], regions['halo'])
    assert max(halo) < BLACK_LEVEL, f'halo without bloom: max {max(halo):.1f}'


def test_bloom_puts_a_halo_around_the_bright_box(images, regions):
    gain = mean(levels(images['on'], regions['halo'])) - mean(levels(images['off'],
                                                                     regions['halo']))
    assert gain >= MIN_HALO_GAIN, f'the halo gains {gain:.1f} grey levels'


def test_bloom_keeps_the_bright_box_bright(images, regions):
    assert min(levels(images['on'], regions['bright'])) >= BRIGHT_LEVEL


def test_bloom_leaves_what_is_far_from_bright_parts_as_it_was(images, regions):
    # The dim box is there: dark grey, below the bright pass's threshold.
    off, on = images['off'], images['on']
    dim = [i for i in regions['far'] if 30 <= off[i] <= 100]
    assert len(dim) > 100, f'{len(dim)} pixels of the dim box'
    changes = [abs(on[i] - off[i]) for i in regions['far']]
    assert max(changes) <= MAX_FAR_CHANGE, \
        f'far from the bright box, a pixel changed by {max(changes):.1f} grey levels'


def test_a_higher_blur_weight_gives_a_brighter_halo(images, regions):
    def gain(name):
        return mean(levels(images[name], regions['halo'])) - mean(levels(images['off'],
                                                                         regions['halo']))
    assert gain('strong') > 1.5 * gain('on'), \
        f'halo gain {gain("strong"):.1f} with blur_weight 0.6, {gain("on"):.1f} with 0.2'


def test_a_camera_spawned_later_gets_bloom(images, regions):
    def gain(name):
        return mean(levels(images[name], regions['halo'])) - mean(levels(images['off'],
                                                                         regions['halo']))
    assert gain('later') == pytest.approx(gain('on'), abs=1.0), \
        f'halo gain {gain("later"):.1f} on the spawned camera, {gain("on"):.1f} on one ' \
        'there from the start'


GUI_CONFIG = f'''<?xml version="1.0"?>
<window><width>200</width><height>200</height></window>
<plugin filename="{BLOOM_GUI}" name="Bloom">
  <ignition-gui>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </ignition-gui>
  <original_image_weight>1.0</original_image_weight>
  <blur_weight>0.2</blur_weight>
</plugin>
'''


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='ign gui needs a display (GTK)')
def test_gui_plugin_loads(tmp_path):
    config = tmp_path / 'gui.config'
    config.write_text(GUI_CONFIG)
    env = run_env('gui')
    env['QT_QPA_PLATFORM'] = 'offscreen'
    env['IGN_GUI_PLUGIN_PATH'] = os.pathsep.join(
        [str(p) for p in hook_paths('IGN_GUI_PLUGIN_PATH')] +
        [p for p in [os.environ.get('IGN_GUI_PLUGIN_PATH')] if p])
    log_path = tmp_path / 'gui.log'
    process = subprocess.Popen(['ign', 'gui', '-v', '4', '-c', str(config)], env=env,
                               stdout=open(log_path, 'wb'), stderr=subprocess.STDOUT,
                               start_new_session=True)
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass
    finally:
        Run.stop(process)
    # Without the terminal colours, which split the messages.
    log = re.sub(r'\x1b\[[0-9;]*m', '', log_path.read_text(errors='replace'))
    assert f'Loaded plugin [{BLOOM_GUI}]' in log, log
    assert [line for line in log.splitlines() if '[Err]' in line] == []
