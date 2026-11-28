# A key press switches the stop lights (pilsbot/pilsbot_simulation#8).
#
# Two of the city's stop light posts, each in front of its own camera, with
# the TrafficLights system configured as in the worlds (`<key value model
# color>`), run headless. `ign topic` publishes key presses on
# /keyboard/keypress as the GUI's KeyPublisher does; the cameras must show
# the configured colour lit on both lights of each post (right_light at the
# pole, center_light over the road) and the other colours dark.
#
# The KeyPublisher sends Qt key codes (Q = 81), Classic's keyboard plugin and
# the worlds' config ASCII (q = 113): both must switch the lights.
#
# Needs the installed package (worlds, models, the system on the hook's plugin
# path) and Fuel's Stop Light Post in the cache or a network. Skipped like
# test_world_load: without `ign`, with PILSBOT_SKIP_GAZEBO_TESTS=1, or with
# `colcon test --ctest-args -LE gazebo`.
import os
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest
from test_world_config import hook_paths, TRAFFIC_LIGHTS
from test_world_load import (camera_model, empty_world, FUEL_HOST, fuel_cache, FUEL_MODELS,
                             fuel_reachable, gazebo_unavailable, MODELS, parse_images, Run,
                             save_ppm, uncached_fuel_models)

pytestmark = pytest.mark.skipif(gazebo_unavailable() is not None,
                                reason=str(gazebo_unavailable()))

WORLD = 'traffic_lights_test'
KEY_TOPIC = '/keyboard/keypress'
# Two posts, 100 m apart, each seen by its own camera from the side the
# lights face (-y), with both its lights in the image: center_light on the
# left (the arm reaches to -x), right_light on the right.
POSTS = {'stop_light_post_a': 0, 'stop_light_post_b': 100}
CAMERA_SIZE = (160, 120)
# Q lights post a red and post b green, A post a green and post b yellow.
KEYS = [(113, 'stop_light_post_a', 'red'), (113, 'stop_light_post_b', 'green'),
        (97, 'stop_light_post_a', 'green'), (97, 'stop_light_post_b', 'yellow')]
QT_KEY_Q = 81
ASCII_KEY_A = 97
# A lit light: the colour's channels bright, the others dark (an emissive
# sphere renders saturated). The lights render dark otherwise.
LIT = {'red': lambda r, g, b: r > 180 and g < 90 and b < 90,
       'yellow': lambda r, g, b: r > 180 and g > 180 and b < 90,
       'green': lambda r, g, b: g > 180 and r < 90 and b < 90}
MIN_LIT_PIXELS = 4      # per light (a sphere of 0.2 m, about 10 m away)
SWITCH_TIMEOUT = 60.0   # [s] wall time for a key press to show
REPUBLISH_EVERY = 5.0   # [s] `ign topic -p` may publish before discovery


def lit_pixels(image):
    """Per colour, the lit pixels of the image's left and right half (center and right light)."""
    width, height, data = image
    counts = {c: [0, 0] for c in LIT}
    for i in range(0, len(data), 3):
        r, g, b = data[i:i + 3]
        half = (i // 3) % width >= width // 2
        for colour, lit in LIT.items():
            if lit(r, g, b):
                counts[colour][half] += 1
    return counts


def shows(image, colour):
    """Whether both lights of the post show `colour` lit and no other colour."""
    counts = lit_pixels(image)
    return all(n >= MIN_LIT_PIXELS for n in counts[colour]) and \
        all(sum(n) == 0 for c, n in counts.items() if c != colour)


def world_with_posts(tmp_path):
    sdf, world, _ = empty_world(WORLD)
    plugin = ET.SubElement(world, 'plugin', filename=TRAFFIC_LIGHTS,
                           name='citysim::TrafficLights')
    for value, model, colour in KEYS:
        ET.SubElement(plugin, 'key', value=str(value), model=model, color=colour)
    cameras = {}
    for post, y in POSTS.items():
        include = ET.SubElement(world, 'include')
        ET.SubElement(include, 'name').text = post
        ET.SubElement(include, 'pose').text = f'0 {y} 0 0 0 0'
        ET.SubElement(include, 'static').text = 'true'
        ET.SubElement(include, 'uri').text = FUEL_MODELS + 'Stop light post'
        cameras[post] = f'citysim_test/{post}'
        world.append(camera_model(f'camera_{post}', f'-1 {y - 5} 4.8 0 0 1.5708', 1.1, 50,
                                  topic=cameras[post], size=CAMERA_SIZE))
    path = tmp_path / 'world.sdf'
    ET.ElementTree(sdf).write(path)
    return path, cameras


class KeyRun:
    """A headless Gazebo run whose cameras are watched while keys are pressed."""

    def __init__(self, world_sdf, tmp_path, cameras):
        self.env = dict(os.environ)
        self.env['IGN_PARTITION'] = self.env['GZ_PARTITION'] = f'citysim_test_{os.getpid()}_tl'
        self.env['IGN_GAZEBO_RESOURCE_PATH'] = os.pathsep.join(
            [str(MODELS)] + [p for p in [os.environ.get('IGN_GAZEBO_RESOURCE_PATH')] if p])
        self.env['IGN_GAZEBO_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(
            [str(p) for p in hook_paths('IGN_GAZEBO_SYSTEM_PLUGIN_PATH')] +
            [p for p in [os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH')] if p])
        self.tmp = tmp_path
        self.log_path = tmp_path / 'server.log'
        self.images_paths = {post: tmp_path / f'images_{post}.txt' for post in cameras}
        # Fortress renders a camera only while someone subscribes to it.
        self.processes = [self.start(['ign', 'topic', '-e', '-t', f'/{topic}'],
                                     self.images_paths[post])
                          for post, topic in cameras.items()]
        self.processes.append(self.start(
            ['ign', 'gazebo', '-s', '-r', '--headless-rendering', '-v', '3', str(world_sdf)],
            self.log_path))

    def start(self, cmd, output):
        return subprocess.Popen(cmd, env=self.env, stdout=open(output, 'wb'),
                                stderr=subprocess.STDOUT, start_new_session=True)

    def close(self):
        for process in reversed(self.processes):
            Run.stop(process)

    def last_image(self, post):
        images = parse_images(self.images_paths[post].read_text(errors='replace'))
        return (len(images), images[-1]) if images else (0, None)

    def wait_for_images(self, count, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if all(self.last_image(post)[0] >= count for post in self.images_paths):
                return True
            time.sleep(1.0)
        return False

    def press(self, key, expected, timeout=SWITCH_TIMEOUT):
        """Publish a key until every post shows its expected colour; the last images."""
        deadline = time.monotonic() + timeout
        published = 0.0
        while True:
            if time.monotonic() - published > REPUBLISH_EVERY:
                subprocess.run(['ign', 'topic', '-t', KEY_TOPIC, '-m', 'ignition.msgs.Int32',
                                '-p', f'data: {key}'], env=self.env, timeout=30, check=True)
                published = time.monotonic()
            images = {post: self.last_image(post)[1] for post in expected}
            if all(shows(images[post], colour) for post, colour in expected.items()) or \
                    time.monotonic() > deadline:
                return images
            time.sleep(1.0)

    def log(self):
        return self.log_path.read_text(errors='replace')


def test_key_presses_switch_the_stop_lights(tmp_path):
    missing = uncached_fuel_models(MODELS / 'stop_light' / 'model.sdf')
    if not (fuel_cache() / 'stop light post').is_dir():
        missing.append('Stop light post')
    if missing and not fuel_reachable():
        pytest.skip(f'{len(missing)} Fuel models are not in the cache ({fuel_cache()}) and '
                    f'{FUEL_HOST} is not reachable: {", ".join(missing)}')
    world_sdf, cameras = world_with_posts(tmp_path)
    run = KeyRun(world_sdf, tmp_path, cameras)
    try:
        assert run.wait_for_images(3, timeout=600 if missing else 120), \
            f'the cameras do not publish\n{run.log()[-3000:]}'
        before = {post: run.last_image(post)[1] for post in cameras}
        after_q = run.press(QT_KEY_Q, {'stop_light_post_a': 'red',
                                       'stop_light_post_b': 'green'})
        after_a = run.press(ASCII_KEY_A, {'stop_light_post_a': 'green',
                                          'stop_light_post_b': 'yellow'})
    finally:
        run.close()
    for name, images in [('before', before), ('q', after_q), ('a', after_a)]:
        for post, image in images.items():
            save_ppm(image, tmp_path / f'{name}_{post}.ppm')

    def summary(images):
        return {post: lit_pixels(image) for post, image in images.items()}

    # Off at the start: no key pressed, every light dark.
    assert all(sum(map(sum, lit_pixels(i).values())) == 0 for i in before.values()), \
        summary(before)
    assert shows(after_q['stop_light_post_a'], 'red'), summary(after_q)
    assert shows(after_q['stop_light_post_b'], 'green'), summary(after_q)
    assert shows(after_a['stop_light_post_a'], 'green'), summary(after_a)
    assert shows(after_a['stop_light_post_b'], 'yellow'), summary(after_a)
    errors = [line for line in run.log().splitlines() if 'Failed to load system plugin' in line
              or ('[Err]' in line and '[citysim::' in line)]
    assert errors == []
