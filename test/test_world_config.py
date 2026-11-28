# Static checks of the citysim worlds' SDF (no Gazebo needed).
#
# They pin the decisions of the Fortress port (pilsbot/pilsbot_simulation#7)
# that a load test cannot see: the physics step, the full city's sun without
# shadows, the GUI config and that nothing of Gazebo Classic is left.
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


def world_of(name):
    return ET.parse(WORLDS[name]).getroot().find('world')


def sdf_files():
    """Every world and model SDF of the package."""
    return list(WORLDS.values()) + sorted(MODELS.glob('*/model.sdf'))


@pytest.mark.parametrize('name', WORLDS)
def test_world_name(name):
    assert world_of(name).get('name') == name


@pytest.mark.parametrize('name', WORLDS)
def test_physics_step_is_2ms(name):
    # As Classic citysim. The full city costs ~7 ms of wall time per step
    # whatever the step size, so a 1 ms step halves the real-time factor.
    physics = world_of(name).findall('physics')
    assert len(physics) == 1
    assert float(physics[0].find('max_step_size').text) == pytest.approx(0.002)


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
def test_gui_is_fortress_default_plus_key_publisher(name):
    # A world's <gui> replaces Fortress's default GUI config, so it lists the
    # defaults along with the KeyPublisher (keyboard to /keyboard/keypress).
    gui = world_of(name).find('gui')
    assert gui is not None
    plugins = [p.get('filename') for p in gui.findall('plugin')]
    assert len(plugins) == len(set(plugins))
    assert sorted(set(plugins) ^ (FORTRESS_GUI_DEFAULTS | {'KeyPublisher'})) == []


@pytest.mark.skipif(not FORTRESS_GUI_CONFIG.is_file(),
                    reason=f'{FORTRESS_GUI_CONFIG} is not installed')
def test_fortress_gui_defaults_are_those_of_the_installed_fortress():
    installed = set(re.findall(r'<plugin\s+filename="([^"]+)"',
                               FORTRESS_GUI_CONFIG.read_text()))
    assert installed == FORTRESS_GUI_DEFAULTS


@pytest.mark.parametrize('name', WORLDS)
def test_world_systems_are_fortress_systems(name):
    for plugin in world_of(name).findall('plugin'):
        assert plugin.get('filename').startswith('ignition-gazebo-'), plugin.get('filename')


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
