#!/usr/bin/env python3
"""Convert the generated Classic simple_city.world to Fortress SDF.

Written in the spike (pilsbot/pilsbot_simulation#4), used once for the port
(pilsbot/pilsbot_simulation#7): the .sdf worlds are the source from then on.

Usage: classic_to_fortress.py <in.world> <fuel_models.json> <out.sdf> --name <world name>
                              [--crop x0 y0 x1 y1] [--step seconds] [--no-shadows]

What it changes (every Classic-only element found in the generated world):
  - Classic plugins (Joy, KeyboardGUI, TrafficLightsGUI, Bloom/LensFlare on
    the 'shaderbox') are removed; the Fortress ports replace them later.
  - Fortress world systems (physics, user commands, scene broadcaster,
    sensors with ogre2) are added. Physics step: --step (default 2 ms as
    Classic citysim). The full city costs DART ~7 ms of wall time per step
    whatever the step size, so the step size sets the real-time factor.
  - --no-shadows: the sun casts no shadows (+8 % real-time factor with the
    robot's cameras in the full city).
  - A <gui>: Fortress's default GUI plugins plus the KeyPublisher (keyboard
    to /keyboard/keypress), replacing Classic's Joy and KeyboardGUI.
  - <include> model://X -> Fuel URI of the OpenRobotics model (54 models);
    city_terrain, ocean, actor and the wrapper models stay model:// (this
    package).
  - <road> (Classic-only, not rendered by Fortress) -> static box visuals,
    no collision (as in Classic: roads were visual only).
  - OGRE material scripts -> plain colours / PBR albedo maps.
  - The gas station 'oldModel' (mesh + script) -> an <include>.
  - --crop keeps only what lies in the box (actors by their first waypoint).
"""
import json
import math
import sys
import xml.etree.ElementTree as ET

FUEL = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/'
# This package's models. powerplant: visual only; the jersey barrier: a Fuel
# mesh and a box collision; houses, fast food, gas station, dumpster and stop
# sign: Fuel meshes with PBR textures instead of OGRE material scripts, which
# render black on ogre2 (see their model.sdf).
LOCAL = {'city_terrain', 'ocean', 'actor', 'powerplant', 'drc_practice_orange_jersey_barrier',
         'house_1', 'house_2', 'house_3', 'fast_food', 'gas_station', 'dumpster', 'stop_sign'}
ACTOR_HIP_Z = 1.0
ASPHALT = FUEL + 'Asphalt Plane/3/files/materials/textures/tarmac.png'

SYSTEMS = [
    ('ignition-gazebo-physics-system', 'ignition::gazebo::systems::Physics', None),
    ('ignition-gazebo-user-commands-system', 'ignition::gazebo::systems::UserCommands', None),
    ('ignition-gazebo-scene-broadcaster-system',
     'ignition::gazebo::systems::SceneBroadcaster', None),
    ('ignition-gazebo-sensors-system', 'ignition::gazebo::systems::Sensors', 'ogre2'),
]


def sub(parent, tag, text=None, **attrib):
    e = ET.SubElement(parent, tag, attrib)
    if text is not None:
        e.text = text
    return e


def colour_material(parent, rgba):
    mat = sub(parent, 'material')
    sub(mat, 'ambient', rgba)
    sub(mat, 'diffuse', rgba)
    sub(mat, 'specular', '0.1 0.1 0.1 1')
    return mat


def pose_of(e):
    p = e.find('pose')
    if p is None or not p.text:
        return [0.0] * 6
    return [float(v) for v in p.text.split()]


def in_crop(xy, crop):
    if crop is None:
        return True
    return crop[0] <= xy[0] <= crop[2] and crop[1] <= xy[1] <= crop[3]


# Fortress's default GUI (ign-gazebo6 gui/gui.config) plus the KeyPublisher:
# a world's <gui> replaces the default config.
GUI = '''
<gui fullscreen="0">
  <plugin filename="MinimalScene" name="3D View">
    <ignition-gui>
      <title>3D View</title>
      <property type="bool" key="showTitleBar">false</property>
      <property type="string" key="state">docked</property>
    </ignition-gui>
    <engine>ogre2</engine>
    <scene>scene</scene>
    <ambient_light>0.4 0.4 0.4</ambient_light>
    <background_color>0.8 0.8 0.8</background_color>
    <camera_pose>-60 -1.8 15 0 0.35 0</camera_pose>
  </plugin>
  {floating}
  <plugin filename="WorldControl" name="World control">
    <ignition-gui>
      <title>World control</title>
      <property type="bool" key="showTitleBar">false</property>
      <property type="bool" key="resizable">false</property>
      <property type="double" key="height">72</property>
      <property type="double" key="width">121</property>
      <property type="double" key="z">1</property>
      <property type="string" key="state">floating</property>
      <anchors target="3D View">
        <line own="left" target="left"/>
        <line own="bottom" target="bottom"/>
      </anchors>
    </ignition-gui>
    <play_pause>true</play_pause>
    <step>true</step>
    <start_paused>true</start_paused>
    <use_event>true</use_event>
  </plugin>
  <plugin filename="WorldStats" name="World stats">
    <ignition-gui>
      <title>World stats</title>
      <property type="bool" key="showTitleBar">false</property>
      <property type="bool" key="resizable">false</property>
      <property type="double" key="height">110</property>
      <property type="double" key="width">290</property>
      <property type="double" key="z">1</property>
      <property type="string" key="state">floating</property>
      <anchors target="3D View">
        <line own="right" target="right"/>
        <line own="bottom" target="bottom"/>
      </anchors>
    </ignition-gui>
    <sim_time>true</sim_time>
    <real_time>true</real_time>
    <real_time_factor>true</real_time_factor>
    <iterations>true</iterations>
  </plugin>
  <plugin filename="ComponentInspector" name="Component inspector">
    <ignition-gui>
      <property type="bool" key="showTitleBar">false</property>
      <property type="string" key="state">docked</property>
    </ignition-gui>
  </plugin>
  <plugin filename="EntityTree" name="Entity tree">
    <ignition-gui>
      <property type="bool" key="showTitleBar">false</property>
      <property type="string" key="state">docked</property>
    </ignition-gui>
  </plugin>
</gui>'''
# Invisible helpers of the 3D view, and the KeyPublisher.
FLOATING = [
    'EntityContextMenuPlugin', 'GzSceneManager', 'InteractiveViewControl', 'CameraTracking',
    'MarkerManager', 'SelectEntities', 'Spawn', 'VisualizationCapabilities', 'KeyPublisher']


def gui():
    floating = ''.join(f'''
  <plugin filename="{name}" name="{name}">
    <ignition-gui>
      <property key="resizable" type="bool">false</property>
      <property key="width" type="double">5</property>
      <property key="height" type="double">5</property>
      <property key="state" type="string">floating</property>
      <property key="showTitleBar" type="bool">false</property>
    </ignition-gui>
  </plugin>''' for name in FLOATING)
    return ET.fromstring(GUI.replace('{floating}', floating))


def road_to_model(road, world, idx):
    width = float(road.find('width').text)
    pts = [[float(v) for v in p.text.split()] for p in road.findall('point')]
    residential = road.find('material/script/name') is not None
    model = ET.Element('model', name=road.get('name'))
    sub(model, 'static', 'true')
    link = sub(model, 'link', name='link')
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        z = a[2] - 0.005  # top face at the Classic road height
        vis = sub(link, 'visual', name=f'segment_{i}')
        sub(vis, 'pose', f'{(a[0] + b[0]) / 2} {(a[1] + b[1]) / 2} {z} 0 0 {yaw}')
        sub(vis, 'cast_shadows', 'false')
        geo = sub(sub(vis, 'geometry'), 'box')
        sub(geo, 'size', f'{length} {width} 0.01')
        # Gazebo/Residential was a lighter road texture; the others Gazebo/Road.
        colour_material(vis, '0.32 0.32 0.32 1' if residential else '0.22 0.22 0.22 1')
    return model


def main():
    src, fuel_json, out = sys.argv[1:4]
    crop = None
    step = '0.002'
    name = sys.argv[sys.argv.index('--name') + 1]
    if '--step' in sys.argv:
        step = sys.argv[sys.argv.index('--step') + 1]
    if '--crop' in sys.argv:
        i = sys.argv.index('--crop')
        crop = [float(v) for v in sys.argv[i + 1:i + 5]]
    fuel = json.load(open(fuel_json))
    tree = ET.parse(src)
    sdf = tree.getroot()
    sdf.set('version', '1.8')
    world = sdf.find('world')
    world.set('name', name)
    stats = {}

    def count(k):
        stats[k] = stats.get(k, 0) + 1

    for e in list(world):
        if e.tag == 'plugin' or e.tag == 'gui':
            world.remove(e)
            count('removed ' + e.tag)
    for e in list(world):
        if e.tag == 'model' and e.get('name') == 'shaderbox':
            world.remove(e)
            count('removed shaderbox (Bloom/LensFlare host)')

    # physics: Fortress default engine (DART)
    phys = world.find('physics')
    world.remove(phys)
    phys = ET.Element('physics', name=f'{float(step) * 1000:g}ms', type='ignored')
    sub(phys, 'max_step_size', step)
    sub(phys, 'real_time_factor', '1.0')
    insert_at = 0
    for i, (fn, name, engine) in enumerate(SYSTEMS):
        p = ET.Element('plugin', filename=fn, name=name)
        if engine:
            sub(p, 'render_engine', engine)
        world.insert(insert_at, p)
        insert_at += 1
    world.insert(insert_at, phys)
    world.insert(insert_at + 1, gui())

    if '--no-shadows' in sys.argv:
        world.find("light[@name='sun']/cast_shadows").text = 'false'
        count('sun: no shadows')

    scene = world.find('scene')
    sky = scene.find('sky')
    if sky is not None:
        scene.remove(sky)   # clouds are Classic-only; ogre2 <sky> is a GUI cost
        count('removed scene/sky (clouds)')

    for i, road in enumerate(world.findall('road')):
        world.remove(road)
        pts = [[float(v) for v in p.text.split()] for p in road.findall('point')]
        if crop is not None and not any(in_crop(p, crop) for p in pts):
            continue
        world.append(road_to_model(road, world, i))
        count('road -> box visuals')

    for inc in world.findall('include'):
        uri = inc.find('uri')
        name = uri.text.strip().replace('model://', '')
        x, y = pose_of(inc)[:2]
        if name not in ('city_terrain', 'ocean') and not in_crop((x, y), crop):
            world.remove(inc)
            count('cropped include')
            continue
        if name in LOCAL:
            count('include local ' + name)
            continue
        uri.text = FUEL + fuel[name]
        count('include fuel')
        if inc.find('static') is None:
            # Cinder blocks, cones, barrels, dumpsters, cardboard boxes and the
            # standing person are dynamic on Fuel: 24 mesh bodies resting on
            # the ground cost DART more than everything else (RTF 0.017 for
            # those alone). Scenery is static.
            st = ET.Element('static')
            st.text = 'true'
            inc.insert(list(inc).index(uri), st)
            count('include made static')

    # ogre2 takes the colour from <diffuse>; Classic's sidewalks set <ambient>
    # only and render black on Fortress.
    for mat in world.iter('material'):
        amb = mat.find('ambient')
        if amb is not None and mat.find('diffuse') is None and mat.find('script') is None:
            sub(mat, 'diffuse', ' '.join(amb.text.split()))
            count('material: diffuse from ambient')

    for m in world.findall('model'):
        name = m.get('name')
        x, y = pose_of(m)[:2]
        base = name.rsplit('_', 1)[0]
        if base == 'sidewalk':
            # pose 0 0: test the polyline points instead
            pts = [[float(v) for v in p.text.split()] for p in m.iter('point')]
            if crop is not None and not any(in_crop(p, crop) for p in pts):
                world.remove(m)
                count('cropped sidewalk')
            continue
        if not name.startswith('road_') and not in_crop((x, y), crop):
            world.remove(m)
            count('cropped model')
            continue
        if base == 'gas_station':
            idx = list(world).index(m)
            world.remove(m)
            inc = ET.Element('include')
            sub(inc, 'name', name)
            sub(inc, 'pose', m.find('pose').text)
            sub(inc, 'uri', 'model://gas_station')
            world.insert(idx, inc)
            count('gas_station oldModel -> include')
            continue
        for vis in m.iter('visual'):
            mat = vis.find('material')
            if mat is None or mat.find('script') is None:
                continue
            script = mat.find('script')
            mat.remove(script)
            if 'asphalt' in script.find('name').text:
                pbr = sub(sub(mat, 'pbr'), 'metal')
                sub(pbr, 'albedo_map', ASPHALT)
                sub(pbr, 'roughness', '0.9')
                sub(mat, 'diffuse', '1 1 1 1')
                count('asphalt script -> pbr albedo_map')

    for a in world.findall('actor'):
        inner = a.find('include')
        if inner is not None:
            # Classic animates models (here: 8 moving cars) as actors; Fortress
            # actors are skinned meshes only. A static car at the start pose
            # until a waypoint mover moves it (pilsbot/pilsbot_simulation#11).
            idx = list(world).index(a)
            world.remove(a)
            ap, ip = pose_of(a), pose_of(inner)
            c, s_ = math.cos(ap[5]), math.sin(ap[5])
            x = ap[0] + c * ip[0] - s_ * ip[1]
            y = ap[1] + s_ * ip[0] + c * ip[1]
            if not in_crop((x, y), crop):
                count('cropped car actor')
                continue
            inc = ET.Element('include')
            sub(inc, 'name', a.get('name'))
            sub(inc, 'pose', f'{x} {y} {ap[2] + ip[2]} 0 0 {ap[5] + ip[5]}')
            sub(inc, 'static', 'true')
            name = inner.find('uri').text.strip().replace('model://', '')
            sub(inc, 'uri', FUEL + fuel[name])
            world.insert(idx, inc)
            count('car actor -> static fuel include')
            continue
        for traj in a.iter('trajectory'):
            times = traj.findall('waypoint/time')
            if len({float(t.text) for t in times}) == 1:
                # The talking actors' trajectories last 0 s (both waypoints at
                # t = 100). Fortress's render thread then never returns from
                # the actor's first update (the sim stalls at the first sensor
                # frame). Same pose over 0..100 s instead.
                times[0].text = '0'
                count('zero-length actor trajectory -> 0..t')
        # Fortress places the trajectory relative to the actor's <pose>
        # (Classic: waypoints are world poses), and this skin's origin is the
        # hips, 1 m above the feet (Fortress's actor.sdf uses the same mesh
        # with z = 1.0). Classic's waypoints are at the sidewalk top.
        ap = a.find('pose')
        if ap is not None and a.find('script/trajectory') is not None:
            a.remove(ap)
            for wpp in a.iter('waypoint'):
                p = wpp.find('pose')
                v = p.text.split()
                v[2] = str(float(v[2]) + ACTOR_HIP_Z)
                p.text = ' '.join(v)
            count('actor: pose dropped, waypoints +hip height')
        wp = a.find('script/trajectory/waypoint/pose')
        xy = [float(v) for v in (wp.text if wp is not None else a.find('pose').text).split()][:2]
        if not in_crop(xy, crop):
            world.remove(a)
            count('cropped actor')
        else:
            count('actor')

    ET.indent(tree, '  ')
    with open(out, 'wb') as f:
        f.write(b'<?xml version="1.0" ?>\n<!-- Converted from the Classic simple_city.world by '
                b'tools/classic_to_fortress.py (in the git history).\n     This file is the '
                b'source now: edit it directly. -->\n')
        tree.write(f, encoding='utf-8', xml_declaration=False)
    for k, v in sorted(stats.items()):
        print(f'{v:5d}  {k}')


if __name__ == '__main__':
    main()
