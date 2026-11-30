#!/usr/bin/env python3
"""Fold a world's static models into one static model with one link.

Fortress's step costs grow with the number of entities: every step,
SimulationRunner::ProcessRecreateEntitiesRemove walks all of them, and the
Physics system's pose updates scan by entity too (README, Fortress port).
simple_city has about 640 static models, each a model and a link entity with
its visuals and collisions. Folded into one link they keep their visuals and
collisions (with the same world poses, materials and surfaces) but lose
about 1300 entities, which makes the full city with the robot and its cameras
run at real time instead of 0.87.

A model stays as it is when something needs it as a model: it is not static,
it has plugins (the WaypointMover's cars), joints, nested models or
includes, a link holds more than visuals and collisions (lights, sensors),
or a world plugin names it (the TrafficLights system's stop light posts).
Actors, lights and the world's own settings stay too.

Included models are read from this package's models (model://) and from the
Fuel cache, so every Fuel model of the world must be in the cache: load the
world once. A Fuel include without a version takes the newest cached one,
and the output names it, so the merged world does not change when Fuel
publishes a new version. Relative URIs inside a model become absolute, Fuel
URIs get the owner's spelling of the source world (the cache writes it in
lower case), and OGRE material scripts are dropped (ogre2 ignores them).

Usage: merge_static_models.py <source world> <output world> <models directory>
"""
import copy
import math
import os
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

FUEL_HOST = 'fuel.gazebosim.org'
FUEL_MODELS = f'https://{FUEL_HOST}/1.0/OpenRobotics/models/'
MERGED = 'static_scenery'
# What a link may hold to be folded: anything else (light, sensor, particle
# emitter, ...) needs the link entity.
LINK_CHILDREN = {'visual', 'collision', 'pose', 'inertial', 'self_collide', 'gravity',
                 'kinematic', 'enable_wind', 'must_be_base_link'}
MODEL_CHILDREN = {'link', 'static', 'pose', 'allow_auto_disable', 'self_collide'}


def fuel_cache():
    default = Path.home() / '.ignition' / 'fuel'
    return Path(os.environ.get('IGN_FUEL_CACHE_PATH', default)) / FUEL_HOST


# --- poses -------------------------------------------------------------------

def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(pose):
    """4x4 transform of an SDF <pose> element (None: identity)."""
    text = pose.text.strip() if pose is not None and pose.text else ''
    if pose is not None and pose.get('relative_to'):
        raise ValueError(f'pose relative_to="{pose.get("relative_to")}" is not supported')
    x, y, z, roll, pitch, yaw = map(float, text.split()) if text else (0.0,) * 6
    if pose is not None and pose.get('degrees') == 'true':
        roll, pitch, yaw = map(math.radians, (roll, pitch, yaw))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # SDF: fixed axes x, y, z, so R = Rz(yaw) Ry(pitch) Rx(roll).
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
            [-sp, cp * sr, cp * cr, z],
            [0.0, 0.0, 0.0, 1.0]]


def pose_text(m):
    pitch = -math.asin(max(-1.0, min(1.0, m[2][0])))
    if abs(m[2][0]) < 1 - 1e-9:
        roll, yaw = math.atan2(m[2][1], m[2][2]), math.atan2(m[1][0], m[0][0])
    else:   # gimbal lock: all of the rotation about z in yaw
        roll, yaw = 0.0, math.atan2(-m[0][1], m[1][1])

    def number(v):
        v = round(v, 6)
        return '0' if v == 0 else f'{v:.6g}'
    return ' '.join(number(v) for v in (m[0][3], m[1][3], m[2][3], roll, pitch, yaw))


# --- models ------------------------------------------------------------------

def model_source(uri, models_dir):
    """(model.sdf path, base URI of its files) of an <include>'s URI."""
    if uri.startswith('model://'):
        name = uri[len('model://'):].strip('/')
        return Path(models_dir) / name / 'model.sdf', f'model://{name}'
    m = re.fullmatch(r'https://fuel\.gazebosim\.org/1\.0/([^/]+)/models/([^/]+)(?:/(\d+))?/?', uri)
    if not m:
        raise ValueError(f'unsupported include URI {uri}')
    owner, name, version = m.groups()
    directory = fuel_cache() / owner.lower() / 'models' / name.lower()
    versions = sorted((p.name for p in directory.glob('*') if p.name.isdigit()), key=int)
    if not versions or (version and version not in versions):
        raise LookupError(name)
    version = version or versions[-1]
    return directory / version / 'model.sdf', f'https://{FUEL_HOST}/1.0/{owner}/models/{name}/{version}/files'


def merge_problem(model, named):
    """Why a model must stay a model, or None."""
    if model.findtext('static', '').strip() not in ('true', '1'):
        return 'not static'
    if model.get('name') in named:
        return 'named by a world plugin'
    extra = {c.tag for c in model} - MODEL_CHILDREN
    if extra:
        return f'has {", ".join(sorted(extra))}'
    for link in model.findall('link'):
        extra = {c.tag for c in link} - LINK_CHILDREN
        if extra:
            return f'link {link.get("name")} has {", ".join(sorted(extra))}'
    return None


def absolute_uris(element, base):
    for uri in element.iter('uri'):
        text = uri.text.strip()
        if '://' not in text and not text.startswith('/'):
            uri.text = f'{base}/{text}'
        else:
            # The Fuel cache writes owners in lower case.
            uri.text = re.sub(r'^https://fuel\.gazebosim\.org/1\.0/openrobotics/models/',
                              FUEL_MODELS, text)


def fold(model, model_pose, base, prefix, link):
    for source_link in model.findall('link'):
        link_pose = matmul(model_pose, transform(source_link.find('pose')))
        for element in source_link:
            if element.tag not in ('visual', 'collision'):
                continue
            element = copy.deepcopy(element)
            pose = matmul(link_pose, transform(element.find('pose')))
            for p in element.findall('pose'):
                element.remove(p)
            ET.SubElement(element, 'pose').text = pose_text(pose)
            element[:] = [element[-1]] + list(element[:-1])   # pose first
            for material in element.iter('material'):
                for script in material.findall('script'):
                    material.remove(script)
            if base:
                absolute_uris(element, base)
            element.set('name', f'{prefix}__{source_link.get("name")}__{element.get("name")}')
            link.append(element)


def names_in_world_plugins(world):
    """Every attribute value and text inside the world's plugins."""
    named = set()
    for plugin in world.findall('plugin'):
        for element in plugin.iter():
            named.update(element.attrib.values())
            if element.text and element.text.strip():
                named.add(element.text.strip())
    return named


def merge(source, models_dir):
    """The merged world's XML text and {kept model: reason}."""
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    named = names_in_world_plugins(world)
    merged = ET.Element('model', name=MERGED)
    ET.SubElement(merged, 'static').text = 'true'
    link = ET.SubElement(merged, 'link', name='link')
    kept, missing = {}, []
    position = None
    for index, element in enumerate(list(world)):
        if element.tag == 'include':
            name = element.findtext('name', '').strip()
            try:
                path, base = model_source(element.findtext('uri').strip(), models_dir)
            except LookupError as error:
                missing.append(str(error))
                continue
            model = ET.parse(path).getroot().find('model')
            model.set('name', name or model.get('name'))
            if element.find('static') is not None:
                static = model.find('static')
                if static is None:
                    static = ET.SubElement(model, 'static')
                static.text = element.findtext('static')
            extra = {c.tag for c in element} - {'name', 'uri', 'pose', 'static'}
            problem = (f'include has {", ".join(sorted(extra))}' if extra
                       else merge_problem(model, named))
            pose = matmul(transform(element.find('pose')), transform(model.find('pose')))
        elif element.tag == 'model':
            model, base = element, None
            problem = merge_problem(model, named)
            pose = transform(model.find('pose'))
        else:
            continue
        if problem:
            kept[model.get('name')] = problem
            continue
        fold(model, pose, base, model.get('name'), link)
        world.remove(element)
        position = index if position is None else position
    if missing:
        raise SystemExit('Fuel models not in the cache (' + str(fuel_cache()) + '), load the '
                         'world once to download them: ' + ', '.join(sorted(set(missing))))
    # Where the first folded model was, so the world reads in the same order.
    world.insert(position or len(world), merged)
    ET.indent(tree, space='  ')
    header = (f'<?xml version="1.0"?>\n'
              f'<!-- Generated from {Path(source).name} by tools/merge_static_models.py: '
              f'its static models\n     folded into the model {MERGED} (README, Fortress '
              f'port). Edit {Path(source).name}\n     and run the tool again; '
              f'test_world_config checks that this file is up to date. -->\n')
    return header + ET.tostring(tree.getroot(), encoding='unicode') + '\n', kept


def main(argv):
    if len(argv) != 4:
        raise SystemExit(__doc__)
    text, kept = merge(argv[1], argv[3])
    Path(argv[2]).write_text(text)
    print(f'{argv[2]}: {len(kept)} models kept', file=sys.stderr)
    for name, reason in sorted(kept.items()):
        print(f'  {name}: {reason}', file=sys.stderr)


if __name__ == '__main__':
    main(sys.argv)
