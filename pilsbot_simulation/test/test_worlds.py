# The named worlds of sim.launch.py (flat, citysim, citysim_block) all sit
# at the sim's site origin, Bremen Marktplatz (pilsbot/pilsbot_vscode_ws#41):
# ENU, x east, y north, heading 0. They load the systems that the robot's
# navsat and imu sensors (pilsbot_description) need to publish. The flat
# world keeps the ground around its spawn point free
# (pilsbot/pilsbot_simulation#22).
import importlib.util
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import FLAT_CLEAR_RADIUS  # noqa: E402, I100

PACKAGE = Path(__file__).resolve().parents[1]

ORIGIN = {
    'surface_model': 'EARTH_WGS84',
    'world_frame_orientation': 'ENU',
    'latitude_deg': 53.0758,
    'longitude_deg': 8.8072,
    'elevation': 0.0,
    'heading_deg': 0.0,
}
SYSTEMS = {
    'ignition-gazebo-navsat-system': 'ignition::gazebo::systems::NavSat',
    'ignition-gazebo-imu-system': 'ignition::gazebo::systems::Imu',
}


def load_sim_launch():
    spec = importlib.util.spec_from_file_location(
        'sim_launch', PACKAGE / 'launch' / 'sim.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sim_launch = load_sim_launch()


def world_element(name):
    if name == 'flat':
        # The source tree's: what this change edits.
        path = PACKAGE / 'worlds' / 'flat.sdf'
    else:
        path, _ = sim_launch.resolve_world(name)
    [world] = ET.parse(path).getroot().iter('world')
    return world


@pytest.mark.parametrize('name', ['flat', 'citysim', 'citysim_block'])
def test_the_world_is_at_bremen_marktplatz_in_enu(name):
    coordinates = world_element(name).find('spherical_coordinates')

    assert coordinates is not None, f'{name}: no <spherical_coordinates>'
    found = {key: coordinates.findtext(key) for key in ORIGIN}
    for key, expected in ORIGIN.items():
        assert found[key] is not None, f'{name}: no <{key}>'
        if isinstance(expected, float):
            assert float(found[key]) == pytest.approx(expected, abs=1e-9), key
        else:
            assert found[key].strip() == expected, key


@pytest.mark.parametrize('name', ['flat', 'citysim', 'citysim_block'])
def test_the_world_loads_the_navsat_and_imu_systems(name):
    plugins = {plugin.get('filename'): plugin.get('name')
               for plugin in world_element(name).findall('plugin')}

    for filename, system in SYSTEMS.items():
        assert plugins.get(filename) == system, f'{name}: {filename} not loaded'


def planar_pose(element):
    """(x, y, yaw) of an element's <pose> (x y z roll pitch yaw), relative to its parent."""
    values = [float(v) for v in (element.findtext('pose') or '0 0 0 0 0 0').split()]
    return values[0], values[1], values[5]


def compose(parent, child):
    x, y, yaw = parent
    cx, cy, cyaw = child
    return (x + cx * math.cos(yaw) - cy * math.sin(yaw),
            y + cx * math.sin(yaw) + cy * math.cos(yaw), yaw + cyaw)


def collision_circles(world):
    """(model, x, y, radius): a circle in the ground plane around each collision."""
    circles = []
    for model in world.findall('model'):
        for link in model.findall('link'):
            link_pose = compose(planar_pose(model), planar_pose(link))
            for collision in link.findall('collision'):
                x, y, _ = compose(link_pose, planar_pose(collision))
                [shape] = list(collision.find('geometry'))
                if shape.tag == 'plane':
                    continue  # the ground
                if shape.tag == 'box':
                    sx, sy, _ = [float(v) for v in shape.findtext('size').split()]
                    radius = math.hypot(sx, sy) / 2
                elif shape.tag in ('cylinder', 'sphere'):
                    radius = float(shape.findtext('radius'))
                else:
                    raise AssertionError(f'{model.get("name")}: no footprint for <{shape.tag}>')
                circles.append((model.get('name'), x, y, radius))
    return circles


def test_the_flat_world_keeps_the_ground_around_the_spawn_point_free():
    # Routes on the flat world drove into its camera boxes, which looked like
    # a steering runaway (pilsbot/pilsbot_simulation#22).
    spawn_x, spawn_y = (float(sim_launch.FLAT_SPAWN[k]) for k in ('x', 'y'))

    for name, x, y, radius in collision_circles(world_element('flat')):
        clearance = math.hypot(x - spawn_x, y - spawn_y) - radius
        assert clearance >= FLAT_CLEAR_RADIUS, \
            f'{name} reaches within {clearance:.2f} m of the spawn point'


def test_every_named_world_is_checked():
    assert set(sim_launch.WORLDS) == {'flat', 'citysim', 'citysim_block'}
