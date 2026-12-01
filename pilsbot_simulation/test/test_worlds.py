# The named worlds of sim.launch.py (flat, citysim, citysim_block) all sit
# at the sim's site origin, Bremen Marktplatz (pilsbot/pilsbot_vscode_ws#41):
# ENU, x east, y north, heading 0. They load the systems that the robot's
# navsat and imu sensors (pilsbot_description) need to publish. The flat
# world keeps the ground around its spawn point free
# (pilsbot/pilsbot_simulation#22): every collision counts, also one in a
# nested model, and an <include>d model fails the check until it is resolved.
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
    pose = element.find('pose')
    if pose is not None and pose.get('relative_to') not in (None, ''):
        raise AssertionError(f'{element.tag} {element.get("name")}: a pose relative_to '
                             f'"{pose.get("relative_to")}" is not placed by this test')
    values = [float(v) for v in (pose.text if pose is not None else '0 0 0 0 0 0').split()]
    return values[0], values[1], values[5]


def compose(parent, child):
    x, y, yaw = parent
    cx, cy, cyaw = child
    return (x + cx * math.cos(yaw) - cy * math.sin(yaw),
            y + cx * math.sin(yaw) + cy * math.cos(yaw), yaw + cyaw)


def fail_on_includes(element, where):
    for include in element.findall('include'):
        raise AssertionError(f'{where}: <include> of {include.findtext("uri")} is not placed '
                             'by this test; resolve it here or list the model in the world')


def collision_circles(world):
    """(model, x, y, radius): a circle in the ground plane around each collision."""
    fail_on_includes(world, world.get('name'))
    circles = []

    def walk(model, parent, prefix):
        name = prefix + model.get('name')
        fail_on_includes(model, name)
        pose = compose(parent, planar_pose(model))
        for nested in model.findall('model'):
            walk(nested, pose, name + '::')
        for link in model.findall('link'):
            link_pose = compose(pose, planar_pose(link))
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
                    raise AssertionError(f'{name}: no footprint for <{shape.tag}>')
                circles.append((name, x, y, radius))

    for model in world.findall('model'):
        walk(model, (0.0, 0.0, 0.0), '')
    return circles


def assert_clear_around(world, x0, y0, radius):
    """Fail if any collision of the world reaches within radius [m] of (x0, y0)."""
    for name, x, y, extent in collision_circles(world):
        clearance = math.hypot(x - x0, y - y0) - extent
        assert clearance >= radius, f'{name} reaches within {clearance:.2f} m of the spawn point'


def test_the_flat_world_keeps_the_ground_around_the_spawn_point_free():
    # Routes on the flat world drove into its camera boxes, which looked like
    # a steering runaway (pilsbot/pilsbot_simulation#22).
    spawn_x, spawn_y = (float(sim_launch.FLAT_SPAWN[k]) for k in ('x', 'y'))

    assert_clear_around(world_element('flat'), spawn_x, spawn_y, FLAT_CLEAR_RADIUS)


# collision_circles() itself, on small worlds: every collision counts, also
# one in a nested model, and what it cannot place fails the test instead of
# passing unseen (an <include>d model, a pose relative to a named frame, a
# mesh).
def world_of(body):
    return ET.fromstring(f'<sdf version="1.8"><world name="w">{body}</world></sdf>').find('world')


GROUND = ('<model name="ground_plane"><static>true</static><link name="link">'
          '<collision name="c"><geometry><plane><normal>0 0 1</normal></plane></geometry>'
          '</collision></link></model>')


def box(name, pose, size='2 2 2', link_pose='0 0 0 0 0 0'):
    return (f'<model name="{name}"><static>true</static><pose>{pose}</pose>'
            f'<link name="link"><pose>{link_pose}</pose><collision name="c"><geometry>'
            f'<box><size>{size}</size></box></geometry></collision></link></model>')


def test_a_box_is_a_circle_around_its_footprint_and_the_ground_is_left_out():
    world = world_of(GROUND + box('b', '3 4 1 0 0 0.3', size='2 4 2'))

    [(name, x, y, radius)] = collision_circles(world)

    assert name == 'b'
    assert (x, y) == pytest.approx((3, 4))
    assert radius == pytest.approx(math.hypot(2, 4) / 2)


def test_the_poses_of_model_link_and_collision_compose():
    world = world_of(box('b', '10 0 0 0 0 1.5707963267948966', link_pose='0 1 0 0 0 0'))

    [(_, x, y, _)] = collision_circles(world)

    assert (x, y) == pytest.approx((9, 0))


def test_a_nested_models_collisions_count_where_the_nesting_puts_them():
    world = world_of('<model name="outer"><pose>10 0 0 0 0 1.5707963267948966</pose>'
                     + box('inner', '2 0 0 0 0 0', link_pose='0 1 0 0 0 0').replace(
                         '<static>true</static>', '')
                     + '</model>')

    [(name, x, y, radius)] = collision_circles(world)

    assert name == 'outer::inner'
    assert (x, y) == pytest.approx((9, 2))
    assert radius == pytest.approx(math.sqrt(2))


def test_a_nested_obstacle_near_the_spawn_point_fails_the_free_area():
    world = world_of(GROUND + '<model name="crowd">' + box('box_near', '5 0 1 0 0 0') +
                     '</model>')

    with pytest.raises(AssertionError, match='crowd::box_near reaches within 3.59 m'):
        assert_clear_around(world, 0.0, 0.0, FLAT_CLEAR_RADIUS)


@pytest.mark.parametrize('body', [
    '<include><uri>model://construction_cone</uri><pose>5 0 0 0 0 0</pose></include>',
    '<model name="m"><include><uri>model://construction_cone</uri></include></model>',
], ids=['in the world', 'in a model'])
def test_an_included_model_fails_instead_of_passing_unseen(body):
    with pytest.raises(AssertionError, match='construction_cone'):
        collision_circles(world_of(GROUND + body))


@pytest.mark.parametrize('body', [
    box('b', '5 0 1 0 0 0').replace('<pose>', '<pose relative_to="f">', 1),
    box('b', '5 0 1 0 0 0', link_pose='0 0 0 0 0 0').replace(
        '<link name="link"><pose>', '<link name="link"><pose relative_to="f">'),
], ids=['model', 'link'])
def test_a_pose_relative_to_a_named_frame_fails(body):
    with pytest.raises(AssertionError, match='relative_to'):
        collision_circles(world_of(body))


def test_a_shape_without_a_footprint_fails():
    world = world_of('<model name="m"><link name="l"><collision name="c"><geometry>'
                     '<mesh><uri>model://m/mesh.dae</uri></mesh></geometry></collision>'
                     '</link></model>')

    with pytest.raises(AssertionError, match='no footprint for <mesh>'):
        collision_circles(world)


def test_every_named_world_is_checked():
    assert set(sim_launch.WORLDS) == {'flat', 'citysim', 'citysim_block'}
