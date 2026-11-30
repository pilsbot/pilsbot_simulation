# The named worlds of sim.launch.py (flat, citysim, citysim_block) all sit
# at the sim's site origin, Bremen Marktplatz (pilsbot/pilsbot_vscode_ws#41):
# ENU, x east, y north, heading 0. They load the systems that the robot's
# navsat and imu sensors (pilsbot_description) need to publish.
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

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


def test_every_named_world_is_checked():
    assert set(sim_launch.WORLDS) == {'flat', 'citysim', 'citysim_block'}
