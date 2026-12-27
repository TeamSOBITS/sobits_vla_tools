"""config/keyboard_joy.yaml: the keys of sobits_teleop plus the recording keys."""

import os

import pytest
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def _load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def _dualshock4():
    params = _load(os.path.join(CONFIG, 'gamepad_config.yaml'))['/**']['ros__parameters']
    return params['gamepad']['dualshock4']['button_mapping']


def _index(axis, value):
    return -axis if value > 0 else -(100 + axis)


def test_recording_keys_match_the_gamepad_mapping():
    axes = _load(os.path.join(CONFIG, 'keyboard_joy.yaml'))['axes']
    keys = {k: _index(*axes[k][:2]) for k in 'tgb'}
    mapping = _dualshock4()
    assert keys == {'t': mapping['collection']['record'], 'g': mapping['collection']['save'],
                    'b': mapping['collection']['reset']}
    assert (keys['t'], keys['b']) == (mapping['deploy']['play'], mapping['deploy']['reset'])


def test_robot_keys_are_those_of_sobits_teleop():
    packages = pytest.importorskip('ament_index_python.packages')
    try:
        share = packages.get_package_share_directory('sobits_teleop')
    except packages.PackageNotFoundError:
        pytest.skip('sobits_teleop is not installed')
    path = os.path.join(share, 'config', 'keyboard_joy.yaml')
    if not os.path.exists(path):
        pytest.skip('this sobits_teleop has no keyboard_joy.yaml')
    ours = _load(os.path.join(CONFIG, 'keyboard_joy.yaml'))
    for key in 'tgb':
        del ours['axes'][key]
    assert ours == _load(path)
