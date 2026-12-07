"""Static checks of config/controller.yaml: it must match the C++ parameter struct exactly."""
import os
import re

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _yaml_params():
    with open(os.path.join(PKG, 'config', 'controller.yaml')) as f:
        data = yaml.safe_load(f)
    return data['obstacle_avoidance']['ros__parameters']


def _header_defaults():
    with open(os.path.join(PKG, 'include', 'ar_controller', 'avoidance_logic.hpp')) as f:
        text = f.read()
    body = text.split('struct ControllerParams')[1].split('\n};')[0]
    return {m.group(1): float(m.group(2))
            for m in re.finditer(r'double\s+(\w+)\{([0-9.]+)\}', body)}


def test_all_values_are_floats():
    # ROS 2 declares these parameters as double; an integer in YAML would be rejected at startup.
    for name, value in _yaml_params().items():
        assert isinstance(value, float), f'{name} must be written as a float, got {value!r}'


def test_yaml_keys_match_the_cpp_struct():
    params = _yaml_params()
    expected = set(_header_defaults()) | {'control_rate_hz'}
    assert set(params) == expected


def test_yaml_values_equal_the_cpp_defaults():
    params = _yaml_params()
    for name, default in _header_defaults().items():
        assert params[name] == default, f'{name}: yaml {params[name]} != header default {default}'
