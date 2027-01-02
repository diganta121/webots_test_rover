import os

import yaml

from rover_control.logic import DEFAULT_WATCHES

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'config', 'rover.yaml')


def load():
    with open(CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_every_node_section_exists():
    cfg = load()
    for node in ('drive_bridge', 'mechanism_bridge', 'cmd_vel_mux', 'hardware_monitor'):
        assert 'ros__parameters' in cfg[node]


def test_watch_lists_line_up_and_names_survive_yaml():
    p = load()['hardware_monitor']['ros__parameters']
    lengths = {len(p[k]) for k in ('watch_names', 'watch_topics', 'watch_types',
                                   'watch_max_age', 'watch_required', 'watch_kinds')}
    assert len(lengths) == 1
    assert 'ESP32 #1 Drive' in p['watch_names']          # '#' must not turn into a YAML comment
    assert 'ESP32 #2 Sensors/Servos' in p['watch_names']
    assert all(isinstance(a, float) for a in p['watch_max_age'])
    assert all(isinstance(r, bool) for r in p['watch_required'])
    assert set(p['watch_kinds']) <= {'status', 'topic'}


def test_yaml_matches_the_built_in_defaults():
    p = load()['hardware_monitor']['ros__parameters']
    names, topics, types, ages, required, kinds = (list(c) for c in zip(*DEFAULT_WATCHES))
    assert p['watch_names'] == names and p['watch_topics'] == topics and p['watch_types'] == types
    assert p['watch_max_age'] == [float(a) for a in ages]
    assert p['watch_required'] == required and p['watch_kinds'] == kinds


def test_drive_defaults_are_sane():
    p = load()['drive_bridge']['ros__parameters']
    assert len(p['encoder_signs']) == 4 and set(p['encoder_signs']) <= {-1, 1}
    assert 0 < p['max_pwm'] <= 255 and 0 <= p['min_pwm'] <= p['max_pwm']


def test_servo_limits_match_the_firmware_tables():
    """The bridge and the ESP32 #2 sketch must clamp to the same angles (the sketch is the hard limit)."""
    import re
    p = load()['mechanism_bridge']['ros__parameters']
    sketch = open(os.path.join(HERE, '..', '..', '..', '..', 'Rover_Esp32', 'ESP32_2_Sensors_Servos',
                               'ESP32_2_Sensors_Servos.ino'), encoding='utf-8').read()

    def table(name):
        m = re.search(r'%s\[5\]\s*=\s*\{([^}]*)\}' % name, sketch)
        return [float(v) for v in m.group(1).split(',')]

    assert p['servo_min_deg'] == table('MIN_DEG')
    assert p['servo_max_deg'] == table('MAX_DEG')
    assert p['home_deg'] == table('HOME_DEG')
    assert all(lo <= h <= hi for lo, h, hi in zip(p['servo_min_deg'], p['home_deg'], p['servo_max_deg']))
