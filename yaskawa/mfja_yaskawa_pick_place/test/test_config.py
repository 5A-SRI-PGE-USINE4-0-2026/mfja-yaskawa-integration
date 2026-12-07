import copy
from pathlib import Path

import pytest
import yaml

from mfja_yaskawa_pick_place.config import check_config, load_config

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'table_a_b.yaml'


def raw():
    return yaml.safe_load(CONFIG.read_text(encoding='utf-8'))


def test_default_configuration_is_valid():
    config = load_config(CONFIG)
    assert config['namespace'] == 'yaskawa_RIGHT'
    assert set(config['stations']) == {'A', 'B'}
    assert config['speed_scaling'] <= 0.25


@pytest.mark.parametrize('change, message', [
    (lambda c: c['stations'].pop('B'), 'stations'),
    (lambda c: c['approach_ik_seed_rad'].update(A=[0.0] * 5), 'approach_ik_seed_rad.A'),
    (lambda c: c.update(grasp_orientation_xyzw=[1.0, 1.0, 0.0, 0.0]), 'unit quaternion'),
    (lambda c: c['cube'].update(start='C'), 'cube.start'),
    (lambda c: c.update(speed_scaling=1.0), 'speed_scaling'),
    (lambda c: c.update(release_clearance_m=0.2), 'release_clearance_m'),
    (lambda c: c['gripper'].update(start_request='half'), 'gripper.start_request'),
    (lambda c: c['collision'].update(support_links=[]), 'collision.support_links'),
])
def test_invalid_configurations_are_refused(change, message):
    config = copy.deepcopy(raw())
    change(config)
    with pytest.raises(ValueError, match=message):
        check_config(config)
