"""Every config of this package that has a pydantic schema validates against it."""
from pathlib import Path

import pytest
import yaml
from forza_config import CarConfig, PacejkaTireConfig, TrailingConfig, load_model

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'

# glob under config/ -> schema
SCHEMAS = {
    '*/car_model.yaml': CarConfig,
    '*/pacejka/**/*.yaml': PacejkaTireConfig,
    '*/trailing_params.yaml': TrailingConfig,
}

CASES = [(path, schema) for pattern, schema in SCHEMAS.items() for path in sorted(CONFIG_DIR.glob(pattern))]


def test_configs_found():
    assert CASES, f'no config with a schema under {CONFIG_DIR}'


@pytest.mark.parametrize('path, schema', CASES, ids=[str(path.relative_to(CONFIG_DIR)) for path, _ in CASES])
def test_config_validates(path, schema):
    load_model(schema, path)


@pytest.mark.parametrize('path', sorted(CONFIG_DIR.glob('*/car_model.yaml')), ids=lambda p: p.parent.name)
def test_wheelbase_is_lf_plus_lr(path):
    car = load_model(CarConfig, path)
    assert car.wheelbase == pytest.approx(car.lf + car.lr)


# actuation_manager speed limits stay within the VESC erpm limits, converted with the same speed_to_erpm mapping
VESC = sorted(CONFIG_DIR.glob('*/vesc.yaml'))


@pytest.mark.parametrize('path', VESC, ids=lambda p: p.parent.name)
def test_speed_limits_within_erpm_limits(path):
    with open(path) as f:
        vesc = yaml.safe_load(f)
    general, limits = vesc['/**']['ros__parameters'], vesc['actuation_manager']['ros__parameters']
    gain, offset = general['speed_to_erpm_gain'], general['speed_to_erpm_offset']
    assert (general['speed_min'] - offset) / gain - 1e-3 <= limits['speed_min'] < 0
    assert 0 < limits['speed_max'] <= (general['speed_max'] - offset) / gain + 1e-3
