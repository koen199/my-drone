"""params.toml is the single source of constants: params.h must be generated from it."""
import pytest

from simulator.params import (
    DEFAULT_HEADER_PATH,
    load_params,
    params_hash,
    plant,
    render_header,
)


def test_committed_header_matches_params_toml():
    expected = render_header(load_params())
    assert DEFAULT_HEADER_PATH.read_text() == expected, (
        "params.h is stale: run 'uv run python simulator/params.py' (or build the DLL)"
    )


def test_sim_tables_do_not_change_the_hash():
    params = load_params()
    changed = {**params, "sim": {**params["sim"], "plant": {"drone_mass": 2.0}}}
    assert params_hash(changed) == params_hash(params)


def test_flight_software_values_change_the_hash():
    params = load_params()
    changed = {**params, "eskf": {**params["eskf"], "accel_gate": 0.25}}
    assert params_hash(changed) != params_hash(params)


def test_plant_overrides_vehicle():
    params = load_params()
    params["sim"]["plant"] = {"drone_mass": 1.2}
    p = plant(params)
    assert p["drone_mass"] == 1.2
    assert p["ft_max"] == params["vehicle"]["ft_max"]


def test_plant_rejects_unknown_keys():
    params = load_params()
    params["sim"]["plant"] = {"drone_mas": 1.2}
    with pytest.raises(KeyError):
        plant(params)


@pytest.mark.parametrize("value", [True, "text", [1.0, 2.0], float("nan")])
def test_header_rejects_values_c_cannot_hold(value):
    params = load_params()
    params["control"]["bad"] = value
    with pytest.raises((TypeError, ValueError)):
        render_header(params)


def test_header_rejects_duplicate_macros():
    params = load_params()
    params["control"]["drone_mass"] = 2.0
    with pytest.raises(ValueError, match="DRONE_MASS"):
        render_header(params)
