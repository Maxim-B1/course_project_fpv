import pytest

from conftest import CONFIG_FILE
from uav_mission.config import ConfigError, absolute_waypoints, load_config, parse_config


def test_variant_27_parameters():
    config = load_config(CONFIG_FILE)
    assert (config.mission.variant, config.mission.route_code) == (27, "R13")
    assert config.mission.waypoints == ((4.6, 0.8), (7.0, -0.4), (8.2, -1.1), (6.4, 0.5), (4.6, 1.4))
    assert (config.planner.algorithm, config.planner.safe_distance_m) == ("C", 0.8)
    assert (config.mission.max_speed_mps, config.mission.accept_radius_m) == (0.7, 0.2)


def test_override_changes_only_studied_parameter(raw_config, config):
    changed = parse_config(raw_config, {"planner": {"safe_distance_m": 0.9}})
    assert changed.planner.safe_distance_m == 0.9
    assert changed.mission == config.mission and changed.safety == config.safety


def test_absolute_waypoints_use_axis_signs(config):
    assert absolute_waypoints((1.0, 2.0), config.mission)[0] == pytest.approx((5.6, 1.2))


@pytest.mark.parametrize("section, key, value, message", [
    ("mission", "waypoints", [[0, 0]] * 3, "4 контрольні"),
    ("mission", "max_speed_mps", 1.1, "швидкість"),
    ("mission", "max_speed_mps", 0.2, "швидкість"),
    ("mission", "accept_radius_m", 0.0, "похибка"),
    ("mission", "axis_signs", [1, 2], "axis_signs"),
    ("planner", "safe_distance_m", 0.29, "відступ"),
    ("planner", "smoothing_mode", "spline", "згладжування"),
    ("safety", "critical_distance_m", 0.7, "Критична"),
    ("safety", "typo_timeout", 1.0, "невідомі"),
])
def test_invalid_values_are_rejected(raw_config, section, key, value, message):
    raw_config[section][key] = value
    with pytest.raises(ConfigError, match=message):
        parse_config(raw_config)


def test_missing_parts_are_reported(raw_config, tmp_path):
    del raw_config["safety"]["mission_timeout_s"]
    with pytest.raises(ConfigError, match="mission_timeout_s"):
        parse_config(raw_config)
    with pytest.raises(ConfigError, match="розділу"):
        parse_config({})
    with pytest.raises(ConfigError, match="не знайдено"):
        load_config(tmp_path / "missing.yaml")
