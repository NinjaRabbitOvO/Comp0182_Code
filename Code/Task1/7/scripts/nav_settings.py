"""Resolve the same footprint and speed settings for Nav2 and room manoeuvres."""
import math
import yaml


def load_nav_tuning(config, simulated):
    tuning = yaml.safe_load((config / "nav_tuning.yaml").read_text())
    if not isinstance(tuning,dict):
        raise ValueError("Expected a navigation settings dictionary")
    if simulated:
        overrides = yaml.safe_load((config / "sim_nav_tuning.yaml").read_text())
        if not isinstance(overrides,dict) or not overrides.keys() <= tuning.keys() | {"body_half_length_m"}:
            raise ValueError("Unexpected simulation navigation setting")
        tuning.update(overrides)
    if not isinstance(tuning, dict) or any(
        type(value) not in (int, float) or not math.isfinite(value) or value <= 0
        for value in tuning.values()
    ):
        raise ValueError("Navigation settings must be positive finite numbers")
    return tuning


def footprint_half_extents(tuning):
    clearance = tuning["body_clearance_m"]
    width = tuning["body_radius_m"]
    return tuning.get("body_half_length_m",width)+clearance, width+clearance
