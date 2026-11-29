"""Loads config/robot.yaml. Works installed (ament share dir) and from a source checkout (pytest)."""
import os

import yaml


def _find_yaml(name="robot.yaml"):
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("br_common"), "config", name)
        if os.path.exists(p):
            return p
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(here, "..", "config", name)


def load_robot(path=None):
    """Returns the full parsed robot.yaml as a dict."""
    with open(path or _find_yaml(), "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def terrain_risers(cfg, scenario=None):
    """[(x, height_after), ...] for the chosen scenario (default: terrain.scenario)."""
    t = cfg["terrain"]
    name = scenario or t["scenario"]
    if name not in t["scenarios"]:
        raise KeyError("unknown terrain scenario %r, have %s" % (name, list(t["scenarios"])))
    return [(float(x), float(h)) for x, h in t["scenarios"][name]["risers"]]


def terrain_profile(cfg, scenario=None):
    """[(x, z), ...] polyline for scenarios that define one (ramps), else None."""
    t = cfg["terrain"]
    name = scenario or t["scenario"]
    prof = t["scenarios"][name].get("profile")
    return [(float(x), float(z)) for x, z in prof] if prof else None
