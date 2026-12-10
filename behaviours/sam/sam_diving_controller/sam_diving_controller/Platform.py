"""Platform settings (config/platform_<name>.yaml): frames, signs and tank walls.

Everything that differs between the Unity sim and the real SAM and is not
tuning. The launch file passes the file's path as the `platform_file`
parameter; no sign depends on a launch default or on use_sim_time.

Sign entries are +1 (platform behaves like the model), -1 (opposite; the
controller flips it) or 0 (unset; the controller refuses to engage).
"""

import os

import yaml

SIGN_KEYS = [
    "thrust_vertical", "thrust_horizontal",
    "lcg_command", "lcg_feedback",
    "vbs_command", "vbs_feedback",
    "rpm1", "rpm2",
]


def load_platform(path):
    with open(os.path.expanduser(path)) as f:
        p = yaml.safe_load(f)
    signs = p.get("signs", {})
    for k in SIGN_KEYS:
        v = signs.get(k, 0)
        if v not in (-1, 0, 1):
            raise ValueError(f"platform {path}: signs.{k} = {v!r}, must be -1, 0 or 1")
        signs[k] = int(v)
    p["signs"] = signs
    return p


def platform_from_node(node, required=True):
    """Declare and read `platform_file`; return the loaded platform dict
    (None if the parameter is empty and not required)."""
    if not node.has_parameter("platform_file"):
        node.declare_parameter("platform_file", "")
    path = node.get_parameter("platform_file").get_parameter_value().string_value
    if not path and not required:
        return None
    if not path:
        raise RuntimeError(
            "parameter platform_file is empty: launch with platform:=sim or platform:=sam "
            "(config/platform_<name>.yaml)")
    return load_platform(path)


def unset_signs(platform, needed=SIGN_KEYS):
    return [k for k in needed if platform["signs"].get(k, 0) == 0]


class SignMap:
    """Model-convention commands <-> platform commands and feedback."""

    def __init__(self, platform):
        self.s = platform["signs"]

    @staticmethod
    def _pct(value, sign):
        return 100.0 - float(value) if sign == -1 else float(value)

    def vbs_cmd(self, v):
        return self._pct(v, self.s["vbs_command"])

    def lcg_cmd(self, v):
        return self._pct(v, self.s["lcg_command"])

    def vbs_fb(self, v):
        return self._pct(v, self.s["vbs_feedback"])

    def lcg_fb(self, v):
        return self._pct(v, self.s["lcg_feedback"])

    def stern(self, a):
        return -a if self.s["thrust_vertical"] == -1 else a

    def rudder(self, a):
        return -a if self.s["thrust_horizontal"] == -1 else a

    def rpm1(self, n):
        return -n if self.s["rpm1"] == -1 else n

    def rpm2(self, n):
        return -n if self.s["rpm2"] == -1 else n
