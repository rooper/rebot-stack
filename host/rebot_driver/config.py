"""Driver configuration (YAML)."""

import os
from dataclasses import dataclass, field

import yaml


@dataclass
class JointCfg:
    name: str
    motor_id: int
    feedback_id: int
    model: str
    kp: float
    kd: float
    min: float
    max: float
    max_vel: float
    scale: float = 1.0        # joint = motor * scale (rad/rad, or m/rad for the gripper)
    offset: float = 0.0       # joint = motor * scale + offset
    gravity: bool = True
    max_lead: float = 0.0     # >0: target kept within this of measured (force limit); 0 = off
    following_check: bool = True
    wrap: bool = False        # encoder may power up a whole turn off: read within one turn of mid-range
    turns: float = 0.0
    tool: str = ""            # only present when this tool is fitted (e.g. the gripper motor); "" = always        # runtime (wrap joints): whole turns removed, frozen while torque is on

    def to_joint(self, motor):
        return motor * self.scale + self.offset - self.turns

    def to_motor(self, joint):
        return (joint + self.turns - self.offset) / self.scale


@dataclass
class SafetyCfg:
    # The motors' own timeout: with no command for this long a motor disables itself (the arm goes
    # limp). Longer than any host stall we have seen (up to ~400 ms on a loaded Mac), so a stall
    # holds the arm on its last command instead of dropping it. Set on every connect.
    motor_can_timeout_s: float = 1.0
    setpoint_timeout_s: float = 0.25
    feedback_timeout_s: float = 0.05
    feedback_miss_limit: int = 25
    following_error_rad: float = 0.25
    temperature_limit_c: float = 70.0
    enable_ramp_s: float = 1.0
    integral_time_s: float = 0.4        # PI: integral torque rate = kp / Ti x error; 0 disables
    integral_max_nm_4340: float = 5.0   # bound on the integral torque per joint
    integral_max_nm_4310: float = 1.5
    integral_moving_scale: float = 0.0  # integral rate while the target moves, x the rate at rest (0 = freeze)
    integral_deadband_rad: float = 0.003  # stop integrating this close: below it friction holds the joint
    # Setpoints carry the controller's clock. The driver plays them back this far behind the newest
    # one, interpolated on that clock, so transport and scheduling jitter up to this much never
    # reaches the motors (0 = use each setpoint on arrival, the old behaviour).
    stream_delay_s: float = 0.03
    stream_extrapolate_s: float = 0.08   # carry a late setpoint forward at its velocity this long (max 2.4 cm at 0.3 m/s)
    enable_ack_timeout_s: float = 0.5   # resend enable until every motor acks; fault after this
    limit_tolerance_rad: float = 0.03
    home_tolerance_rad: float = 0.10
    home_speed_rad_s: float = 0.30
    capture_tolerance_rad: float = 0.05
    enable_drift_rad: float = 0.10
    enable_confirm: str = "B601-DM"


@dataclass
class Config:
    robot: str
    transport: str
    port: str
    rate_hz: float
    urdf: str
    joints: list
    safety: SafetyCfg
    home: dict
    payload_mass_kg: float = 0.0
    payload_com_m: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    sim_contacts: list = field(default_factory=list)
    park_rest: dict = field(default_factory=dict)
    home_order: list = field(default_factory=list)   # stages of joint names; each reaches home before the next
    tool: str = ""                                     # fitted tool (config "tools:" key)
    strip_links: list = field(default_factory=list)    # URDF links not fitted (their mass is removed)
    payload_link: str = ""                             # frame the payload is attached to ("" = last arm joint)

    @property
    def names(self):
        return [j.name for j in self.joints]


def load(path, tool=None):
    """tool: which end tool is fitted (a key of the config's tools:). Default: $REBOT_TOOL, else the
    config's tool:. Joints of other tools are dropped, and the tool's mass model is applied."""
    with open(path) as f:
        raw = yaml.safe_load(f)
    base = os.path.dirname(os.path.abspath(path))
    tools = raw.get("tools") or {}
    tool = tool or os.environ.get("REBOT_TOOL") or raw.get("tool", "")
    if tools and tool not in tools:
        raise ValueError(f"unknown tool {tool!r}: the config defines {sorted(tools)} (set REBOT_TOOL or tool:)")
    tcfg = tools.get(tool) or {}
    joints = []
    for j in raw["joints"]:
        j = dict(j)
        if j.get("tool") and j["tool"] != tool:
            continue
        if "gravity" not in j:
            j["gravity"] = True
        if j.get("max_lead", 0) > 0 and "following_check" not in j:
            j["following_check"] = False   # gripper: blocked by an object is normal
        j["model"] = str(j["model"])
        joints.append(JointCfg(**j))
    safety = SafetyCfg(**(raw.get("safety") or {}))
    payload = tcfg.get("payload") or raw.get("payload") or {}
    urdf = raw.get("urdf", "")
    if urdf and not os.path.isabs(urdf):
        urdf = os.path.normpath(os.path.join(base, urdf))
    names = {j.name for j in joints}
    keep = lambda d: {k: v for k, v in (d or {}).items() if k in names}
    home = {j.name: 0.0 for j in joints}
    home.update(keep(raw.get("home")))
    raw["park_rest"] = keep(tcfg["park_rest"] if "park_rest" in tcfg else raw.get("park_rest"))
    raw["home_order"] = [[n for n in g if n in names] for g in (raw.get("home_order") or [])]
    raw["home_order"] = [g for g in raw["home_order"] if g]
    contacts = [c for c in (raw.get("sim") or {}).get("contacts", []) if c["joint"] in names
                and all(k in names for k in c.get("when", {}))]
    return Config(raw.get("robot", "arm"), raw.get("transport", "dm_serial"), raw.get("port", ""),
                  float(raw.get("rate_hz", 250)), urdf, joints, safety, home,
                  float(payload.get("mass_kg", 0.0)), list(payload.get("com_m", [0, 0, 0])),
                  contacts, dict(raw.get("park_rest") or {}),
                  [list(g) for g in (raw.get("home_order") or [])], tool,
                  list(tcfg.get("strip_links") or []), str(payload.get("link", "")))
