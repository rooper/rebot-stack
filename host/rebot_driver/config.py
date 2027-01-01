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
    turns: float = 0.0        # runtime (wrap joints): whole turns removed, frozen while torque is on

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

    @property
    def names(self):
        return [j.name for j in self.joints]


def load(path):
    with open(path) as f:
        raw = yaml.safe_load(f)
    base = os.path.dirname(os.path.abspath(path))
    joints = []
    for j in raw["joints"]:
        j = dict(j)
        if "gravity" not in j:
            j["gravity"] = True
        if j.get("max_lead", 0) > 0 and "following_check" not in j:
            j["following_check"] = False   # gripper: blocked by an object is normal
        j["model"] = str(j["model"])
        joints.append(JointCfg(**j))
    safety = SafetyCfg(**(raw.get("safety") or {}))
    payload = raw.get("payload") or {}
    urdf = raw.get("urdf", "")
    if urdf and not os.path.isabs(urdf):
        urdf = os.path.normpath(os.path.join(base, urdf))
    home = {j.name: 0.0 for j in joints}
    home.update(raw.get("home") or {})
    return Config(raw.get("robot", "arm"), raw.get("transport", "dm_serial"), raw.get("port", ""),
                  float(raw.get("rate_hz", 250)), urdf, joints, safety, home,
                  float(payload.get("mass_kg", 0.0)), list(payload.get("com_m", [0, 0, 0])),
                  list((raw.get("sim") or {}).get("contacts", [])), dict(raw.get("park_rest") or {}),
                  [list(g) for g in (raw.get("home_order") or [])])
