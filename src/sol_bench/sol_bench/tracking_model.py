"""Absolute references for the single-axis SOL bench. GUI angles are in degrees."""
import configparser
import math
import os
from dataclasses import dataclass, replace
from pathlib import Path
from tempfile import NamedTemporaryFile

POSITION = '位置跟踪'
FORCE = '拉力跟踪'
STEP = '阶跃'
PEAK = '单峰'

@dataclass(frozen=True)
class Settings:
    channel: int = 2
    motor_id: int = 2
    master_id: int = 253
    can_interface: str = 'can0'
    sensor: str = 'tension2'
    angle_min_deg: float = 0.
    angle_max_deg: float = 0.
    max_force_n: float = 0.
    max_velocity_rad_s: float = .2
    feedback_timeout_ms: float = 100.
    newton_per_raw: float = 0.
    wind_sign: int = 0
    pos_kp: float = 1.
    pos_ki: float = 0.
    pos_kd: float = 0.
    pos_ff: float = 0.
    force_kp: float = .02
    force_ki: float = 0.
    force_kd: float = 0.
    force_ff: float = 0.
    min_force_n: float = 0.
    record_csv: int = 1

    def gains(self, mode):
        prefix = 'pos' if mode == POSITION else 'force'
        return tuple(getattr(self, prefix+'_'+key) for key in ('kp','ki','kd','ff'))

    def with_gains(self, mode, gains):
        if len(gains) != 4 or not all(map(math.isfinite,gains)) or min(gains[:3]) < 0:
            raise ValueError('PID 增益须为非负有限数值，速度前馈须为有限数值')
        prefix = 'pos' if mode == POSITION else 'force'
        return replace(self, **dict(zip((prefix+'_kp',prefix+'_ki',prefix+'_kd',prefix+'_ff'), gains)))

    @classmethod
    def load(cls, path, allow_current=False):
        ini = read_ini(path)
        old = ini['sol'] if 'sol' in ini else {}
        new = ini['tracking'] if 'tracking' in ini else {}
        defaults = cls()
        values = {}
        for name in defaults.__dataclass_fields__:
            default = getattr(defaults, name)
            # Old calibration may be placeholder values. Only import explicit confirmations.
            legacy = '' if name == 'newton_per_raw' else old.get(name, '')
            value = new.get(name, legacy).strip()
            values[name] = type(default)(value) if value else default
        cfg = cls(**values)
        if (cfg.channel not in ((1, 2, 3) if allow_current else (1, 2)) or cfg.sensor not in ('tension1', 'tension2')
                or not 1 <= cfg.motor_id <= 255 or not 0 <= cfg.master_id <= 255
                or cfg.motor_id == cfg.master_id or cfg.wind_sign not in (-1, 0, 1)
                or not all(math.isfinite(x) for x in values.values() if isinstance(x, float))
                or cfg.max_velocity_rad_s <= 0 or cfg.feedback_timeout_ms <= 0):
            raise ValueError('请检查 sol.ini 中的硬件配置')
        return replace(cfg, max_velocity_rad_s=min(.2, cfg.max_velocity_rad_s),
                       feedback_timeout_ms=min(100., cfg.feedback_timeout_ms))

    def with_limits(self, low, high, cap, k, *, min_force_n=None):
        floor = self.min_force_n if min_force_n is None else min_force_n
        if not (math.isfinite(low) and math.isfinite(high) and low < high):
            raise ValueError('位置下限必须小于上限，单位为度')
        if not (math.isfinite(floor) and math.isfinite(cap) and floor < cap and cap > 0):
            raise ValueError('拉力上下限须为有限数值，下限须小于上限，上限须大于 0 N')
        if not math.isfinite(k) or k == 0:
            raise ValueError('请输入已确认的非零拉力换算系数 k')
        return replace(self, angle_min_deg=low, angle_max_deg=high, max_force_n=cap,
                       min_force_n=floor, newton_per_raw=k)

    def force_limit_problem(self, value):
        if not math.isfinite(value):
            return '等待有效拉力读数'
        if value < self.min_force_n:
            return f'实测拉力 {value:.3f} N 低于下限 {self.min_force_n:g} N'
        if value >= self.max_force_n:
            return f'实测拉力 {value:.3f} N 达到或超过上限 {self.max_force_n:g} N'
        return ''

    def force(self, raw):
        return raw * self.newton_per_raw if self.newton_per_raw else math.nan

def read_ini(path):
    ini = configparser.ConfigParser(interpolation=None)
    if Path(path).exists():
        with open(path, encoding='utf-8-sig') as stream:
            ini.read_file(stream)
    return ini

def select_device(path, cfg, motor, sensor):
    if not 1 <= motor <= 255 or motor == cfg.master_id:
        raise ValueError('电机 ID 应为 1 至 255，且与主机 ID 不同')
    if sensor not in ('tension1', 'tension2'):
        raise ValueError('请选择有效拉力通道')
    ini = read_ini(path)
    motor_fields = ('angle_min_deg', 'angle_max_deg', 'wind_sign', 'pos_kp', 'pos_ki', 'pos_kd','pos_ff')
    sensor_fields = ('newton_per_raw', 'min_force_n', 'max_force_n')
    values = {}
    for group, old, new, names in (
        ('motor', cfg.motor_id, motor, motor_fields),
        ('sensor', cfg.sensor, sensor, sensor_fields),
        ('pair', f'{cfg.motor_id}.{cfg.sensor}', f'{motor}.{sensor}', ('force_kp','force_ki','force_kd','force_ff')),
    ):
        if old == new:
            continue
        ini[f'tracking.{group}.{old}'] = {k: str(getattr(cfg, k)) for k in names}
        stored = ini[f'tracking.{group}.{new}'] if f'tracking.{group}.{new}' in ini else {}
        for name in names:
            default = getattr(Settings(), name)
            values[name] = type(default)(stored.get(name, default))
    save(path, replace(cfg, motor_id=motor, sensor=sensor, **values), ini)

def save(path, cfg, ini=None):
    path = Path(path)
    if ini is None:
        ini = read_ini(path)
    ini['tracking'] = {key: str(value) for key, value in vars(cfg).items()}
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
            temp = Path(stream.name)
            ini.write(stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp, path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)

@dataclass(frozen=True)
class Trial:
    mode: str
    shape: str
    target: float
    seconds: float

    def validate(self, cfg, start):
        if not math.isfinite(self.target) or not .1 <= self.seconds <= 300:
            raise ValueError('请输入有限目标和 0.1 至 300 秒的持续时间')
        if self.mode == POSITION:
            if not cfg.angle_min_deg < self.target < cfg.angle_max_deg:
                raise ValueError('位置目标必须在绝对角度范围内')
        elif self.mode == FORCE and self.shape in (STEP, PEAK):
            if self.target < 0 or cfg.force_limit_problem(self.target):
                raise ValueError('拉力目标须非负、大于等于下限且低于上限')
            problem = cfg.force_limit_problem(start)
            if problem:
                raise ValueError(problem)
            if self.shape == PEAK and self.target <= start:
                raise ValueError('单峰的指定峰值必须高于开始时的实测拉力')
            if not cfg.wind_sign:
                raise ValueError('请先确认实际收绳方向')
        else:
            raise ValueError('跟踪模式无效')

    def reference(self, t, start):
        if self.mode == FORCE and self.shape == PEAK:
            phase = min(1., max(0., t / self.seconds))
            if phase in (0., 1.):
                return start
            return start + (self.target - start) * math.sin(math.pi * phase) ** 2
        return self.target

    def command(self, ref, angle_rad, force_n, cfg, pid, dt):
        # Do not request more travel than the remaining margin in one feedback timeout.
        horizon = cfg.feedback_timeout_ms * .001
        lower = max(-cfg.max_velocity_rad_s, (math.radians(cfg.angle_min_deg) - angle_rad) / horizon)
        upper = min(cfg.max_velocity_rad_s, (math.radians(cfg.angle_max_deg) - angle_rad) / horizon)
        if self.mode == POSITION:
            return pid.step(math.radians(ref), angle_rad, dt, lower, upper)
        if cfg.wind_sign < 0:
            return -pid.step(ref, force_n, dt, -upper, -lower)
        return pid.step(ref, force_n, dt, lower, upper)

class VelocityPID:
    def __init__(self, gains):
        self.kp, self.ki, self.kd, self.feedforward = gains
        self.integral = self.derivative = 0.
        self.last = None

    def step(self, target, measured, dt, lower, upper):
        error = target - measured
        if self.last is not None and dt > 0:
            self.derivative += ((measured-self.last)/dt-self.derivative) * dt/(.08+dt)
        self.last = measured
        pd = self.feedforward + self.kp*error - self.kd*self.derivative
        change = self.ki*error*max(0., dt)
        proposed = pd+self.integral+change
        if not all(map(math.isfinite, (pd, change, proposed))):
            raise ValueError('PID 运算溢出，请减小增益')
        if lower <= proposed <= upper or (proposed > upper and change < 0) or (proposed < lower and change > 0):
            self.integral = max(lower, min(upper, self.integral+change))
        return max(lower, min(upper, pd+self.integral))
