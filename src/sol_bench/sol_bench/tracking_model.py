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

    @classmethod
    def load(cls, path):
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
        if (cfg.channel not in (1, 2) or cfg.sensor not in ('tension1', 'tension2')
                or not 1 <= cfg.motor_id <= 255 or not 0 <= cfg.master_id <= 255
                or cfg.motor_id == cfg.master_id or cfg.wind_sign not in (-1, 0, 1)
                or not all(math.isfinite(x) for x in values.values() if isinstance(x, float))
                or cfg.max_velocity_rad_s <= 0 or cfg.feedback_timeout_ms <= 0):
            raise ValueError('请检查 sol.ini 中的硬件配置')
        return replace(cfg, max_velocity_rad_s=min(.2, cfg.max_velocity_rad_s),
                       feedback_timeout_ms=min(100., cfg.feedback_timeout_ms))

    def with_limits(self, low, high, cap, k):
        if not (all(math.isfinite(x) for x in (low, high, cap)) and low < high and cap > 0):
            raise ValueError('请填写有效的绝对角度范围和正数拉力上限')
        if not math.isfinite(k) or k == 0:
            raise ValueError('请输入已确认的非零拉力换算系数 k')
        return replace(self, angle_min_deg=low, angle_max_deg=high, max_force_n=cap,
                       newton_per_raw=k)

    def force(self, raw):
        return raw * self.newton_per_raw if self.newton_per_raw else math.nan

def read_ini(path):
    ini = configparser.ConfigParser(interpolation=None)
    if Path(path).exists():
        with open(path, encoding='utf-8-sig') as stream:
            ini.read_file(stream)
    return ini

def save(path, cfg):
    path = Path(path)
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
            if not 0 <= self.target < cfg.max_force_n:
                raise ValueError('拉力目标必须非负且低于拉力上限')
            if not math.isfinite(start) or start < 0:
                raise ValueError('等待有效起始拉力，请核对带符号的换算系数')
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

    def command(self, ref, angle_rad, force_n, cfg):
        speed = ((math.radians(ref) - angle_rad) if self.mode == POSITION else
                 cfg.wind_sign * .02 * (ref - force_n))
        # Do not request more travel than the remaining margin in one feedback timeout.
        horizon = cfg.feedback_timeout_ms * .001
        lower = max(-cfg.max_velocity_rad_s, (math.radians(cfg.angle_min_deg) - angle_rad) / horizon)
        upper = min(cfg.max_velocity_rad_s, (math.radians(cfg.angle_max_deg) - angle_rad) / horizon)
        return max(lower, min(upper, speed))
