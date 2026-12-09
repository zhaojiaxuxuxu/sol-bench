"""Single-axis, forward-crossing gated phase windows, percentages of a stride."""
import math
import re

PRESETS = {'SOL': '21–49%', 'TA': '62–80%; 87.5–7%', 'MG': '26.5–46%'}


def windows(text):
    pairs = []
    occupied = []
    for token in re.split(r'[,;；，]', text):
        match = re.fullmatch(r'\s*(\d+(?:\.\d+)?)\s*%?\s*[-–—]\s*(\d+(?:\.\d+)?)\s*%?\s*', token)
        if not match:
            raise ValueError('区间示例：62–80%; 87.5–7%')
        a, b = map(float, match.groups())
        if not (0 <= a < 100 and 0 <= b <= 100 and 0 < (b-a) % 100):
            raise ValueError('起止相位无效')
        for lo, hi in ([(a,b)] if a < b else [(a,100),(0,b)]):
            if any(max(lo,x) < min(hi,y) for x,y in occupied):
                raise ValueError('区间不能重叠')
            occupied.append((lo,hi))
        pairs.append((a,(b-a)%100))
    return pairs


class Gate:
    def __init__(self, intervals, peak_percent=50.):
        if not 0 < peak_percent < 100:
            raise ValueError('峰位应在区间内部 (0–100%)')
        self.peak_percent = peak_percent
        self.intervals = intervals
        self.last = None
        self.active = None

    def sample(self, phase):
        if not math.isfinite(phase) or not 0 <= phase < 100:
            raise ValueError('相位无效')
        if self.last is None:
            self.last = phase
            return 0.
        step = (phase-self.last) % 100
        if step > 20:
            raise ValueError('相位回退或跳变')
        for start, width in self.intervals:
            if 0 < (start-self.last)%100 <= step:
                self.active = (start,width)
        self.last = phase
        if self.active:
            start,width = self.active
            fraction = ((phase-start)%100)/width
            if fraction < 1:
                peak = self.peak_percent / 100
                half = fraction/peak if fraction<=peak else (1-fraction)/(1-peak)
                return math.sin(math.pi*.5*half)**2
            self.active = None
        return 0.


def preload_current(base, force, target, tolerance, slew, limit, dt):
    if abs(target-force) > tolerance:
        base += math.copysign(slew*dt, target-force)
    return min(limit,max(0.,base))
