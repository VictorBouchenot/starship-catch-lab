"""Decode community HUD readout intervals without filling gaps.

The provider's published data store centisecond start deltas, centisecond
interval lengths, value deltas and a value scale. Values are processed screen
readouts, not raw vehicle telemetry. In particular propellant is a fitted gauge
pixel fraction, and the 2D attitude icon is not a measured 3D body attitude.
"""
from dataclasses import dataclass
from typing import Optional

@dataclass(frozen=True)
class DisplayInterval:
    start_mission_s: float
    end_mission_s: float
    value: float


def decode(series):
    lengths=[len(series[k]) for k in ('t','d','v')]
    if len(set(lengths))!=1 or ('n' in series and series['n']!=lengths[0]):
        raise ValueError('Mismatched encoded sequence lengths')
    scale=float(series['s'])
    if scale<=0:raise ValueError('Value scale must be positive')
    time=0;value=0;out=[]
    for index,(delta,duration,change) in enumerate(zip(series['t'],series['d'],series['v'])):
        time+=delta;value+=change
        if duration<0:continue
        out.append((time,index,DisplayInterval(time/100,(time+duration)/100,value/scale)))
    return [x[2] for x in sorted(out,key=lambda x:(x[0],x[1]))]


def observed_at(intervals,time_s)->Optional[float]:
    """No extrapolation, interpolation or half-second UI gap extension."""
    hits=[r for r in intervals if r.start_mission_s<=time_s<=r.end_mission_s]
    return hits[-1].value if hits else None
