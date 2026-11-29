"""Reproduce the contact preview and sensitivity diagnostics."""
from pathlib import Path
from dataclasses import asdict
import json
import numpy as np
from .dynamics import Config
from .actuated import Actuators
from .contact import CatchRig,simulate_contact

def main():
    root=Path(__file__).resolve().parents[2];out=root/'examples'
    c=Config(attitude_kd=6.);a=Actuators();rig=CatchRig()
    h,r=simulate_contact(c,a,rig,dt=.01,end=37.)
    np.savetxt(out/'contact-nominal.csv',h,delimiter=',',fmt='%.9g')
    (out/'contact-result.json').write_text(json.dumps(r,indent=2))
    cases={}
    for name,config,act,cr in [
        ('minimum_throttle_35pct',Config(attitude_kd=6.,min_throttle=.35),a,rig),
        ('minimum_throttle_40pct',Config(attitude_kd=6.,min_throttle=.40),a,rig),
        ('crosswind_5m_s',Config(attitude_kd=6.,wind_y=5.),a,rig),
        ('support_height_plus_1m',c,a,CatchRig(support_z=115.5)),
        ('slow_thrust_response_0_6s',c,Actuators(thrust_tau=.6),rig),
    ]:
        _,cases[name]=simulate_contact(config,act,cr,dt=.02,end=37.)
    (out/'contact-evaluation.json').write_text(json.dumps({'config':asdict(c),'actuators':asdict(a),'rig':asdict(rig),'nominal_step_s':.01,'sensitivity_step_s':.02,'nominal':r,'one_at_a_time_sensitivity':cases,'scope':'Numerical and hypothesis checks only. Not flight validation or a success probability.'},indent=2))
    print(json.dumps({'nominal':r,'sensitivity':{k:v['supported'] for k,v in cases.items()}},indent=2))
if __name__=='__main__':main()
