"""Simulate the soft-lateral catch case and export 24 fps display data for the three.js renderer.

Run from the repo root:
    PYTHONPATH=src python3 render3d/export_data.py > render3d/data.json

The trajectory comes from the contact simulation (src/starship_catch). The nine gauge values
(prop, flow, acc, q, nen, plus thrust, tilt and altitude) are computed by derive() from the same
history. The renderer only displays them.
"""
import sys,json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from starship_catch.actuated import Actuators,Config,actuated_initial
from starship_catch.contact import CatchRig,simulate_contact
from starship_catch.dynamics import matrix
from starship_catch.trajectory_diagnostics import derive
here=Path(__file__).resolve().parent
case=json.loads((here/'inputs/case.json').read_text());p=case['parameters']
c=Config(**case['config']);a=Actuators(**case['capture_actuators']);rig=CatchRig(**case['support_config'])
h,_=simulate_contact(c,a,rig,dt=case['dt_s'],end=case['end_s'],state=actuated_initial(c,z=p['initial_z_m'],vz=p['initial_vz_m_s']))
dd=derive(h,c,rig,a)
tmax=max(float(np.max(np.abs(h[:,33]))),1.)
out=[]
for j in range(37*24):
    t=j/24;row=np.array([np.interp(t,h[:,0],h[:,k]) for k in range(h.shape[1])]);s=row[1:15];R=matrix(s[6:10])
    i=min(int(round(t/case['dt_s'])),len(dd)-1);d=dd[i]
    out.append(dict(t=round(t,3),pos=[round(float(x),3) for x in s[:3]],vel=[round(float(x),3) for x in s[3:6]],R=[round(float(x),5) for x in np.asarray(R).reshape(9)],thrust=float(row[19]),eng=[float(x) for x in row[27:30]],tilt=float(row[15]),vz=float(s[5]),flap=float(np.clip(row[33]/tmax,-1,1)),closed=float(row[25]),latched=bool(row[26]),cx=float(row[1]),
        prop=d['propellant_used_kg'],flow=d['propellant_flow_kg_s'],acc=d['proper_acceleration_g0'],q=d['dynamic_pressure_pa'],nen=int(h[i,16])))
print(json.dumps(dict(frames=out,shape=json.loads((here/'inputs/ship-shape.json').read_text()))))
