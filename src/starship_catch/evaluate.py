"""Numerical checks and explicitly in-sample HUD comparison, not flight validation."""
from dataclasses import asdict
import csv,json
from pathlib import Path
import numpy as np
from .dynamics import Config,initial_state,simulate

def main():
    root=Path(__file__).resolve().parents[2];out=root/'examples';out.mkdir(exist_ok=True)
    c=Config();h,result=simulate(c,end=38)
    cols=['t_s','x_m','y_m','z_m','vx_m_s','vy_m_s','vz_m_s','qw','qx','qy','qz','wx','wy','wz','mass_kg','tilt_deg','engines','throttle','gimbal_deg','thrust_n','drag_n']
    np.savetxt(out/'nominal.csv',h,delimiter=',',header=','.join(cols),comments='')
    (out/'config.json').write_text(json.dumps(asdict(c),indent=2))
    observations=list(csv.DictReader(open(root/'data/hud_observations.csv')))
    comparison=[]
    for row in observations:
        t=float(row['seconds_after_22_32_01'])
        if t<=h[-1,0]:
            pred=float(np.interp(t,h[:,0],h[:,3]));obs=float(row['displayed_altitude_km'])*1000
            comparison.append({'t_s':t,'hud_m':obs,'model_m':pred,'model_minus_hud_m':pred-obs})
    # Deliberately vary hidden, unmeasured parameters. A capture here is only a
    # model envelope event, not a prediction of whether real hardware survives.
    cases=[]
    perturbations=[('dry_mass_minus20',{'dry_mass':120000.},{}),('dry_mass_plus20',{'dry_mass':180000.},{}),('wind_cross_5',{'wind_y':5.},{}),('wind_head_5',{'wind_x':5.},{}),('ignition_late1',{'ignition':10.},{}),('thrust_minus10',{'thrust_per_engine':2205000.},{}),('drag_plus20',{'cd_broadside':1.26},{}),('initial_lateral_20',{}, {'y':20.}),('engine_off',{}, {'powered':False})]
    for name,conf,state in perturbations:
        cc=Config(**conf);enabled=state.pop('powered',True);ss=initial_state(cc,**state)
        _,res=simulate(cc,state=ss,end=40,dt=.04,powered=enabled);cases.append({'case':name,**res})
    report={'nominal':result,'hud_comparison_in_sample':comparison,'sensitivity_not_probabilities':cases,'interpretation':'Prototype physical consistency only. Not a validated S42 digital twin. All hidden parameters assumed. Capture = COM tolerance envelope, no contact solver.'}
    (out/'evaluation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))

if __name__=='__main__':main()
