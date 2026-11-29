"""Observation-constrained diagnostics, not an exact reconstruction or flight validation.

Only early altitude points enter the pre-burn fit. Engine-indicator timings and
terminal goal also come from this flight; later checks are not independent data.
"""
from dataclasses import asdict,replace
from pathlib import Path
import json
import numpy as np
from scipy.optimize import least_squares
from .dynamics import Config
from .actuated import actuated_initial,simulate_actuated
from .contact import CatchRig,simulate_contact

ROOT=Path(__file__).resolve().parents[2]
# Clip origin relative to displayed mission-clock 22:32:01 is approx 6.8 +/-0.2s.
# Indicator transitions are brackets, not engine pressure/start-command data.
TIMING={'ignition':8.7,'ignition_offsets':(0.,.6,1.),'three_engine_duration':10.9,'two_engine_end_after_ignition':17.3,'target_time':27.3}

def make_config(dry_mass=150000.,min_throttle=.4,**kwargs):
    return Config(dry_mass=dry_mass,min_throttle=min_throttle,attitude_kd=6.,**TIMING,**kwargs)

def preburn_fit():
    # β=Cd*A/m remains unidentified separately. Fit this ratio via Cd on a reference mass.
    def residual(v):
        c=make_config(cd_broadside=v[1]);s=actuated_initial(c,vz=v[0])
        h,_=simulate_actuated(c,dt=.05,end=8.,state=s,stop_envelope=False)
        raw=(np.interp([4.,8.],h[:,0],h[:,3])-[1500.,1200.])/100.
        interval=np.sign(raw)*np.maximum(abs(raw)-1.,0.)
        # Weak stated reference preference only picks one member of an admissible family.
        return np.r_[interval,.05*(v[0]+120.)/100.,.05*(v[1]-1.05)]
    fit=least_squares(residual,[-120.,1.05],bounds=([-200.,.3],[-60.,2.] ),diff_step=.002,xtol=1e-7,ftol=1e-7,gtol=1e-7)
    return {'initial_vz_m_s':float(fit.x[0]),'reference_cd_broadside':float(fit.x[1]),'reference_total_mass_kg':175000.,'interval_and_reference_residual':residual(fit.x).tolist(),'warning':'Interval-aware calibration: points inside the conservative +/-100m display intervals carry zero error. A stated weak reference preference selects one admissible initial-speed/drag pair, not an identified flight value.'}

def main():
    out=ROOT/'examples/qualification';out.mkdir(exist_ok=True)
    fit=preburn_fit();cases=[]
    for throttle in [.2,.35,.4]:
      for dry in [125000.,150000.,175000.,200000.,225000.,250000.]:
        scale=(dry+25000.)/175000.
        c=make_config(dry_mass=dry,min_throttle=throttle,cd_broadside=fit['reference_cd_broadside']*scale,cd_axial=.45*scale,flap_moment_coefficient=.08*scale)
        s=actuated_initial(c,vz=fit['initial_vz_m_s'])
        # Arm timing below is an assumption to test, not an extracted hardware command.
        rig=CatchRig(close_start=24.5,close_duration=1.3)
        h,r=simulate_contact(c,rig=rig,dt=.04,end=34.,state=s)
        times=[0.,4.,8.,12.,16.,20.,24.,28.,32.]
        z=np.interp(times,h[:,0],h[:,3]);obs=np.array([2000.,1500.,1200.,800.,500.,300.,200.,100.,100.])
        # Post-burn points12/16/20 are diagnostics, not part of the two-point fit.
        excess=np.maximum(abs(z[3:6]-obs[3:6])-100.,0.)
        item={'dry_mass_kg':dry,'minimum_throttle_assumption':throttle,'config':asdict(c),'initial_vz_m_s':fit['initial_vz_m_s'],'sample_times_s':times,'altitudes_m':z.tolist(),'hud_central_m':obs.tolist(),'postburn_12_16_20_interval_excess_rms_m':float(np.sqrt(np.mean(excess**2))),'result':r}
        cases.append(item)
    report={'timing_hypothesis':TIMING,'preburn_fit':fit,'cases':cases,'interpretation':'Parameter-family diagnostic only. Cd and initial speed are fitted to two early rounded altitude readings. Engine timings and terminal goal also use this flight. Arm geometry, closure timing and contact properties remain assumed. No independent flight validation.'}
    (out/'parameter-family.json').write_text(json.dumps(report,indent=2))
    print('PREBURN',json.dumps(fit))
    for t in [.2,.35,.4]:
        a=sorted([c for c in cases if c['minimum_throttle_assumption']==t],key=lambda c:c['postburn_12_16_20_interval_excess_rms_m'])
        print('THROTTLE',t,'BEST',[(c['dry_mass_kg'],round(c['postburn_12_16_20_interval_excess_rms_m'],1),c['result']['supported'],[round(z) for z in c['altitudes_m'][3:7]]) for c in a[:3]])

if __name__=='__main__':main()
