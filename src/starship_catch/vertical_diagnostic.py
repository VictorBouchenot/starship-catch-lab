"""A constrained 1-D diagnostic, NOT a 6-DOF or real-flight solution.

A time-varying attitude is frozen from the earlier hypothetical 6-DOF controller.
The translational subproblem anticipates the observed engine-count schedule. It
uses sequential linear programs with frozen drag/mass in each subproblem. A
successful solution only establishes this restricted numerical feasibility, not
that the attitude, hardware, terminal height or flight parameters are correct.
"""
from pathlib import Path
from dataclasses import asdict
import json
import numpy as np
from scipy.optimize import linprog
from .qualification import make_config
from .actuated import actuated_initial,simulate_actuated
from .dynamics import G0

ROOT=Path(__file__).resolve().parents[2]


def diagnostic(dry_mass=200000.,minimum=.4,dt=.1):
    horizon=27.3;N=round(horizon/dt);t=np.arange(N+1)*dt;mid=(t[:-1]+t[1:])/2
    ref=make_config(dry_mass=150000.,min_throttle=.2)
    h,_=simulate_actuated(ref,dt=.05,end=horizon,stop_envelope=False)
    theta=np.deg2rad(np.interp(mid,h[:,0],h[:,15]))
    # Assumed attitude profile, not measured body pitch. Gimbal angle ignored here.
    cosine=np.maximum(np.cos(theta),0.)
    n=np.array([sum(x>=ref.ignition+o for o in ref.ignition_offsets) if x>=ref.ignition else 0 for x in mid])
    n[mid>=ref.ignition+ref.three_engine_duration]=np.minimum(n[mid>=ref.ignition+ref.three_engine_duration],2)
    n[mid>=ref.ignition+ref.two_engine_end_after_ignition]=np.minimum(n[mid>=ref.ignition+ref.two_engine_end_after_ignition],1)
    bounds=list(zip(n*2.45*minimum,n*2.45))+[(0,None)]*(N-1)
    objective=np.r_[np.full(N,dt),np.full(N-1,.002)]
    variation=np.zeros((2*(N-1),2*N-1))
    for i in range(N-1):
        variation[2*i,i:i+2]=[-1,1];variation[2*i,N+i]=-1
        variation[2*i+1,i:i+2]=[1,-1];variation[2*i+1,N+i]=-1
    fuel=25000.;mass0=dry_mass+fuel
    z=np.interp(t,h[:,0],h[:,3]);v=np.interp(t,h[:,0],h[:,6]);m=mass0-np.linspace(0,13000,N+1)
    # Hold the assumed aerodynamic coefficients fixed across mass hypotheses.
    # Changing mass does not itself change the vehicle drag coefficient.
    area=np.pi*4.5**2*cosine+52*9*np.sin(theta)
    cd=.45*cosine**2+1.05*np.sin(theta)**2
    last=None
    for iteration in range(50):
        zm=(z[:-1]+z[1:])/2;vm=(v[:-1]+v[1:])/2;mm=(m[:-1]+m[1:])/2
        drag=-.5*1.225*np.exp(-np.maximum(zm,0)/8500)*np.abs(vm)*vm*area*cd/mm
        gravity=-G0*(6371000/(6371000+np.maximum(zm,0)))**2
        free=drag+gravity
        weights=np.maximum(t[:,None]-mid[None,:],0)*dt
        weights[t[:,None]<t[1:][None,:]]=0
        velocity=(t[:,None]>=t[1:][None,:])*dt
        gain=cosine*1e6/mm
        Z=weights*gain;V=velocity*gain
        zfree=2000-120*t+weights@free;vfree=-120+velocity@free
        pad=lambda A:np.c_[A,np.zeros((A.shape[0],N-1))]
        eq=pad(np.vstack([Z[-1],V[-1]]));beq=np.array([100.-zfree[-1],-.35-vfree[-1]])
        inequalities=[variation,pad(-Z),pad(V)]
        upper=[np.zeros(2*(N-1)),zfree,-vfree]
        for tt,obs in [(4.,1500.),(8.,1200.),(12.,800.),(16.,500.),(20.,300.),(24.,200.)]:
            idx=round(tt/dt);inequalities.extend([pad(Z[idx:idx+1]),pad(-Z[idx:idx+1])]);upper.extend([[obs+100-zfree[idx]],[zfree[idx]-(obs-100)]])
        # Quasi-static total-force envelope. No individual engine transient model.
        # Fuel is a mass budget, not a claim about true residual propellant.
        fuelrow=np.r_[np.full(N,dt*1e6/(ref.isp*G0)),np.zeros(N-1)][None,:]
        inequalities.append(fuelrow);upper.append([fuel])
        lp=linprog(objective,A_ub=np.vstack(inequalities),b_ub=np.concatenate(upper),A_eq=eq,b_eq=beq,bounds=bounds,method='highs')
        if not lp.success:return {'status':'linear_subproblem_infeasible','iteration':iteration,'message':lp.message,'dry_mass_assumption_kg':dry_mass,'min_throttle_assumption':minimum,'scope':'Failure of a frozen-coefficient subproblem is not proof of physical infeasibility.'}
        thrust=lp.x[:N]*1e6;newz=zfree+Z@lp.x[:N];newv=vfree+V@lp.x[:N];newm=mass0-np.r_[0,np.cumsum(thrust*dt/(ref.isp*G0))]
        change=max(np.max(abs(newz-z)),np.max(abs(newv-v)),np.max(abs(newm-m))/1000)
        # Check each discrete equation with updated mass, atmosphere and speed.
        nz=(newz[:-1]+newz[1:])/2;nv=(newv[:-1]+newv[1:])/2;nm=(newm[:-1]+newm[1:])/2
        nd=-.5*1.225*np.exp(-np.maximum(nz,0)/8500)*abs(nv)*nv*area*cd/nm
        ng=-G0*(6371000/(6371000+np.maximum(nz,0)))**2
        acc=nd+ng+cosine*thrust/nm
        resv=newv[1:]-newv[:-1]-dt*acc
        resz=newz[1:]-newz[:-1]-dt*newv[:-1]-.5*dt*dt*acc
        last={'max_local_velocity_residual_m_s':float(max(abs(resv))),'max_local_position_residual_m':float(max(abs(resz))),'max_iterate_change_scaled':float(change)}
        if max(abs(resv))<1e-5 and max(abs(resz))<1e-6:
            z,v,m=newz,newv,newm;break
        z=.5*z+.5*newz;v=.5*v+.5*newv;m=.5*m+.5*newm
    else:return {'status':'not_converged','dry_mass_assumption_kg':dry_mass,'min_throttle_assumption':minimum,'last_residual':last}
    return {'status':'converged_1d_diagnostic','scope':'Not a 6-DOF solution or flight reconstruction. Frozen assumed attitude; no engine lag/contact/tower collision validation. Same flight supplies coarse altitude intervals and timing.','dry_mass_assumption_kg':dry_mass,'initial_propellant_assumption_kg':fuel,'min_throttle_assumption':minimum,'iterations':iteration+1,'residual':last,'propellant_used_kg':float(mass0-m[-1]),'final_z_m':float(z[-1]),'final_v_m_s':float(v[-1]),'max_upward_velocity_m_s':float(max(v)),'time_s':t.tolist(),'height_m':z.tolist(),'vertical_velocity_m_s':v.tolist(),'mass_kg':m.tolist(),'thrust_midpoint_n':thrust.tolist(),'midpoint_time_s':mid.tolist(),'assumed_pitch_deg':np.rad2deg(theta).tolist(),'engine_count':n.tolist()}


def main():
    out=ROOT/'examples/qualification';out.mkdir(exist_ok=True)
    reports=[]
    cases=[(175000.,.4),(200000.,.4),(225000.,.4),(250000.,.4),
           (150000.,0.),(200000.,0.),(150000.,.2)]
    for mass,minimum in cases:
        r=diagnostic(mass,minimum);reports.append(r)
        print(mass,{k:v for k,v in r.items() if not isinstance(v,list)})
    (out/'constrained-vertical-diagnostics.json').write_text(json.dumps(reports,indent=2))

if __name__=='__main__':main()
