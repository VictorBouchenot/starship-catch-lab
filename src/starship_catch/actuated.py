"""Finite-response actuator extension. Parameters are hypotheses, not Raptor data."""
from dataclasses import dataclass
import numpy as np
from .dynamics import Config, initial_state, forces, matrix, qmul, G0
from .open_system import angular_acceleration,exit_specific_inertia

@dataclass
class Actuators:
    thrust_tau:float=.25
    thrust_slew_fraction_per_s:float=2.0
    gimbal_tau:float=.12
    gimbal_rate_deg_s:float=35.
    flap_tau:float=.15
    # Opt-in research closures. Defaults preserve the delivered reference.
    open_system_rotation:bool=False
    exit_radius_m:float=0.
    bound_actual_flap:bool=False
    transverse_inertia_scale:float=1.
    axial_inertia_scale:float=1.


def actuated_initial(c,**kwargs):
    return np.r_[initial_state(c,**kwargs),np.zeros(8)]


def actual(t,s,c,a,enabled=True):
    cmdF,D,g,cmdTau,I,meta=forces(t,s[:14],c,enabled)
    R=matrix(s[6:10]);lever=c.length*.40
    engine=np.maximum(s[14:17],0.)
    if s[13]<=c.dry_mass:engine=np.zeros(3)
    T=float(sum(engine));gimb=s[17:19]
    perp=np.sin(gimb);n=np.linalg.norm(perp)
    if n>.5:perp*=.5/n
    Fb=T*np.r_[perp,np.sqrt(max(0.,1-perp@perp))]
    # Rebound the realised moment when the optional finite-authority closure is on.
    # Lagging moment alone can retain authority after dynamic pressure vanishes.
    speed=np.linalg.norm(s[3:6]-np.array([c.wind_x,c.wind_y,0.]));rho=1.225*np.exp(-max(s[2],0.)/8500.)
    bound=.5*rho*speed**2*c.length*c.diameter*(c.length/4)*c.flap_moment_coefficient
    flap=np.clip(s[19:22],-bound,bound) if a.bound_actual_flap else s[19:22]
    F=R@Fb;Tau=np.cross([0.,0.,-lever],Fb)+flap
    I=I*np.array([a.transverse_inertia_scale,a.transverse_inertia_scale,a.axial_inertia_scale])
    if np.any(I<=0):raise ValueError('Inertia scales must be positive')
    commanded=R.T@cmdF;CT=np.linalg.norm(commanded)
    cg=np.arcsin(np.clip(commanded[:2]/max(CT,1e-10),-.99,.99))
    n_eng=int(meta['engines']);targets=np.zeros(3)
    if n_eng:targets[:n_eng]=CT/n_eng
    if not enabled or s[13]<=c.dry_mass:targets*=0
    rate=c.thrust_per_engine*a.thrust_slew_fraction_per_s
    edot=np.clip((targets-engine)/a.thrust_tau,-rate,rate)
    gdot=np.clip((cg-gimb)/a.gimbal_tau,-np.deg2rad(a.gimbal_rate_deg_s),np.deg2rad(a.gimbal_rate_deg_s))
    cmdflap=cmdTau-np.cross([0.,0.,-lever],Fb)
    # Flap authority is physical, not an unlimited cancellation term.
    speed=np.linalg.norm(s[3:6]-np.array([c.wind_x,c.wind_y,0.]));rho=1.225*np.exp(-max(s[2],0.)/8500.)
    bound=.5*rho*speed**2*c.length*c.diameter*(c.length/4)*c.flap_moment_coefficient
    cmdflap=np.clip(cmdflap,-bound,bound)
    fdot=(cmdflap-s[19:22])/a.flap_tau
    return F,D,g,Tau,I,np.r_[edot,gdot,fdot],{'engines_commanded':n_eng,'engines_actual':int(sum(engine>c.thrust_per_engine*.03)),'thrust_n':T,'gimbal_deg':float(np.rad2deg(np.linalg.norm(gimb))),'throttle':CT/max(n_eng*c.thrust_per_engine,1)}


def derivative(t,s,c,a,enabled=True):
    F,D,g,tau,I,act,meta=actual(t,s,c,a,enabled)
    ds=np.zeros(22);ds[:3]=s[3:6];ds[3:6]=(F+D)/max(c.dry_mass,s[13])+g
    ds[6:10]=.5*qmul(s[6:10]/np.linalg.norm(s[6:10]),np.r_[0.,s[10:13]])
    ds[10:13]=(tau-np.cross(s[10:13],I*s[10:13]))/I
    ds[13]=-meta['thrust_n']/(c.isp*G0)
    if a.open_system_rotation:
        ds[10:13]=angular_acceleration(s[10:13],tau,I,max(s[13],c.dry_mass),-ds[13],exit_specific_inertia(c.length*.4,a.exit_radius_m))
    ds[14:]=act
    return ds


def simulate_actuated(c=None,a=None,dt=.01,end=38.,state=None,enabled=True,stop_envelope=True):
    c=c or Config();a=a or Actuators();s=actuated_initial(c) if state is None else state.copy()
    rows=[];reason='time_limit';caught=False
    for t in np.arange(0,end+dt/2,dt):
        _,_,_,_,_,_,meta=actual(t,s,c,a,enabled)
        tilt=np.rad2deg(np.arccos(np.clip(matrix(s[6:10])[2,2],-1,1)))
        # Same first21 columns as baseline. Actual actuator states kept separately after.
        rows.append(np.r_[t,s[:14],tilt,meta['engines_actual'],meta['throttle'],meta['gimbal_deg'],meta['thrust_n'],0.,s[14:]])
        if stop_envelope and t>c.ignition and abs(s[2]-c.catch_height)<.5 and np.linalg.norm(s[:2])<3 and np.linalg.norm(s[3:5])<1 and abs(s[5])<2 and tilt<2:
            caught=True;reason='capture_envelope';break
        if stop_envelope and s[2]<c.catch_height-.5 and t>c.ignition:reason='missed_capture_plane';break
        k1=derivative(t,s,c,a,enabled);k2=derivative(t+dt/2,s+dt*k1/2,c,a,enabled);k3=derivative(t+dt/2,s+dt*k2/2,c,a,enabled);k4=derivative(t+dt,s+dt*k3,c,a,enabled)
        s+=dt*(k1+2*k2+2*k3+k4)/6;s[6:10]/=np.linalg.norm(s[6:10]);s[14:17]=np.maximum(s[14:17],0)
        if s[2]<0:reason='ground';break
    h=np.array(rows)
    return h,{'caught':caught,'termination':reason,'time_s':float(h[-1,0]),'pos_m':h[-1,1:4].tolist(),'vel_m_s':h[-1,4:7].tolist(),'tilt_deg':float(h[-1,15]),'propellant_used_kg':float(h[0,14]-h[-1,14])}
