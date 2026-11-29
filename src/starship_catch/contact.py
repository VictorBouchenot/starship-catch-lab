"""Two-fitting compliant support model. Schematic geometry, NOT certified hardware.

Unilateral Kelvin-Voigt normal contact plus regularised Coulomb friction.
There is no position snap, welded pose or prescribed vehicle motion.
"""
from dataclasses import dataclass
import numpy as np
from .actuated import Config,Actuators,actuated_initial,derivative,actual,matrix

@dataclass
class CatchRig:
    fitting_z:float=14.0       # assumed offset from COM, below forward flaps
    fitting_y:float=4.7
    support_z:float=114.5     # assumed local rig height, not flight survey
    support_half_length:float=8.0
    support_half_width:float=.40
    support_depth:float=.6  # finite top-contact layer; no catch from arbitrarily below
    open_extra:float=3.0
    close_start:float=27.0
    close_duration:float=1.5
    stiffness:float=4_000_000. # each fitting, N/m; illustrative compliance only
    damping:float=350_000.    # each fitting, N/(m/s); no measured load data
    friction:float=.45


def contact_forces(t,s,rig):
    R=matrix(s[6:10]);w_world=R@s[10:13];Fc=np.zeros(3);torque=np.zeros(3);loads=[];gaps=[]
    closed=np.clip((t-rig.close_start)/rig.close_duration,0,1)
    for side in [-1,1]:
        rb=np.array([0.,side*rig.fitting_y,rig.fitting_z]);rw=R@rb
        point=s[:3]+rw;velocity=s[3:6]+np.cross(w_world,rw)
        pad_y=side*(rig.fitting_y+rig.open_extra*(1-closed))
        inside=abs(point[0])<rig.support_half_length and abs(point[1]-pad_y)<rig.support_half_width
        penetration=rig.support_z-point[2]
        N=max(0.,rig.stiffness*penetration-rig.damping*velocity[2]) if inside and 0<penetration<rig.support_depth else 0.
        tangent=velocity[:2];tv=np.linalg.norm(tangent)
        friction=-rig.friction*N*tangent/max(tv,.15)
        f=np.r_[friction,N];Fc+=f;torque+=np.cross(rb,R.T@f)
        loads.append(N);gaps.append(-penetration)
    return Fc,torque,loads,gaps,float(closed)


def simulate_contact(c=None,a=None,rig=None,dt=.01,end=36.,state=None,enabled=True):
    c=c or Config(attitude_kd=6.);a=a or Actuators();rig=rig or CatchRig()
    s=actuated_initial(c) if state is None else state.copy();latched=False;touch_start=None;history=[];latch_time=None
    def rhs(t,ss,engine_enable):
        ds=derivative(t,ss,c,a,engine_enable);Fc,tau,_,_,_=contact_forces(t,ss,rig)
        I=actual(t,ss,c,a,engine_enable)[4]
        ds[3:6]+=Fc/max(ss[13],c.dry_mass);ds[10:13]+=tau/I
        return ds
    for t in np.arange(0,end+dt/2,dt):
        en=enabled and not latched
        F,D,g,tau,I,act,meta=actual(t,s,c,a,en)
        Fc,ctau,loads,gaps,closed=contact_forces(t,s,rig)
        if min(loads)>1000.:
            if touch_start is None:touch_start=t
            if not latched and t-touch_start>=.05:latched=True;latch_time=t
        else:touch_start=None
        tilt=np.rad2deg(np.arccos(np.clip(matrix(s[6:10])[2,2],-1,1)))
        history.append(np.r_[t,s[:14],tilt,meta['engines_actual'],meta['throttle'],meta['gimbal_deg'],meta['thrust_n'],np.linalg.norm(D),loads,gaps,closed,int(latched),s[14:]])
        k1=rhs(t,s,en);k2=rhs(t+dt/2,s+k1*dt/2,en);k3=rhs(t+dt/2,s+k2*dt/2,en);k4=rhs(t+dt,s+k3*dt,en)
        s+=dt*(k1+2*k2+2*k3+k4)/6;s[6:10]/=np.linalg.norm(s[6:10]);s[14:17]=np.maximum(s[14:17],0);s[13]=max(s[13],c.dry_mass)
        if s[2]<0:break
    h=np.array(history);tail=h[h[:,0]>h[-1,0]-1]
    stable=latched and np.max(np.linalg.norm(tail[:,4:7],axis=1))<.25 and np.max(tail[:,15])<2 and np.min(tail[:,21:23])>1000.
    return h,{'supported':bool(stable),'contact_time_s':None if latch_time is None else float(latch_time),'peak_each_support_n':np.max(h[:,21:23],axis=0).tolist(),'last_pos_m':h[-1,1:4].tolist(),'last_speed_m_s':float(np.linalg.norm(h[-1,4:7])),'last_tilt_deg':float(h[-1,15]),'propellant_used_kg':float(h[0,14]-h[-1,14]),'interpretation':'Assumed compliant supports and interface. No real hardware load/clearance validation.'}
