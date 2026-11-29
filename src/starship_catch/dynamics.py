"""Six-degree-of-freedom rigid-body terminal-descent model.

Research prototype. Vehicle state is integrated, not set from a keyframed path.
Public geometry does not identify the hidden flight parameters. Every numerical
parameter below except generic dimensions is an assumption, not S42 telemetry.
"""
from dataclasses import dataclass, asdict
import numpy as np
from scipy.spatial.transform import Rotation

G0=9.80665

@dataclass
class Config:
    dry_mass: float=150_000.0 # assumed, not published S42 dry mass
    fuel_mass: float=25_000.0 # assumed remaining landing propellant
    length: float=52.0       # generic SpaceX Ship dimensions, not survey of S42
    diameter: float=9.0
    thrust_per_engine: float=2_450_000.0 # assumed operational upper bound
    isp: float=330.0         # assumed effective specific impulse
    min_throttle: float=0.20 # assumed; no S42 throttle curve available
    max_gimbal_deg: float=15.0 # assumed actuator envelope
    cd_axial: float=0.45
    cd_broadside: float=1.05
    flap_moment_coefficient: float=0.08
    ignition: float=9.0      # working observation-aligned hypothesis, not flight clock
    ignition_offsets: tuple=(0.,0.,0.) # zero defaults preserve the original study
    three_engine_duration: float=13.0 # hypothesis; primary timing study is separate
    two_engine_end_after_ignition: float=18.0
    target_time: float=30.0
    catch_height: float=100.0 # model COM target; not measured catch altitude
    lateral_kp: float=.12
    lateral_kd: float=.8
    attitude_kp: float=4.0
    attitude_kd: float=4.0
    wind_x: float=0.0
    wind_y: float=0.0


def qmul(a,b):
    aw,ax,ay,az=a; bw,bx,by,bz=b
    return np.array([aw*bw-ax*bx-ay*by-az*bz,
                     aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx,
                     aw*bz+ax*by-ay*bx+az*bw])


def matrix(q):
    q=np.asarray(q); q=q/np.linalg.norm(q)
    return Rotation.from_quat(np.r_[q[1:],q[0]]).as_matrix()


def initial_state(c, x=-200.,y=0.,z=2000.,vx=15.,vy=0.,vz=-120.,tilt=88.):
    quat=Rotation.from_euler('y',tilt,degrees=True).as_quat()
    return np.r_[x,y,z,vx,vy,vz,quat[3],quat[:3],0.,0.,0.,c.dry_mass+c.fuel_mass]


def forces(t,s,c,powered=True):
    pos=s[:3]; vel=s[3:6]; R=matrix(s[6:10]); w=s[10:13]; mass=max(s[13],c.dry_mass)
    up=R[:,2]; wind=np.array([c.wind_x,c.wind_y,0.]); vrel=vel-wind
    speed=np.linalg.norm(vrel); vhat=vrel/max(speed,1e-12)
    cosine=abs(np.dot(up,vhat)); rho=1.225*np.exp(-max(pos[2],0.)/8500.)
    projected=(np.pi*c.diameter**2/4)*cosine+c.length*c.diameter*np.sqrt(max(0.,1-cosine**2))
    cd=c.cd_axial*cosine**2+c.cd_broadside*(1-cosine**2)
    drag=-.5*rho*speed**2*projected*cd*vhat
    gravity=np.array([0.,0.,-G0*(6_371_000/(6_371_000+max(pos[2],0.)))**2])
    inertia=np.array([mass*(3*(c.diameter/2)**2+c.length**2)/12]*2+[mass*(c.diameter/2)**2/2])
    torque=np.zeros(3); thrust=np.zeros(3); engines=0; throttle=0.; gimbal=0.
    if powered and t>=c.ignition and s[13]>c.dry_mass:
        # Zero-effort miss / velocity feedback. Terminal time is an assumed goal.
        # No observed trajectory is interpolated here.
        tg=max(c.target_time-t,1.0); target=np.array([0.,0.,c.catch_height]); vf=np.array([0.,0.,-.35])
        acc=6*(target-pos)/(tg*tg)-(4*vel+2*vf)/tg
        # Keep lateral demands inside a plausible terminal approach cone.
        acc[:2]=np.clip(-c.lateral_kp*pos[:2]-c.lateral_kd*vel[:2],-4.0,4.0)
        acc[2]=np.clip(acc[2],-4.,25.)
        desired=mass*(acc-gravity)-drag
        # Do not command downward-pointing rocket thrust.
        desired[2]=max(desired[2],(.9 if t<c.ignition+3 else .08)*mass*G0)
        desired[:2]=np.clip(desired[:2],-desired[2]*.30,desired[2]*.30)
        F=np.linalg.norm(desired)
        desired_up=desired/max(F,1e-12)
        error_world=np.cross(up,desired_up)
        # Robust antiparallel case not encountered by nominal descent.
        error_body=R.T@error_world
        torque_wanted=inertia*(c.attitude_kp*error_body-c.attitude_kd*w)
        engines=sum(t>=c.ignition+offset for offset in c.ignition_offsets)
        if t>=c.ignition+c.three_engine_duration:engines=min(engines,2)
        if t>=c.ignition+c.two_engine_end_after_ignition:engines=min(engines,1)
        cap=engines*c.thrust_per_engine
        total=np.clip(np.dot(desired,up),cap*c.min_throttle,cap)
        # Gimballed engine force and its coupled torque at the nozzle.
        lever=c.length*.40
        transverse=np.array([-torque_wanted[1]/lever,torque_wanted[0]/lever])
        norm=np.linalg.norm(transverse); bound=total*np.sin(np.deg2rad(c.max_gimbal_deg))
        if norm>bound: transverse*=bound/max(norm,1e-12)
        Fbody=np.r_[transverse,np.sqrt(max(0.,total**2-transverse@transverse))]
        thrust=R@Fbody
        torque=np.cross(np.array([0.,0.,-lever]),Fbody)
        # Explicit simplified flap moment actuator, limited by dynamic pressure.
        residual=torque_wanted-torque
        moment_bound=.5*rho*speed**2*c.length*c.diameter*(c.length/4)*c.flap_moment_coefficient
        flap=np.clip(residual,-moment_bound,moment_bound)
        flap[2]=np.clip(-inertia[2]*2*w[2],-moment_bound*.1,moment_bound*.1)
        torque+=flap
        throttle=total/max(cap,1.);gimbal=np.rad2deg(np.arcsin(np.linalg.norm(transverse)/max(total,1)))
    else:
        # Idealised passive/aero attitude hold during the belly-first phase.
        # This simplified stabilisation is disclosed and must be sensitivity-tested.
        moment_bound=.5*rho*speed**2*c.length*c.diameter*(c.length/4)*c.flap_moment_coefficient
        desired_up=np.array([1.,0.,0.]);error=R.T@np.cross(up,desired_up)
        torque=np.clip(inertia*(1.5*error-2*w),-moment_bound,moment_bound)
    total=np.linalg.norm(thrust)
    return thrust,drag,gravity,torque,inertia,{'engines':engines,'throttle':throttle,'gimbal_deg':gimbal,'thrust_n':total,'drag_n':np.linalg.norm(drag)}


def rhs(t,s,c,powered=True):
    F,D,g,tau,I,meta=forces(t,s,c,powered)
    q=s[6:10]/np.linalg.norm(s[6:10]); omega=s[10:13]
    ds=np.zeros(14); ds[:3]=s[3:6]; ds[3:6]=(F+D)/max(s[13],c.dry_mass)+g
    ds[6:10]=.5*qmul(q,np.r_[0.,omega])
    ds[10:13]=(tau-np.cross(omega,I*omega))/I
    ds[13]=-meta['thrust_n']/(c.isp*G0)
    return ds


def simulate(c=None,dt=.02,end=34.,state=None,powered=True):
    c=c or Config(); s=initial_state(c) if state is None else state.copy()
    history=[]; caught=False; reason='time_limit'
    for t in np.arange(0,end+dt/2,dt):
        F,D,g,tau,I,meta=forces(t,s,c,powered)
        R=matrix(s[6:10]); tilt=np.rad2deg(np.arccos(np.clip(R[2,2],-1,1)))
        history.append(np.r_[t,s,tilt,meta['engines'],meta['throttle'],meta['gimbal_deg'],meta['thrust_n'],meta['drag_n']])
        # A modelled COM plane and tolerance box, not a contact mechanics solver.
        if t>c.ignition and abs(s[2]-c.catch_height)<.5 and np.linalg.norm(s[:2])<3. and np.linalg.norm(s[3:5])<1. and abs(s[5])<2. and tilt<2.:
            caught=True;reason='capture_envelope';break
        if s[2]<c.catch_height-.5 and t>c.ignition:
            reason='missed_capture_plane';break
        if s[2]<0: reason='ground';break
        a=rhs(t,s,c,powered);b=rhs(t+dt/2,s+a*dt/2,c,powered);cc=rhs(t+dt/2,s+b*dt/2,c,powered);d=rhs(t+dt,s+cc*dt,c,powered)
        s=s+dt*(a+2*b+2*cc+d)/6;s[6:10]/=np.linalg.norm(s[6:10])
    h=np.array(history)
    return h,{'caught':bool(caught),'termination':reason,'time_s':float(h[-1,0]),'pos_m':h[-1,1:4].tolist(),'vel_m_s':h[-1,4:7].tolist(),'tilt_deg':float(h[-1,15]),'propellant_used_kg':float(h[0,14]-h[-1,14])}
