"""Kinematic ideal-flow display, NOT compressible CFD or condensation prediction.

Quasi-steady infinite slip cylinder of radius 4.65 m, uniform still ambient air.
Tracer emission, lifetime and opacity are authored. No forces feed back to flight.
"""
import numpy as np
from .dynamics import matrix

RADIUS=4.65
LIFETIME=.80
COUNT=40

def cylinder_velocity(local,U,radius=RADIUS):
    """2D potential-cylinder transverse field plus uniform axial velocity."""
    p=np.atleast_2d(local);r2=np.maximum(np.sum(p[:,:2]**2,axis=1),radius**2)
    e=p[:,:2]/np.sqrt(r2[:,None]);u=np.tile(U,(len(p),1)).astype(float)
    # u=U + (a/r)^2 [U - 2 (U.e)e], no penetration at r=a.
    u[:,:2]+=(radius**2/r2)[:,None]*(U[:2]-2*np.sum(e*U[:2],axis=1)[:,None]*e)
    return u

def red_intensity(tilt_deg):
    f=np.clip((tilt_deg-10)/65,0,1)
    return .72*f*f*(3-2*f)

def advect_display(rows,step=.01,sample=.05):
    """rows: [t,pos xyz,velocity xyz, quaternion wxyz, tilt]."""
    h=np.asarray(rows);times=h[:,0];life=LIFETIME;dt=step
    # Deterministic particles, prefilling a steady initial field for a nonempty t=0.
    red_floor=.72
    p=np.zeros((COUNT,3));born=np.full(COUNT,-999.);out=[];min_radius=1e9;guards=0
    def state(t):
        t=max(0,t);j=min(len(h)-2,max(0,np.searchsorted(times,t)-1));f=np.clip((t-times[j])/(times[j+1]-times[j]),0,1)
        row=h[j]*(1-f)+h[j+1]*f;q=row[7:11];q=q/np.linalg.norm(q)
        return row[1:4],row[4:7],matrix(q),row[11]
    def vel(points,position,v,R):
        b=(points-position)@R;U=R.T@(-v)
        return v+cylinder_velocity(b,U)@R.T
    for k in range(-round(life/dt),round(times[-1]/dt)+1):
        t=k*dt;position,v,R,tilt=state(t);U=R.T@(-v)
        for j in range(COUNT):
            phase=j/COUNT*life
            new_birth=np.floor((t+life-phase)/life)*life-life+phase
            if new_birth>born[j]+1e-7:
                radial=U[:2];norm=np.linalg.norm(radial)
                if norm>8:
                    incoming=-radial/norm;cross=np.array([-incoming[1],incoming[0]])
                    offset=(((j*17)%41)/40-.5)*9
                    bxy=incoming*(RADIUS+1.2)+cross*offset
                    bz=-22+((j*13)%39)
                else:
                    a=j*2.399963;bxy=np.array([np.cos(a),np.sin(a)])*(RADIUS+.6)
                    bz=-27 if U[2]>=0 else 27
                p[j]=position+R@np.r_[bxy,bz];born[j]=new_birth
        if k>-round(life/dt):
            # Midpoint RK2 in WORLD coordinates. Far-field air remains still.
            pp,vv,rr,_=state(t-dt);a=vel(p,pp,vv,rr);pm,vm,rm,_=state(t-dt/2)
            p+=dt*vel(p+a*dt/2,pm,vm,rm)
        # A numerical display guard only, recorded as such; not a fluid boundary solver.
        b=(p-position)@R;r=np.linalg.norm(b[:,:2],axis=1);inside=(r<RADIUS)&(np.abs(b[:,2])<27)
        guards+=int(inside.sum());b[inside,:2]*=(RADIUS/np.maximum(r[inside],1e-9))[:,None];p[inside]=position+b[inside]@R.T
        min_radius=min(min_radius,float(np.min(np.linalg.norm(b[np.abs(b[:,2])<26,:2],axis=1))) if np.any(np.abs(b[:,2])<26) else 1e9)
        if k>=0:red_floor=min(red_floor,float(red_intensity(tilt)))
        if k>=0 and k%round(sample/dt)==0:
            age=np.clip((t-born)/life,0,1);alpha=np.sin(np.pi*age)**2*.40
            out.append([round(t,3),round(red_floor,4),np.round(np.c_[p,alpha],3).tolist()])
    return out,{'guard_applications':guards,'minimum_tracer_radius_m':min_radius,'step_s':step,'sample_s':sample}
