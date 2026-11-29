"""Derived trajectory diagnostics. Model outputs, NOT real-flight telemetry.

Fuel means total propellant (oxygen plus methane), not methane alone. Proper
acceleration excludes gravity and differs from coordinate acceleration. Drag
power is mechanical energy given to the flow, NOT vehicle heat absorption.
The calorically-perfect stagnation rise is a GAS temperature difference, not a
wall temperature. No hypersonic-entry heating or plume-to-wall flux is claimed.
"""
from pathlib import Path
import json,csv
import numpy as np
from scipy.integrate import trapezoid
from .dynamics import Config,G0
from .actuated import Actuators,actual
from .contact import CatchRig,simulate_contact,contact_forces

ROOT=Path(__file__).resolve().parents[2]
CP_AIR_ASSUMPTION=1005.


def acceleration_vectors(force,drag,contact,mass,gravity):
    proper=(force+drag+contact)/mass
    return proper+gravity,proper


def gas_stagnation_rise(speed,cp=CP_AIR_ASSUMPTION):
    return np.asarray(speed)**2/(2*cp)


def derive(history,c,rig=None,a=None):
    rig=rig or CatchRig();a=a or Actuators();m0=history[0,14];rows=[]
    wind=np.array([c.wind_x,c.wind_y,0.])
    for row in history:
        t=row[0];s=np.r_[row[1:15],row[27:35]];enabled=not bool(row[26])
        F,D,g,torque,I,act,meta=actual(t,s,c,a,enabled)
        Fc,tc,loads,gaps,closed=contact_forces(t,s,rig)
        net,proper=acceleration_vectors(F,D,Fc,s[13],g)
        speed=np.linalg.norm(s[3:6]-wind);rho=1.225*np.exp(-max(s[2],0.)/8500)
        power=max(0.,-float(D@(s[3:6]-wind)))
        rows.append({'time_s':float(t),'altitude_model_com_m':float(s[2]),'airspeed_m_s':float(speed),'propellant_flow_kg_s':float(meta['thrust_n']/(c.isp*G0)),'propellant_used_kg':float(m0-s[13]),'net_coordinate_acceleration_m_s2':float(np.linalg.norm(net)),'proper_acceleration_g0':float(np.linalg.norm(proper)/G0),'net_vertical_acceleration_m_s2':float(net[2]),'dynamic_pressure_pa':float(.5*rho*speed**2),'drag_dissipation_power_w':power,'gas_stagnation_rise_k':float(gas_stagnation_rise(speed)),'thrust_n':float(meta['thrust_n']),'each_support_max_n':float(max(loads))})
    return rows


def main():
    out=ROOT/'examples/qualification/trajectory-diagnostics';out.mkdir(parents=True,exist_ok=True)
    definitions=[('reference20',Config(attitude_kd=6.),'20% assumed; historical reference'),('throttle35',Config(attitude_kd=6.,min_throttle=.35),'35% assumed; same other inputs'),('throttle40',Config(attitude_kd=6.,min_throttle=.4),'40% assumed; same other inputs'),('wind5',Config(attitude_kd=6.,wind_y=5.),'20% assumed plus lateral wind 5m/s')]
    allcases=[]
    for name,c,note in definitions:
        if name=='reference20':
            h=np.loadtxt(ROOT/'examples/contact-nominal.csv',delimiter=',');result=json.loads((ROOT/'examples/contact-result.json').read_text())
        else:h,result=simulate_contact(c,dt=.02,end=37.)
        rows=derive(h,c)
        with (out/(name+'.csv')).open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
        integrated_flow=float(trapezoid([r['propellant_flow_kg_s'] for r in rows],[r['time_s'] for r in rows]))
        summary={'id':name,'assumption_note':note,'supported_in_model':result['supported'],'duration_s':rows[-1]['time_s'],'propellant_used_kg':rows[-1]['propellant_used_kg'],'integrated_propellant_flow_kg':integrated_flow,'mass_flow_integral_difference_kg':integrated_flow-rows[-1]['propellant_used_kg'],'peak_flow_kg_s':max(r['propellant_flow_kg_s'] for r in rows),'peak_proper_g0':max(r['proper_acceleration_g0'] for r in rows),'peak_net_acceleration_m_s2':max(r['net_coordinate_acceleration_m_s2'] for r in rows),'peak_dynamic_pressure_pa':max(r['dynamic_pressure_pa'] for r in rows),'peak_drag_power_w':max(r['drag_dissipation_power_w'] for r in rows),'peak_gas_stagnation_rise_k':max(r['gas_stagnation_rise_k'] for r in rows),'rows':rows[::max(1,round(.1/(h[1,0]-h[0,0]))) ]}
        allcases.append(summary);print({k:v for k,v in summary.items() if k!='rows'})
    report={'scope':'Derived outputs of hypothetical terminal-descent models beginning at 2km. No flight validation. Failed cases do not achieve an equivalent result and cannot establish optimal propellant cost.','thermal_scope':'Mechanical aerodynamic dissipation and calorically-perfect GAS stagnation rise only. Neither is wall heat flux, absorbed heat, or surface temperature. Reentry heating before 2km, inherited wall state and engine-plume heating are not modeled.','thermal_parameters':{'cp_air_assumed_j_kg_k':CP_AIR_ASSUMPTION},'sources':['https://www.grc.nasa.gov/www/BGH/stagtmp.html','https://www.grc.nasa.gov/WWW/k-12/airplane/isentrop.html','https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/specific-impulse/'],'cases':allcases}
    (out/'comparison.json').write_text(json.dumps(report,indent=2))

if __name__=='__main__':main()
