"""Explicit reduced open-system closure, not an identified Starship tank model.

Fixed body centre, retained inertia I=m*J, axisymmetric axial exhaust at the
engine plane, no net relative internal angular momentum. Outflow is positive.
The inertia derivative and angular-momentum flux must be used together.
"""
import numpy as np


def exit_specific_inertia(lever_m,radius_m=0.):
    if lever_m<0 or radius_m<0:raise ValueError('Exit geometry must be non-negative')
    return np.array([lever_m**2+radius_m**2/4]*2+[radius_m**2/2])


def angular_acceleration(omega,torque,inertia,mass,outflow_kg_s,exit_j):
    omega=np.asarray(omega,float);inertia=np.asarray(inertia,float);exit_j=np.asarray(exit_j,float)
    if mass<=0 or outflow_kg_s<0 or np.any(inertia<=0) or np.any(exit_j<0):raise ValueError('Invalid retained mass, inertia or outward flow')
    inertia_rate=-outflow_kg_s*inertia/mass
    transport=-inertia_rate*omega-outflow_kg_s*exit_j*omega
    return (np.asarray(torque)-np.cross(omega,inertia*omega)+transport)/inertia
