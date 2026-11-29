"""Conditional entry reference, NOT Starship wall thermometry.

US-1976 lower-atmosphere layers, limited here to geometric 0..80 km.
Sutton-Graves cold-wall stagnation relation for a reference axisymmetric blunt
body. The caller's air-relative speed and nose radius are assumptions, not HUD
facts. This module must not be used for the terminal 2 km catch simulation.

Sources and domain qualifications: research/entry-heating-scope.md.
"""
import math

EARTH_GEOPOTENTIAL_RADIUS_M = 6356766.0
G0 = 9.80665
HYDROSTATIC_K_PER_M = 0.0341631947
R_AIR = G0 / HYDROSTATIC_K_PER_M
EARTH_SUTTON_GRAVES_SI = 1.74153e-4
LAYERS = ((0., -.0065), (11000., 0.), (20000., .001),
          (32000., .0028), (47000., 0.), (51000., -.0028),
          (71000., -.002))


def standard_atmosphere(geometric_altitude_m):
    """Return reference T [K], p [Pa], rho [kg/m3]; not flight-day weather."""
    z = float(geometric_altitude_m)
    if not math.isfinite(z) or not 0 <= z <= 80000:
        raise ValueError('Reference atmosphere restricted to geometric 0..80 km')
    h = EARTH_GEOPOTENTIAL_RADIUS_M * z / (EARTH_GEOPOTENTIAL_RADIUS_M + z)
    temperature, pressure = 288.15, 101325.
    for i, (base, lapse) in enumerate(LAYERS):
        top = LAYERS[i + 1][0] if i + 1 < len(LAYERS) else h
        dh = min(h, top) - base
        new_temperature = temperature + lapse * dh
        if lapse:
            pressure *= (temperature / new_temperature) ** (HYDROSTATIC_K_PER_M / lapse)
        else:
            pressure *= math.exp(-HYDROSTATIC_K_PER_M * dh / temperature)
        temperature = new_temperature
        if h <= top:
            return {'temperature_k': temperature, 'pressure_pa': pressure,
                    'density_kg_m3': pressure / (R_AIR * temperature)}
    raise RuntimeError('Unreachable layer')


def cold_wall_stagnation_reference(density_kg_m3, assumed_airspeed_m_s,
                                    reference_nose_radius_m=1.):
    """W/m2, for a stated reference body, NOT absorbed whole-craft power.

    The 3 km/s numerical guard prevents use on the catch descent. It is not a
    certification of the correlation's other chemical/geometry assumptions.
    """
    rho, v, radius = map(float, (density_kg_m3, assumed_airspeed_m_s,
                                reference_nose_radius_m))
    if not all(map(math.isfinite, (rho, v, radius))) or rho <= 0 or radius <= 0:
        raise ValueError('Positive finite density/radius and finite speed required')
    if v < 3000.:
        raise ValueError('Hypersonic reference disabled below assumed 3 km/s')
    return EARTH_SUTTON_GRAVES_SI * math.sqrt(rho / radius) * v**3
