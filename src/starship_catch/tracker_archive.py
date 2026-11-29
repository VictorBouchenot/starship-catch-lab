"""Read-only geometry for a community archive of the public Starship tracker.

No corrected tracks, missing-position reconstruction, attitude, mass, thrust or
instantaneous measured velocity are inferred. Derivatives are finite-stencil
estimates. A complete position is required at every stencil point.
"""
import math
import numpy as np

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563
EARTH_OMEGA = 7.292115e-5


def geodetic_ecef(latitude_deg, longitude_deg, altitude_m):
    p, l = np.radians([latitude_deg, longitude_deg])
    e2 = WGS84_F * (2 - WGS84_F)
    n = WGS84_A / math.sqrt(1 - e2 * math.sin(p)**2)
    return np.array([(n + altitude_m) * math.cos(p) * math.cos(l),
                     (n + altitude_m) * math.cos(p) * math.sin(l),
                     (n * (1 - e2) + altitude_m) * math.sin(p)])


def enu_rotation(latitude_deg, longitude_deg):
    p, l = np.radians([latitude_deg, longitude_deg])
    return np.array([[-math.sin(l), math.cos(l), 0.],
                     [-math.sin(p)*math.cos(l), -math.sin(p)*math.sin(l), math.cos(p)],
                     [math.cos(p)*math.cos(l), math.cos(p)*math.sin(l), math.sin(p)]])


def finite_stencil_velocity(times, positions, index, maximum_gap_s=45.):
    """Unequal 3-point Lagrange derivative, with explicit time support.

    Not instantaneous telemetry. Never bridge an absent ECEF point or a gap.
    """
    if index <= 0 or index >= len(times) - 1:
        return None
    p = np.asarray(positions[index-1:index+2], dtype=float)
    h0, h1 = times[index]-times[index-1], times[index+1]-times[index]
    if (not np.all(np.isfinite(p)) or not 0 < h0 <= maximum_gap_s
            or not 0 < h1 <= maximum_gap_s):
        return None
    v = (-h1/(h0*(h0+h1))*p[0] + (h1-h0)/(h0*h1)*p[1]
         + h0/(h1*(h0+h1))*p[2])
    return {'velocity_ecef_m_s': v,
            'support_start_s': float(times[index-1]),
            'support_end_s': float(times[index+1]),
            'left_gap_s': float(h0), 'right_gap_s': float(h1)}


def merge_intervals(intervals):
    merged = []
    for a, b in sorted(intervals):
        if b < a:
            raise ValueError('Reversed interval')
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([float(a), float(b)])
    return merged


def intersect_interval_unions(left, right):
    return merge_intervals([(max(a,c), min(b,d)) for a,b in left for c,d in right
                            if max(a,c) <= min(b,d)])


def admissible_hud_clock_shifts(samples, altitude_intervals, band_m=100.,
                                datum_offset_m=0., search=(-15., 15.)):
    """Set-consistent shifts: HUD clock = archive schedule clock + shift.

    A raw ellipsoid altitude plus the stated datum offset is compared with a
    conservative HUD display band. This is calibration, not independent flight
    validation, a confidence region, proof of a clock fault or a datum estimate.
    Holes between supported HUD intervals are preserved.
    """
    admissible = [list(search)]
    per_sample = []
    for r in samples:
        h = r['alt'] + datum_offset_m
        compatible = merge_intervals([
            (q.start_mission_s-r['met_sched'], q.end_mission_s-r['met_sched'])
            for q in altitude_intervals
            if abs(q.value*1000-h) <= band_m
            and q.end_mission_s-r['met_sched'] >= search[0]
            and q.start_mission_s-r['met_sched'] <= search[1]])
        compatible = intersect_interval_unions(compatible, [search])
        admissible = intersect_interval_unions(admissible, compatible)
        per_sample.append({'schedule_mission_s': r['met_sched'],
                           'altitude_ellipsoid_m': r['alt'],
                           'admissible_shift_intervals_s': compatible})
    return {'common_shift_intervals_s': admissible, 'per_sample': per_sample}
