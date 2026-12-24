"""Preliminary vertical braking envelope; standard library only.
Run: python3 modeling/edf_envelope.py
T/W means reference maximum thrust / weight. No catch-success claim.
"""
import csv
import math
from pathlib import Path

G = 9.80665
OUT = Path(__file__).resolve().parent

def stop_distance(ratio, speed, tau=0.15, delay=0.035, retention=0.8,
                  tilt_deg=10, initial='hover', dt=0.001):
    # Thrust normalized by weight. Starts at hover thrust, or motor-off.
    thrust = 1.0 if initial == 'hover' else 0.0
    v, distance, time = speed, 0.0, 0.0
    cosine = math.cos(math.radians(tilt_deg))
    maximum = ratio * retention
    if maximum * cosine <= 1:
        return math.inf
    for _ in range(int(30 / dt)):
        target = (1.0 if initial == 'hover' else 0.0) if time < delay else maximum
        # Exact first-order actuator integration and exact mean thrust this step.
        decay = math.exp(-dt / tau)
        mean_thrust = target + (thrust-target)*tau/dt*(1-decay)
        next_thrust = target + (thrust-target)*decay
        acceleration = G * (1 - mean_thrust * cosine)
        next_v = v + acceleration*dt
        if next_v <= 0:
            fraction = v/(v-next_v)
            return distance + 0.5*v*dt*fraction
        distance += 0.5*(v+next_v)*dt
        v, thrust, time = next_v, next_thrust, time+dt
    return math.inf

def threshold(speed, distance, **kwargs):
    lo, hi = 1.0, 20.0
    for _ in range(40):
        mid = (lo+hi)/2
        if stop_distance(mid, speed, **kwargs) <= distance:
            hi = mid
        else:
            lo = mid
    return hi

def main():
    cases = [(3,2),(5,2),(5,1),(8,3)]
    rows=[]
    for initial in ['hover','off']:
        for tau in [0.08,0.15,0.30]:
            for speed, distance in cases:
                r = threshold(speed,distance,tau=tau,initial=initial)
                rows.append(dict(initial=initial,tau_s=tau,speed_m_s=speed,
                    available_braking_m=distance,reference_TW_min=round(r,4),
                    ideal_no_lag_TW=round((1+speed**2/(2*G*distance))/(0.8*math.cos(math.radians(10))),4)))
    with (OUT/'braking_thresholds.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    sweep=[]
    for r in [1.3,1.5,1.8,2.0,2.2,2.5,2.8,3.0]:
        sweep.append(dict(reference_TW=r,stop_distance_from_5m_s=round(stop_distance(r,5),4),
            thrust_N_at_1_518kg=round(r*1.518*G,3)))
    with (OUT/'thrust_sweep.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=sweep[0]);w.writeheader();w.writerows(sweep)
    # Numerical convergence and monotonicity checks for this model.
    assert abs(stop_distance(2.2,5,dt=.001)-stop_distance(2.2,5,dt=.0005)) < .005
    assert all(sweep[i]['stop_distance_from_5m_s'] > sweep[i+1]['stop_distance_from_5m_s'] for i in range(len(sweep)-1))
    print('Nominal thresholds (hover start, tau=.15s):')
    for row in rows:
        if row['initial']=='hover' and row['tau_s']==.15: print(row)
    print('Sweep:', sweep)
    print('Numerical convergence and monotonicity checks passed.')

if __name__ == '__main__': main()
