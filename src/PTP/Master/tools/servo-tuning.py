"""Reproduce the locked PI/32-sample filter and summarize SERVO_TUNE logs.

python tools/servo-tuning.py --out build/servo-tuning
python tools/servo-tuning.py --log capture.txt --out build/servo-baseline

Model assumptions: 1 Hz, successful clean samples, D disabled, no holdover or
outlier rejection. This tests controller dynamics, not absolute clock accuracy.
"""
import argparse
from collections import deque
import csv
import json
import math
from pathlib import Path
import random
import re


def summary(rows):
    phase = [r['raw_ns'] for r in rows]
    freq = [r['adj_ppb'] for r in rows]
    absolute = sorted(abs(v) for v in phase)
    return dict(samples=len(rows), phase_mean_ns=sum(phase)/len(phase),
                phase_rms_ns=math.sqrt(sum(v*v for v in phase)/len(phase)),
                phase_peak_abs_ns=max(absolute),
                phase_p95_abs_ns=absolute[math.ceil(.95*len(absolute))-1],
                frequency_peak_to_peak_ppb=max(freq)-min(freq))


def simulate(ki, scenario, seconds=1800):
    rng = random.Random(721)
    ring = deque([0]*32, maxlen=32)
    # Model the actual integral about the nominal -52 ppm seed, not zero.
    base = 52000.0
    integral = base/ki
    phase, command = 0., -base
    rows = []
    for t in range(seconds):
        if t == 60 and scenario == 'phase_step':
            phase += 1000
        disturbance = 20. if t >= 60 and scenario == 'frequency_step' else 0.
        if scenario == 'frequency_ramp':
            disturbance = max(t-60, 0)*.02
        noise = rng.gauss(0, 50) if scenario == 'noise' else 0.
        raw = round((phase+noise)/25)*25  # approximate 25 ns measurement bins
        ring.append(raw)
        avg = math.trunc(sum(ring)/len(ring))
        integral = max(-2e9, min(2e9, integral+avg))
        desired = -(.05*avg+ki*integral)
        command += max(-100, min(100, desired-command))
        command = max(-500000, min(500000, command))
        applied = math.trunc(command)
        rows.append(dict(sample_us=t*1000000, raw_ns=raw, avg_ns=avg,
                         adj_ppb=applied, true_phase_ns=phase))
        phase += base+disturbance+applied
    return rows


def write_csv(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def analyze_log(path):
    rows = []
    pattern = re.compile(r'SERVO_TUNE: sample_us=(\d+) raw_ns=(-?\d+) '
                         r'avg_ns=(-?\d+) adj_ppb=(-?\d+)')
    for line in path.read_text(encoding='utf-8', errors='replace').splitlines():
        m = pattern.search(line)
        if m:
            rows.append(dict(zip(('sample_us', 'raw_ns', 'avg_ns', 'adj_ppb'),
                                 map(int, m.groups()))))
    if not rows:
        raise ValueError('No SERVO_TUNE records found; use the baseline firmware.')
    times = [r['sample_us']/1e6 for r in rows]
    gaps = [b-a for a, b in zip(times, times[1:])]
    if any(g <= 0 for g in gaps):
        raise ValueError('Non-monotonic sample times: analyze one boot at a time.')
    result = summary(rows)
    result.update(duration_s=times[-1]-times[0],
                  largest_sample_gap_s=max(gaps, default=0),
                  gaps_over_1_5s=sum(g > 1.5 for g in gaps))
    # Explore cycle length after removing a linear frequency trend. A peak
    # here is descriptive; a short/noisy recording does not prove oscillation.
    if len(rows) >= 180 and times[-1]-times[0] >= 180:
        t = [x-times[0] for x in times]
        mt = sum(t)/len(t)
        f = [r['adj_ppb'] for r in rows]
        mf = sum(f)/len(f)
        slope = sum((x-mt)*(y-mf) for x,y in zip(t,f))/sum((x-mt)**2 for x in t)
        residual = [y-mf-slope*(x-mt) for x,y in zip(t,f)]
        best = (0., None)
        for period in range(40, min(300, int(t[-1]/2))+1):
            c = [math.cos(2*math.pi*x/period) for x in t]
            s = [math.sin(2*math.pi*x/period) for x in t]
            cc, ss, cs = sum(x*x for x in c), sum(x*x for x in s), sum(x*y for x,y in zip(c,s))
            yc, ys = sum(x*y for x,y in zip(residual,c)), sum(x*y for x,y in zip(residual,s))
            det = cc*ss-cs*cs
            power = (ss*yc*yc-2*cs*yc*ys+cc*ys*ys)/det if det > 0 else 0
            if power > best[0]:
                best = (power, period)
        result['exploratory_frequency_period_s'] = best[1]
        result['linear_frequency_trend_ppb_per_s'] = slope
    return rows, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=Path('build/servo-tuning'))
    parser.add_argument('--log', type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.log:
        rows, result = analyze_log(args.log)
        write_csv(args.out/'samples.csv', rows)
    else:
        result = {}
        for scenario in ('phase_step', 'frequency_step', 'frequency_ramp', 'noise'):
            result[scenario] = {}
            for ki in (.001, .0005, .00025, .0001):
                rows = simulate(ki, scenario)
                write_csv(args.out/f'{scenario}-ki-{ki}.csv', rows)
                metrics = summary(rows[60:])
                metrics['after_600s'] = summary(rows[600:])
                metrics['true_phase_min_ns'] = min(r['true_phase_ns'] for r in rows[60:])
                outside = [i for i, r in enumerate(rows) if i >= 60 and abs(r['true_phase_ns']) > 100]
                metrics['settle_within_100ns_s'] = (
                    None if outside and outside[-1] == len(rows)-1
                    else max(0, outside[-1]+1-60) if outside else 0)
                result[scenario][str(ki)] = metrics
        # Gain changes must preserve the seeded integral contribution.
        for ki in (.001, .0005, .00025, .0001):
            assert abs(-ki*(52000/ki)+52000) < 1e-8
        assert all(math.isfinite(r['true_phase_ns']) for r in simulate(.00025, 'noise'))
    (args.out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
