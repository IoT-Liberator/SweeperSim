#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Summarize existing run or ensemble directories without modifying them."""
import argparse
import itertools
import json
import math
import re
import statistics
from pathlib import Path


def load(path):
    if not path.exists():
        return {}
    with path.open() as f:
        return json.load(f)


def stats(values):
    values = [v for v in values if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)]
    return {'n': len(values), 'min': min(values), 'median': statistics.median(values), 'max': max(values)} if values else {'n': 0, 'min': None, 'median': None, 'max': None}


def describe(s):
    if not s['n']:
        return 'unavailable (n=0)'
    return f"{s['min']:.3f} / {s['median']:.3f} / {s['max']:.3f} (n={s['n']})"


def ended_ok(path):
    if not path.exists():
        return None
    # R16_OK must be the final R16 outcome, rather than any earlier marker.
    outcome = None
    with path.open(errors='replace') as f:
        for line in f:
            if re.match(r'^R16_(?:OK|[A-Z_]*(?:FAIL|ERROR))[\s:]?', line):
                outcome = line.startswith('R16_OK')
    return outcome


def analyze(directory, times):
    if not directory.is_dir():
        raise ValueError(f'not a directory: {directory}')
    runs = sorted(p for p in directory.glob('seed-*') if p.is_dir())
    if not runs:
        runs = [directory]
    records = []
    for run in runs:
        slam, metrics, mcu = (load(run / name) for name in ('slam.json', 'metrics.json', 'mcu-events.json'))
        series = {row['time_s']: row for row in slam.get('series', [])}
        presses = mcu.get('bumper_presses')
        records.append({'seed': run.name, 'stopped_at_s': metrics.get('stopped_at_s'), 'series': series, 'rms': slam.get('calibration', {}).get('rms_residual_m'),
                        'distance': metrics.get('events', {}).get('distance_m'),
                        'presses': len(presses) if isinstance(presses, list) else None,
                        'left': sum('left' in p.get('switches', []) for p in presses) if isinstance(presses, list) else None,
                        'right': sum('right' in p.get('switches', []) for p in presses) if isinstance(presses, list) else None,
                        'ok': ended_ok(run / 'run.log')})
    per_time = {}
    for t in times:
        rows = [r['series'].get(t, {}) for r in records]
        per_time[str(t)] = {'runs_with_dump': sum(bool(row) for row in rows),
                            'stopped_runs': sum((row.get('wall_agreement_percent') is not None or (row.get('best_transform') or {}).get('wall_agreement_percent') is not None) and r['stopped_at_s'] is not None and r['stopped_at_s'] <= t for r, row in zip(records, rows)),
                            'held_fit': stats([row.get('wall_agreement_percent') for row in rows]),
                            'best_transform': stats([(row.get('best_transform') or {}).get('wall_agreement_percent') for row in rows])}
    return {'directory': str(directory), 'runs': len(runs), 'allwinner_r16_ok': sum(r['ok'] is True for r in records),
            'allwinner_r16_outcome_known': sum(r['ok'] is not None for r in records),
            'stopped_runs': [{'seed':r['seed'], 'stopped_at_s':r['stopped_at_s']} for r in records if r['stopped_at_s'] is not None],
            'rms_m': stats([r['rms'] for r in records]), 'distance_m': stats([r['distance'] for r in records]),
            'bumper_presses': stats([r['presses'] for r in records]),
            'bumper_left': stats([r['left'] for r in records]), 'bumper_right': stats([r['right'] for r in records]), 'times': per_time}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('dirs', nargs='+', type=Path)
    ap.add_argument('--at', default='300,420,540,600,720,900')
    ap.add_argument('--json', type=Path)
    args = ap.parse_args()
    try:
        times = [float(t) for t in args.at.split(',')]
        if any(not math.isfinite(t) for t in times): raise ValueError('times must be finite')
        results = [analyze(d, times) for d in args.dirs]
    except (ValueError, OSError, KeyError) as e:
        ap.error(str(e))
    def label(t): return f'{t:g}'
    comparisons = []
    print('# Ensemble validation\n')
    print('Values are min / median / max; n counts available values. Times require an exact map dump. A bumper episode involving both switches counts for each switch.\n')
    for result in results:
        print(f"## {result['directory']}\n\nRuns: {result['runs']}; R16_OK: {result['allwinner_r16_ok']} (known outcomes: {result['allwinner_r16_outcome_known']}).\n")
        print(f"Stopped runs: {len(result['stopped_runs'])}; {result['stopped_runs']}\n")
        for key, title in [('rms_m', 'Fit RMS residual (m)'), ('bumper_presses', 'Bumper episodes'), ('bumper_left', 'Left switch episodes'), ('bumper_right', 'Right switch episodes'), ('distance_m', 'Distance (m)')]:
            print(f"- {title}: {describe(result[key])}")
        print('\n| Time (s) | Runs with dump | Already stopped | Held-fit wall agreement % | Best-transform wall agreement % |\n|---:|---:|---:|---:|---:|')
        for t in times:
            x = result['times'][str(t)]
            print(f"| {label(t)} | {x['runs_with_dump']} | {x['stopped_runs']} | {describe(x['held_fit'])} | {describe(x['best_transform'])} |")
        print()
    if len(results) >= 2:
        print('## Comparison\n')
        for metric, title in [('held_fit', 'Held-fit wall agreement'), ('best_transform', 'Best-transform wall agreement')]:
            print(f'### {title}\n')
            print('| Time (s) | ' + ' | '.join(r['directory'].replace('|', '\\|') for r in results) + ' |')
            print('|---:|' + '---:|' * len(results))
            for t in times:
                print(f"| {label(t)} | " + ' | '.join(describe(r['times'][str(t)][metric]) for r in results) + ' |')
            print()
            for a, b in itertools.combinations(results, 2):
                for t in times:
                    x, y = (r['times'][str(t)][metric] for r in (a, b))
                    relation = ('ranges overlap' if max(x['min'], y['min']) <= min(x['max'], y['max']) else 'ranges separate') if x['n'] and y['n'] else 'range comparison unavailable'
                    comparisons.append({'metric': metric, 'time_s': t, 'directories': [a['directory'], b['directory']], 'relation': relation})
                    print(f"- {a['directory']} vs {b['directory']}, {label(t)} s: {relation}.")
            print()
    if args.json:
        args.json.write_text(json.dumps({'ensembles': results, 'comparisons': comparisons}, indent=2, allow_nan=False) + '\n')

if __name__ == '__main__':
    main()
