#!/usr/bin/env python3
"""Runs the footprint benchmark in fresh processes, keeps raw JSONL, prints a summary.

  python3 scripts/bench_rect.py --output build/perf.jsonl
  python3 scripts/bench_rect.py --summarize docs/benchmarks/rect-perf.jsonl
"""
import argparse
import json
import platform
from statistics import median
import subprocess


def summarize(rows):
    def pick(scene, obstacles, search):
        return [r for r in rows if (r.get('scene'), r.get('obstacles'), r.get('search')) == (scene, obstacles, search)]

    def short(value):
        return f'{value:,.0f}' if value >= 100 else f'{value:.3g}'

    def cell(group, key):
        values = [r[key] for r in group]
        return f'{short(median(values))} ({short(min(values))}–{short(max(values))})'

    print('| Scene | Obstacles | Build µs | All pairs p50 / p99 µs | Box scan p50 / p99 µs | BVH p50 / p99 µs '
          '| Candidates to repay build |')
    print('| --- | ---: | ---: | ---: | ---: | ---: | ---: |')
    for scene in ('sparse', 'busy', 'gridlock', 'pile'):
        for obstacles in sorted({r['obstacles'] for r in rows if 'obstacles' in r}):
            modes = {m: pick(scene, obstacles, m) for m in ('all_pairs', 'box_scan', 'bvh')}
            saved = median(r['mean_us'] for r in modes['box_scan']) - median(r['mean_us'] for r in modes['bvh'])
            build = median(r['build_us'] for r in modes['bvh'])
            times = [f'{cell(g, "p50_us")} / {short(median(r["p99_us"] for r in g))}' for g in modes.values()]
            print(f'| {scene} | {obstacles} | {cell(modes["bvh"], "build_us")} | ' + ' | '.join(times) +
                  f' | {"never" if saved <= 0 else round(build / saved) + 1} |')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--binary', default='build/rect_experiment')
    parser.add_argument('--output')
    parser.add_argument('--summarize')
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--candidates', type=int, default=1000)
    parser.add_argument('--obstacles', type=int, nargs='+', default=[100, 1000, 10000])
    parser.add_argument('--append', action='store_true', help='add runs to an existing --output file')
    args = parser.parse_args()
    if args.summarize:
        with open(args.summarize, encoding='utf8') as file:
            summarize([json.loads(line) for line in file])
        return
    cpu = platform.processor()
    try:
        with open('/proc/cpuinfo', encoding='utf8') as file:
            cpu = next(line.split(':', 1)[1].strip() for line in file if line.startswith('model name'))
    except (OSError, StopIteration):
        pass
    rows = []
    if args.append:
        with open(args.output, encoding='utf8') as file:
            rows = [json.loads(line) for line in file]
    first = 1 + max((r['run'] for r in rows if 'run' in r), default=-1)
    rows.append({'machine': cpu, 'platform': platform.platform(), 'runs': args.runs,
                 'compiler': subprocess.run(['c++', '--version'], capture_output=True, text=True).stdout.split('\n')[0]})
    for run in range(first, first + args.runs):
        for obstacles in args.obstacles:
            command = [args.binary, 'perf', str(obstacles), '1', str(args.candidates)]
            output = subprocess.run(command, capture_output=True, text=True, check=True).stdout
            rows += [{'run': run, **json.loads(line)} for line in output.splitlines()]
    if args.output:
        with open(args.output, 'w', encoding='utf8') as file:
            file.writelines(json.dumps(row) + '\n' for row in rows)
    summarize(rows)


if __name__ == '__main__':
    main()
