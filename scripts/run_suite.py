#!/usr/bin/env python
"""Deney paketini (scenarios/suite.yaml) sirayla kosturur. Yarim kalirsa kaldigi yerden devam eder.

    pixi run python scripts/run_suite.py                 # hepsi
    pixi run python scripts/run_suite.py --only E7 E8    # secili deneyler
    pixi run python scripts/run_suite.py --force         # mevcut sonuclarin uzerine yaz
"""
from __future__ import annotations

import argparse
import copy
import os
import subprocess
import sys
import time

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--suite', default=os.path.join(ROOT, 'scenarios', 'suite.yaml'))
    ap.add_argument('--only', nargs='*', default=[])
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    with open(a.suite, encoding='utf-8') as f:
        suite = yaml.safe_load(f)
    defaults = suite.get('defaults', {})
    jobs = []
    for exp, spec in suite['experiments'].items():
        if a.only and not any(exp.startswith(o) for o in a.only):
            continue
        for run in spec['runs']:
            for r in range(1, int(spec.get('repeats', 1)) + 1):
                sc = copy.deepcopy(defaults)
                sc.update(copy.deepcopy(run))
                sc['name'] = f"{run['name']}__r{r}"
                jobs.append((exp, sc))
    print(f'{len(jobs)} kosu planlandi', flush=True)
    tmp = os.path.join(ROOT, 'results', '_scenario_tmp.yaml')
    t_all = time.time()
    for i, (exp, sc) in enumerate(jobs, 1):
        out = os.path.join(ROOT, 'results', 'runs', exp)
        if not a.force and os.path.exists(os.path.join(out, sc['name'], 'summary.json')):
            continue
        os.makedirs(out, exist_ok=True)
        with open(tmp, 'w', encoding='utf-8') as f:
            yaml.safe_dump(sc, f, sort_keys=False)
        print(f'[{i}/{len(jobs)}] {exp}/{sc["name"]}  (gecen {time.time() - t_all:.0f}s)', flush=True)
        subprocess.run([sys.executable, os.path.join(ROOT, 'scripts', 'run_experiment.py'), '--scenario', tmp,
                        '--out', out], cwd=ROOT)
        time.sleep(1.5)     # DDS katilimcilarinin tamamen kapanmasi icin
    if os.path.exists(tmp):
        os.remove(tmp)
    print(f'bitti: {time.time() - t_all:.0f}s', flush=True)


if __name__ == '__main__':
    main()
