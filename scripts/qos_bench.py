#!/usr/bin/env python
"""QoS mikro-kiyaslamayi iki DDS uygulamasiyla kosturur -> results/qos_bench/{fastdds,cyclonedds}.csv

    pixi run qos-bench
"""
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main() -> int:
    pp = os.pathsep.join([os.path.join(ROOT, 'src', 'r2g_core'), os.path.join(ROOT, 'src', 'r2g_chaos'),
                          os.environ.get('PYTHONPATH', '')])
    rc = 0
    for name, rmw, rng in (('fastdds', 'rmw_fastrtps_cpp', 'LOCALHOST'), ('cyclonedds', 'rmw_cyclonedds_cpp', 'SUBNET')):
        env = dict(os.environ, PYTHONPATH=pp, RMW_IMPLEMENTATION=rmw, ROS_DOMAIN_ID='43',
                   ROS_AUTOMATIC_DISCOVERY_RANGE=rng)
        out = os.path.join(ROOT, 'results', 'qos_bench', name + '.csv')
        print('==', rmw, '->', out, flush=True)
        rc |= subprocess.call([sys.executable, '-m', 'r2g_chaos.qos_bench', '--out', out] + sys.argv[1:],
                              env=env, cwd=ROOT)
    return rc


if __name__ == '__main__':
    sys.exit(main())
