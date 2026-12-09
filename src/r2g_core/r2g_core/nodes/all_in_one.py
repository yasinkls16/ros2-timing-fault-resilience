"""MERKEZI yerlesim: tum dugumler TEK surecte, tek bir executor altinda calisir.

Dagitik yerlesimle (dugum basina bir surec) ayni dugum siniflarini kullanir; tek fark yerlesimdir.
  --executor single : tek is parcacikli - bir geri cagrim (callback) uzarsa digerleri bekler
  --executor multi  : cok is parcacikli (Python'da GIL nedeniyle gercek paralellik sinirlidir)
"""
from __future__ import annotations

import argparse
import sys

import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor

from r2g_core.nodes.controller import ControllerNode
from r2g_core.nodes.guard import GuardNode
from r2g_core.nodes.localization import LocalizationNode
from r2g_core.nodes.mapping import MappingNode
from r2g_core.nodes.mission import MissionNode
from r2g_core.nodes.monitor import MonitorNode
from r2g_core.nodes.perception import PerceptionNode
from r2g_core.nodes.planner import PlannerNode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--executor', default='single', choices=['single', 'multi'])
    ap.add_argument('--threads', type=int, default=4)
    ap.add_argument('--no-sim', action='store_true')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    classes = [PerceptionNode, LocalizationNode, MappingNode, PlannerNode, ControllerNode, GuardNode,
               MissionNode, MonitorNode]
    if not args.no_sim:
        from r2g_sim.sim_node import SimNode

        classes.insert(0, SimNode)
    nodes = [c() for c in classes]
    ex = SingleThreadedExecutor() if args.executor == 'single' else MultiThreadedExecutor(args.threads)
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        for n in nodes:
            n.tlog.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
