#!/usr/bin/env python
"""`ros2 launch r2g_bringup r2g.launch.py ...` icin tasinabilir sarmalayici.

    pixi run build
    pixi run launch                              # dagitik + RViz
    pixi run launch mode:=central executor:=multi rviz:=false
    pixi run launch mode:=split_cloud link_delay_ms:=150

Neden var: Windows'ta conda/pixi ortami bosluk iceren bir klasordeyse (ornegin "robot proje")
``ros2.exe`` baslaticisi "failed to create process" hatasiyla acilmaz. Bu betik colcon'un urettigi
``install/setup`` ortamini yukler ve ``ros2 launch``'i dogrudan Python uzerinden calistirir.
Linux'ta ``source install/setup.bash && ros2 launch ...`` ile aynidir.
"""
from __future__ import annotations

import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def overlay_env() -> dict:
    """install/setup.* betigini calistirip ortaya cikan ortam degiskenlerini dondurur."""
    inst = os.path.join(ROOT, 'install')
    if not os.path.isdir(inst):
        sys.exit('install/ yok: once "pixi run build" (colcon build --base-paths src simulation) calistirin')
    if sys.platform == 'win32':
        out = subprocess.run('call "%s" >nul && set' % os.path.join(inst, 'setup.bat'), shell=True, cwd=ROOT,
                             capture_output=True, text=True, errors='replace').stdout
        pairs = [ln.split('=', 1) for ln in out.splitlines() if '=' in ln]
    else:
        out = subprocess.run(['bash', '-c', 'source "%s" >/dev/null && env -0' % os.path.join(inst, 'setup.bash')],
                             cwd=ROOT, capture_output=True, text=True, errors='replace').stdout
        pairs = [kv.split('=', 1) for kv in out.split('\0') if '=' in kv]
    env = dict(os.environ)
    env.update({k: v for k, v in pairs if k})
    return env


def main() -> int:
    env = overlay_env()
    args = sys.argv[1:]
    if not args or ':=' in args[0] or args[0].startswith('-'):
        args = ['launch', 'r2g_bringup', 'r2g.launch.py'] + args      # kisayol: yalnizca launch argumanlari
    code = 'import sys; from ros2cli.cli import main; sys.exit(main())'
    try:
        return subprocess.call([sys.executable, '-c', code] + args, env=env, cwd=ROOT)
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    sys.exit(main())
