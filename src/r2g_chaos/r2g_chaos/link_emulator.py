"""Ag baglantisi emulatoru: robot (onboard) ile uzak bilgisayar (edge) arasindaki kablosuz hatti taklit eder.

Konulari seri hale getirilmis (raw) bicimde alir, ``LinkDirection`` modelinden gecirir ve karsi
taraftaki konu adina yeniden yayinlar. Linux'taki ``tc netem``'in uygulama katmani karsiligidir;
Windows dahil her platformda ayni sekilde calisir ve deney sirasinda /chaos/cmd ile ayarlanir.

relays parametresi: 'kaynak|hedef|tip|yon|qos|oncelik'   yon: up (robot->edge) / down (edge->robot)
knob adlari       : up.delay_ms, up.jitter_ms, up.loss, up.rate_kbps, up.queue_kb, up.priority, up.down
                    (ayni sekilde down.*)
"""
from __future__ import annotations

import time

from rosidl_runtime_py.utilities import get_message

from r2g_core.algorithms.link_model import LinkDirection
from r2g_core.common import BaseNode, latched_qos, make_qos, run_node, sensor_qos


class LinkEmulator(BaseNode):
    def __init__(self):
        super().__init__('link')
        self.declare_parameter('relays', [''])
        self.declare_parameter('tick_hz', 500.0)
        self.dirs = {'up': LinkDirection(seed=1), 'down': LinkDirection(seed=2)}
        for d, link in self.dirs.items():
            for k in link.p:
                self.declare_parameter(f'{d}.{k}', float(link.p[k]))
                v = float(self.get_parameter(f'{d}.{k}').value)
                link.set(k, v)
                self.knobs[f'{d}.{k}'] = v
        self.pubs = {}
        for spec in self.get_parameter('relays').value:
            if not spec:
                continue
            src, dst, typ, direction, qos, prio = spec.split('|')
            q = {'sensor': sensor_qos(10), 'latched': latched_qos(),
                 # kontrol komutu: guard'in istedigi deadline/liveliness sozlesmesini sunar
                 'cmd': make_qos(depth=1, reliable=False, deadline_ms=100.0, lease_ms=400.0),
                 }.get(qos, make_qos(depth=10))
            msg_t = get_message(typ)
            self.pubs[src] = self.create_publisher(msg_t, dst, q)
            rel = qos in ('latched', 'reliable')     # RELIABLE akislar: kayip -> yeniden gonderim gecikmesi
            self.create_subscription(
                msg_t, src, lambda raw, s=src, d=direction, p=int(prio), r=rel: self._on(s, d, p, r, raw), q, raw=True)
        self.create_timer(1.0 / float(self.get_parameter('tick_hz').value), self._tick)
        self.create_timer(1.0, self._stats)
        self._prev = {d: dict(link.stats) for d, link in self.dirs.items()}
        self.get_logger().info(f'link emulatoru: {len(self.pubs)} konu aktariliyor')

    def on_knob(self, key: str, value: float) -> None:
        d, _, k = key.partition('.')
        if d in self.dirs:
            self.dirs[d].set(k, value)

    def _on(self, src: str, direction: str, prio: int, reliable: bool, raw: bytes) -> None:
        self.dirs[direction].push(time.monotonic(), (src, raw), len(raw), prio, reliable)

    def _tick(self) -> None:
        t = time.monotonic()
        for link in self.dirs.values():
            for (src, raw), _delay in link.pop_ready(t):
                self.pubs[src].publish(raw)

    def _stats(self) -> None:
        now = self.now_ns()
        for d, link in self.dirs.items():
            s, p = link.stats, self._prev[d]
            n_out = s['out'] - p['out']
            mean_delay = (s['delay_sum'] - p['delay_sum']) / n_out * 1000.0 if n_out else 0.0
            dropped = sum(s[k] - p[k] for k in ('drop_loss', 'drop_queue', 'drop_down'))
            self.tlog.row(now, 'link', d, 0, round(mean_delay, 3),
                          f"{s['in'] - p['in']};{n_out};{dropped};{(s['bytes_out'] - p['bytes_out']) * 8 / 1000:.1f};"
                          f'{link.backlog_bytes}')
            self._prev[d] = dict(s)


def main():
    run_node(LinkEmulator)


if __name__ == '__main__':
    main()
