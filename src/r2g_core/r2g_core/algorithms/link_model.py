"""Tek yonlu ag baglantisi modeli: bant genisligi kuyrugu + gecikme + jitter + kayip + kesinti.

Gercek bir kablosuz/WAN baglantisinin robotik acisindan onemli davranislarini taklit eder:
  * rate_kbps  : seri hale getirme hizi (0 = sinirsiz). Mesajlar tek sunuculu kuyruktan gecer.
  * queue_kb   : kuyruk kapasitesi; dolunca en dusuk oncelikli/en yeni mesaj dusurulur (tail drop).
  * priority   : 1 ise kuyruktan oncelik sirasina gore (strict priority), degilse FIFO cekilir.
  * delay_ms / jitter_ms : yayilim gecikmesi ve (kirpilmis normal) degiskenligi.
  * loss       : bagimsiz paket kaybi olasiligi.
  * down       : baglanti kesintisi.
  * rto_ms     : guvenilir akislarda yeniden gonderim zaman asimi.

Guvenilirlik: ``reliable=False`` (BEST_EFFORT) mesajlar kayip/kesintide DUSER. ``reliable=True``
(RELIABLE) mesajlar dusmez: her kayip bir yeniden gonderim suresi (rto_ms) kadar gecikme ekler,
kesinti sirasinda bekletilir ve hat geri gelince teslim edilir. Boylece DDS'in guvenilir tasimasinin
uygulamaya gorunen etkisi (kayip -> gecikme) modellenir.

ROS'tan bagimsizdir; ``push`` ile mesaj verilir, ``pop_ready`` zamani gelenleri dondurur.
"""
from __future__ import annotations

import heapq
import random

MAX_HELD = 64


class LinkDirection:
    def __init__(self, seed: int = 0):
        self.p = {'delay_ms': 0.0, 'jitter_ms': 0.0, 'loss': 0.0, 'rate_kbps': 0.0, 'queue_kb': 64.0,
                  'priority': 0.0, 'down': 0.0, 'rto_ms': 100.0}
        self._rng = random.Random(seed)
        self._queue = []           # bekleyen: (oncelik_anahtari, seq, t_in, boyut, item, ek_gecikme)
        self._air = []             # iletimde: (t_teslim, seq, t_in, boyut, item)
        self._held = []            # kesintide bekletilen guvenilir mesajlar: (t_in, item, boyut, oncelik)
        self._seq = 0
        self._queued_bytes = 0
        self._tx_free_at = 0.0
        self._last_release = 0.0
        self.stats = {'in': 0, 'out': 0, 'drop_loss': 0, 'drop_queue': 0, 'drop_down': 0, 'retx': 0,
                      'bytes_in': 0, 'bytes_out': 0, 'delay_sum': 0.0}

    def set(self, key: str, value: float) -> None:
        if key in self.p:
            self.p[key] = float(value)

    # ------------------------------------------------------------------ giris
    def push(self, t: float, item, size: int, prio: int = 0, reliable: bool = False, _t_in: float | None = None) -> bool:
        s = self.stats
        if _t_in is None:
            s['in'] += 1
            s['bytes_in'] += size
        t_in = t if _t_in is None else _t_in
        if self.p['down'] > 0.5:
            if reliable:
                self._held.append((t_in, item, size, prio))
                del self._held[:-MAX_HELD]
                return True
            s['drop_down'] += 1
            return False
        extra = 0.0
        if self.p['loss'] > 0:
            if reliable:
                n = 0
                while n < 20 and self._rng.random() < self.p['loss']:
                    n += 1
                s['retx'] += n
                extra = n * self.p['rto_ms'] / 1000.0
            elif self._rng.random() < self.p['loss']:
                s['drop_loss'] += 1
                return False
        self._seq += 1
        if self.p['rate_kbps'] <= 0:
            self._schedule_release(t + extra, self._seq, t_in, item, size)
            return True
        cap = self.p['queue_kb'] * 1000.0
        key = -prio if self.p['priority'] > 0.5 else 0
        if self._queued_bytes + size > cap:
            # yer ac: oncelik modunda en dusuk oncelikli bekleyeni at, FIFO'da geleni at
            victim = max(self._queue, default=None) if self.p['priority'] > 0.5 else None
            if victim is not None and victim[0] > key:
                self._queue.remove(victim)
                heapq.heapify(self._queue)
                self._queued_bytes -= victim[3]
                s['drop_queue'] += 1
            else:
                s['drop_queue'] += 1
                return False
        heapq.heappush(self._queue, (key, self._seq, t_in, size, item, extra))
        self._queued_bytes += size
        return True

    def _schedule_release(self, t_tx_done: float, seq: int, t_in: float, item, size: int) -> None:
        d = self.p['delay_ms'] / 1000.0
        j = self.p['jitter_ms'] / 1000.0
        if j > 0:
            d += min(3.0 * j, abs(self._rng.gauss(0.0, j)))
        t_rel = max(t_tx_done + d, self._last_release)   # sira korunur
        self._last_release = t_rel
        heapq.heappush(self._air, (t_rel, seq, t_in, size, item))

    # ------------------------------------------------------------------ cikis
    def pop_ready(self, t: float):
        """``t`` anina kadar teslim edilmesi gereken (item, gecikme_s) listesi."""
        if self._held and self.p['down'] <= 0.5:          # hat geri geldi: bekletilenleri gonder
            held, self._held = self._held, []
            for t_in, item, size, prio in held:
                self.push(t, item, size, prio, reliable=True, _t_in=t_in)
        rate = self.p['rate_kbps'] * 1000.0 / 8.0   # bayt/s
        while self._queue and rate > 0:
            start = max(self._tx_free_at, self._queue[0][2])
            if start > t:
                break
            key, seq, t_in, size, item, extra = heapq.heappop(self._queue)
            self._queued_bytes -= size
            done = start + size / rate
            self._tx_free_at = done
            self._schedule_release(done + extra, seq, t_in, item, size)
        if self._queue and rate <= 0:               # sinir kaldirildi: kuyrugu bosalt
            while self._queue:
                key, seq, t_in, size, item, extra = heapq.heappop(self._queue)
                self._queued_bytes -= size
                self._schedule_release(t + extra, seq, t_in, item, size)
        out = []
        while self._air and self._air[0][0] <= t:
            t_rel, seq, t_in, size, item = heapq.heappop(self._air)
            self.stats['out'] += 1
            self.stats['bytes_out'] += size
            self.stats['delay_sum'] += t_rel - t_in
            out.append((item, t_rel - t_in))
        return out

    @property
    def backlog_bytes(self) -> int:
        return self._queued_bytes
