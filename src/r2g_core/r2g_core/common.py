"""Tum dugumlerin paylastigi altyapi: zaman, QoS, olcum kaydi, calisma-zamani ayarlari.

Tasarim kurallari
-----------------
* Her mesajin ``header.stamp`` alani, o verinin turetildigi OLCUM anini tasir
  (veri kokeni / provenance). Boylece zincirin herhangi bir noktasinda
  ``simdi - stamp`` = ucdan uca veri yasi (data age) olur.
* Her dugum ayri bir isletim sistemi sureci olarak calisabilir; ortak durum yoktur.
* Deney sirasinda degistirilebilen "knob"lar ``/chaos/cmd`` konusu uzerinden
  JSON ile ayarlanir (ROS parametre servisinden cok daha hizli ve deterministik).
"""
from __future__ import annotations

import json
import math
import os
import sys
import time

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    LivelinessPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Header, String

# --------------------------------------------------------------------------- zaman


def stamp_to_ns(stamp: TimeMsg) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def ns_to_stamp(ns: int) -> TimeMsg:
    ns = max(0, int(ns))
    return TimeMsg(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def enable_fine_timer() -> None:
    """Windows'ta varsayilan 15.6 ms zamanlayici cozunurlugunu 1 ms'ye indirir.

    Windows 11, arka plandaki sureclerin ``timeBeginPeriod`` istegini guc tasarrufu icin yok
    sayabilir (zamanlayici 15.6 ms'ye geri doner ve 20 Hz'lik donguler ~13 ms sapar). Bu yuzden
    surec, zamanlayici cozunurlugu ve yurutme hizi kisitlamasindan (EcoQoS) acikca cikarilir.
    """
    if sys.platform == 'win32':
        try:
            import ctypes
            from ctypes import wintypes

            ctypes.windll.winmm.timeBeginPeriod(1)

            class _PowerThrottling(ctypes.Structure):
                _fields_ = [('Version', wintypes.ULONG), ('ControlMask', wintypes.ULONG),
                            ('StateMask', wintypes.ULONG)]

            # EXECUTION_SPEED (0x1) | IGNORE_TIMER_RESOLUTION (0x4) denetlenir, ikisi de kapatilir
            st = _PowerThrottling(1, 0x1 | 0x4, 0)
            k32 = ctypes.windll.kernel32
            k32.GetCurrentProcess.restype = wintypes.HANDLE
            k32.SetProcessInformation.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
            k32.SetProcessInformation(k32.GetCurrentProcess(), 4, ctypes.byref(st), ctypes.sizeof(st))
        except Exception:  # pragma: no cover
            pass


# --------------------------------------------------------------------------- geometri


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_to_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# --------------------------------------------------------------------------- QoS


def make_qos(
    depth: int = 5,
    reliable: bool = True,
    transient: bool = False,
    deadline_ms: float = 0.0,
    lease_ms: float = 0.0,
) -> QoSProfile:
    q = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(depth)),
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE,
    )
    if deadline_ms and deadline_ms > 0:
        q.deadline = Duration(nanoseconds=int(deadline_ms * 1e6))
    if lease_ms and lease_ms > 0:
        q.liveliness = LivelinessPolicy.AUTOMATIC
        q.liveliness_lease_duration = Duration(nanoseconds=int(lease_ms * 1e6))
    return q


def sensor_qos(depth: int = 5) -> QoSProfile:
    return make_qos(depth=depth, reliable=False)


def latched_qos() -> QoSProfile:
    return make_qos(depth=1, reliable=True, transient=True)


# --------------------------------------------------------------------------- olcum kaydi


class TimingLog:
    """Dugum basina tamponlu CSV. Tampon saniyede 4 kez diske bosaltilir: olcum yazimi kontrol
    dongusunu disk G/C'sine baglamaz, surec aniden oldurulse bile en fazla ~0.25 s kayit kaybolur."""

    HEADER = 't_ns,event,key,stamp_ns,value,extra\n'

    def __init__(self, run_dir: str, name: str):
        self.enabled = bool(run_dir)
        self._f = None
        if self.enabled:
            os.makedirs(run_dir, exist_ok=True)
            path = os.path.join(run_dir, f'{name}.csv')
            new = not os.path.exists(path)
            self._f = open(path, 'a', buffering=1 << 16, encoding='utf-8')
            if new:
                self._f.write(self.HEADER)

    def row(self, t_ns: int, event: str, key: str = '', stamp_ns: int = 0, value=0.0, extra: str = ''):
        if self._f is not None:
            self._f.write(f'{t_ns},{event},{key},{stamp_ns},{value},{extra}\n')

    def flush(self):
        if self._f is not None:
            self._f.flush()

    def close(self):
        if self._f is not None:
            self._f.close()
            self._f = None


# --------------------------------------------------------------------------- temel dugum


class BaseNode(Node):
    """Ortak parametreler, heartbeat, chaos knob'lari ve olcum kaydi."""

    def __init__(self, name: str):
        super().__init__(name)
        enable_fine_timer()
        self.declare_parameter('run_dir', os.environ.get('R2G_RUN_DIR', ''))
        self.declare_parameter('state_dir', os.environ.get('R2G_STATE_DIR', ''))
        self.declare_parameter('clock_offset_ms', 0.0)
        self.declare_parameter('proc_delay_ms', 0.0)
        self.declare_parameter('proc_mode', 'burn')  # burn: CPU yakar, sleep: bloklar
        self.declare_parameter('heartbeat_hz', 5.0)

        self.knobs: dict[str, float] = {
            'clock_offset_ms': float(self.get_parameter('clock_offset_ms').value),
            'proc_delay_ms': float(self.get_parameter('proc_delay_ms').value),
        }
        self._proc_mode = str(self.get_parameter('proc_mode').value)
        self.run_dir = str(self.get_parameter('run_dir').value)
        self.state_dir = str(self.get_parameter('state_dir').value) or self.run_dir
        self.tlog = TimingLog(self.run_dir, self.get_name())

        self._hb_pub = self.create_publisher(Header, '/heartbeat', sensor_qos(20))
        hz = float(self.get_parameter('heartbeat_hz').value)
        if hz > 0:
            self.create_timer(1.0 / hz, self._heartbeat)
        self.create_subscription(String, '/chaos/cmd', self._on_chaos, make_qos(depth=20))
        self.create_timer(0.25, self.tlog.flush)
        self.tlog.row(self.now_ns(), 'node_start', self.get_name(), 0, os.getpid())

    # -- zaman ---------------------------------------------------------------
    def now_ns(self) -> int:
        """Dugumun kendi saati (enjekte edilen saat kaymasi dahil)."""
        return self.get_clock().now().nanoseconds + int(self.knobs['clock_offset_ms'] * 1e6)

    def age_ms(self, stamp: TimeMsg) -> float:
        return (self.now_ns() - stamp_to_ns(stamp)) / 1e6

    # -- yapay islem yuku ----------------------------------------------------
    def simulate_load(self) -> None:
        d = self.knobs.get('proc_delay_ms', 0.0)
        if d <= 0:
            return
        if self._proc_mode == 'sleep':
            time.sleep(d / 1000.0)
            return
        end = time.perf_counter() + d / 1000.0
        x = 0
        while time.perf_counter() < end:
            x += 1

    # -- heartbeat / chaos ---------------------------------------------------
    def _heartbeat(self) -> None:
        h = Header()
        h.stamp = ns_to_stamp(self.now_ns())
        h.frame_id = self.get_name()
        self._hb_pub.publish(h)
        if os.environ.get('R2G_LOG_HB'):       # hata ayiklama: dugumun gercekten dondugunu kaydet
            self.tlog.row(self.now_ns(), 'hb', self.get_name(), 0, 0)

    def _on_chaos(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
        except Exception:
            return
        if cmd.get('target') not in (self.get_name(), '*'):
            return
        if cmd.get('shutdown'):
            # duzgun kapanis: DDS katilimcisi temiz kapanir, paylasimli bellek artigi kalmaz
            self.tlog.row(self.now_ns(), 'shutdown', self.get_name(), 0, 0)
            self.tlog.flush()
            rclpy.try_shutdown()
            return
        for k, v in (cmd.get('set') or {}).items():
            if k in self.knobs:
                self.knobs[k] = float(v)
                self.tlog.row(self.now_ns(), 'knob', k, 0, v)
                self.on_knob(k, float(v))
        self.tlog.flush()

    def on_knob(self, key: str, value: float) -> None:  # alt siniflar icin kanca
        pass

    # -- durum kontrol noktasi (checkpoint) ----------------------------------
    def _ckpt_path(self) -> str:
        return os.path.join(self.state_dir, f'ckpt_{self.get_name()}.json') if self.state_dir else ''

    def save_checkpoint(self, data: dict) -> None:
        p = self._ckpt_path()
        if not p:
            return
        tmp = p + '.tmp'
        try:
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(data, f)
            os.replace(tmp, p)
        except OSError:
            pass

    def load_checkpoint(self) -> dict | None:
        p = self._ckpt_path()
        if p and os.path.exists(p):
            try:
                with open(p, encoding='utf-8') as f:
                    return json.load(f)
            except (OSError, ValueError):
                return None
        return None


def run_node(factory) -> None:
    """Tek dugumlu surec girisi (dagitik yerlesim)."""
    rclpy.init()
    node = factory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception as e:  # kapanis sirasinda gecersiz baglam hatalari
        if rclpy.ok():
            raise
        del e
    finally:
        try:
            node.tlog.close()
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
