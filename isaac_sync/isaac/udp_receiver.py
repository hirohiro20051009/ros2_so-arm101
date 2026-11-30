"""UDP で届く関節角のパケットを別スレッドで受け、最新の 1 パケットだけ保持する（標準ライブラリのみ）。"""
import json
import socket
import threading
import time


class UdpReceiver:
    def __init__(self, host: str = "127.0.0.1", port: int = 47101):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, port))
        self._sock.settimeout(0.2)
        self._lock = threading.Lock()
        self._latest = None
        self._last_rx = None  # time.monotonic()
        self.count = 0  # 受けたパケット数
        self.bad = 0  # 読めなかったパケット数
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="udp_receiver", daemon=True)

    def start(self) -> "UdpReceiver":
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._sock.close()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                data, _ = self._sock.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                pkt = json.loads(data.decode("utf-8"))
                if not isinstance(pkt["name"], list) or len(pkt["name"]) != len(pkt["position"]):
                    raise ValueError("name/position mismatch")
            except (ValueError, KeyError, TypeError):
                self.bad += 1
                continue
            with self._lock:
                self._latest = pkt
                self._last_rx = time.monotonic()
                self.count += 1

    def latest(self):
        """最新のパケット（dict）。まだ何も受けていなければ None。"""
        with self._lock:
            return self._latest

    def age(self):
        """最後の受信からの経過時間 [s]。まだ何も受けていなければ None。"""
        with self._lock:
            return None if self._last_rx is None else time.monotonic() - self._last_rx
