"""Own and manage only child process groups launched by this GUI."""
import os, signal, subprocess, threading, time
from dataclasses import dataclass
from pathlib import Path

@dataclass
class Item:
    key: str
    proc: subprocess.Popen
    log: Path
    started: float

class ProcessManager:
    def __init__(self):
        self.log_dir = Path.home() / ".ros" / "pusantara_control_center" / "logs"
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.items = {}
        self.lock = threading.RLock()

    def start(self, key, command, env=None):
        with self.lock:
            old = self.items.get(key)
            if old and old.proc.poll() is None:
                raise RuntimeError(f"{key} is already running (PID {old.proc.pid})")
            safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in key)
            log_path = self.log_dir / f"{safe}.log"
            with open(log_path, "a", encoding="utf-8", buffering=1) as log:
                proc = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                    stdout=log, stderr=subprocess.STDOUT, env=env,
                    start_new_session=True, close_fds=True)
            time.sleep(0.2)
            if proc.poll() is not None:
                raise RuntimeError(f"{key} exited immediately. See {log_path}")
            self.items[key] = Item(key, proc, log_path, time.time())
            return proc.pid

    def stop(self, key):
        with self.lock:
            item = self.items.get(key)
            if item is None:
                return False, "Not owned by this Control Center"
            proc = item.proc
            if proc.poll() is not None:
                self.items.pop(key, None)
                return True, "Already exited"
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(timeout=2)
            except ProcessLookupError:
                pass
            self.items.pop(key, None)
            return True, "Stopped"

    def stop_all(self):
        with self.lock:
            keys = list(self.items)
        return {key: self.stop(key) for key in keys}

    def snapshot(self):
        rows = []
        with self.lock:
            for key, item in list(self.items.items()):
                code = item.proc.poll()
                rows.append({"key": key, "pid": item.proc.pid,
                    "state": "RUNNING" if code is None else f"EXITED ({code})",
                    "log": str(item.log),
                    "uptime": max(0, int(time.time()-item.started))})
                if code is not None:
                    self.items.pop(key, None)
        return rows
