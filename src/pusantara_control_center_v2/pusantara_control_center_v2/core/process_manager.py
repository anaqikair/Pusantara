import os
import signal
import subprocess
import threading
import time
from PyQt5.QtCore import QObject, pyqtSignal

class ManagedProcess(QObject):
    output = pyqtSignal(str, str)   # key, line
    exited = pyqtSignal(str, int)

    def __init__(self):
        super().__init__()
        self.processes = {}
        self.lock = threading.RLock()

    def is_running(self, key):
        with self.lock:
            p = self.processes.get(key)
            return bool(p and p.poll() is None)

    def start(self, key, command, cwd=None, env=None):
        with self.lock:
            old = self.processes.get(key)
            if old and old.poll() is None:
                return False, f"{key} is already running (PID {old.pid})"
            try:
                proc = subprocess.Popen(
                    command, cwd=cwd, env=env or os.environ.copy(),
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, bufsize=1, universal_newlines=True,
                    start_new_session=True
                )
                self.processes[key] = proc
            except Exception as exc:
                return False, str(exc)
        self.output.emit(key, "$ " + " ".join(command))
        threading.Thread(target=self._read_output, args=(key, proc), daemon=True).start()
        threading.Thread(target=self._watch, args=(key, proc), daemon=True).start()
        return True, f"Started {key} (PID {proc.pid})"

    def _read_output(self, key, proc):
        try:
            for line in iter(proc.stdout.readline, ''):
                self.output.emit(key, line.rstrip())
        except Exception as exc:
            self.output.emit(key, f"[log reader] {exc}")

    def _watch(self, key, proc):
        code = proc.wait()
        self.exited.emit(key, code)

    def stop(self, key, timeout=4):
        with self.lock:
            proc = self.processes.get(key)
        if not proc or proc.poll() is not None:
            return False, f"{key} is not running under this application"
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            try:
                proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            return True, f"Stopped {key} (PID {proc.pid})"
        except ProcessLookupError:
            return True, f"{key} has already exited"
        except Exception as exc:
            return False, str(exc)

    def stop_all(self):
        with self.lock:
            keys = list(self.processes.keys())
        results = []
        for key in keys:
            if self.is_running(key):
                results.append(self.stop(key))
        return results

    def snapshot(self):
        with self.lock:
            return {k: (p.pid, p.poll() is None) for k, p in self.processes.items()}
