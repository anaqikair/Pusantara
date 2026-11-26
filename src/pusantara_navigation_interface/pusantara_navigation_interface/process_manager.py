"""Tracked ROS launch process lifecycle. Never kills by broad process-name matching."""
from __future__ import annotations
import os
import signal
import subprocess
import threading
import time
from typing import Dict, List, Optional


class ManagedProcess:
    def __init__(self, key: str, label: str, command: List[str]):
        self.key, self.label, self.command = key, label, command
        self.process: Optional[subprocess.Popen] = None
        self.started_at: Optional[float] = None
        self.lock = threading.Lock()
        self.last_exit_code: Optional[int] = None

    @property
    def running(self) -> bool:
        return self.process is not None and self.process.poll() is None

    def start(self, cwd: str, substitutions: Optional[dict] = None) -> None:
        with self.lock:
            if self.running:
                raise RuntimeError(f'{self.label} is already running')
            substitutions = substitutions or {}
            command = []
            for token in self.command:
                rendered = str(token)
                for key, value in substitutions.items():
                    rendered = rendered.replace('{' + key + '}', str(value))
                if '{' in rendered and '}' in rendered:
                    raise RuntimeError(f'Unresolved command placeholder in {self.label}: {rendered}')
                command.append(rendered)
            env = os.environ.copy()
            self.process = subprocess.Popen(
                command, cwd=cwd, env=env,
                stdin=subprocess.DEVNULL, stdout=None, stderr=None,
                start_new_session=True,
            )
            self.started_at = time.time()
            self.last_exit_code = None

    def stop(self, timeout: float = 10.0) -> None:
        with self.lock:
            proc = self.process
            if proc is None:
                return
            if proc.poll() is not None:
                self.last_exit_code = proc.returncode
                self.process = None
                self.started_at = None
                return
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=4.0)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(timeout=2.0)
            finally:
                self.last_exit_code = proc.returncode
                self.process = None
                self.started_at = None


class ProcessManager:
    def __init__(self, definitions: dict, workspace: str):
        self.workspace = os.path.expanduser(os.path.expandvars(workspace))
        if not os.path.isdir(self.workspace):
            raise RuntimeError(f'Workspace directory does not exist: {self.workspace}')
        self.processes: Dict[str, ManagedProcess] = {}
        for key, item in definitions.items():
            command = [os.path.expandvars(os.path.expanduser(str(x))) for x in item['command']]
            self.processes[key] = ManagedProcess(key, item.get('label', key), command)

    def start(self, key: str, substitutions: Optional[dict] = None) -> None:
        if key not in self.processes:
            raise KeyError(f'Unknown managed process: {key}')
        self.processes[key].start(self.workspace, substitutions)

    def stop(self, key: str) -> None:
        self.processes[key].stop()

    def stop_all(self) -> None:
        for proc in reversed(list(self.processes.values())):
            proc.stop()

    def status(self) -> dict:
        result = {}
        for key, proc in self.processes.items():
            result[key] = {
                'running': proc.running,
                'pid': proc.process.pid if proc.running else None,
                'exit_code': proc.last_exit_code,
            }
        return result
