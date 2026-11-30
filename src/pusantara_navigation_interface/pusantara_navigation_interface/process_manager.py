"""Tracked ROS launch processes; only managed process groups are stopped."""
import os
import signal
import subprocess
import threading
import time


class ManagedProcess:
    def __init__(self, key, label, command):
        self.key = key
        self.label = label
        self.command = command
        self.process = None
        self.started_at = None
        self.last_exit_code = None
        self.lock = threading.Lock()
        self.log_path = None

    @property
    def running(self):
        return self.process is not None and self.process.poll() is None

    def start(self, cwd, substitutions=None):
        with self.lock:
            if self.running:
                raise RuntimeError(f"{self.label} is already running")
            substitutions = substitutions or {}
            command = []
            for token in self.command:
                rendered = str(token)
                for key, value in substitutions.items():
                    rendered = rendered.replace("{" + key + "}", str(value))
                # Expand variables and ~ after placeholders too. This matters
                # for ROS launch tokens such as params_file:=~/path/file.yaml.
                rendered = os.path.expandvars(os.path.expanduser(rendered))
                if "{" in rendered and "}" in rendered:
                    raise RuntimeError(
                        f"Unresolved command placeholder in {self.label}: {rendered}"
                    )
                command.append(rendered)

            env = os.environ.copy()
            env.setdefault("PYTHONUNBUFFERED", "1")
            # Write each managed process to a durable log so GUI-launched
            # ROS errors can be inspected without relying on a terminal.
            log_dir = os.path.join(os.path.expanduser("~"), ".ros", "pusantara")
            os.makedirs(log_dir, exist_ok=True)
            self.log_path = os.path.join(log_dir, f"{self.key}.log")
            log_stream = open(self.log_path, "a", encoding="utf-8", buffering=1)
            log_stream.write("\n\n===== START {} =====\n".format(time.strftime("%Y-%m-%d %H:%M:%S")))
            try:
                self.process = subprocess.Popen(
                    command,
                    cwd=cwd,
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=log_stream,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            finally:
                log_stream.close()
            self.started_at = time.time()
            self.last_exit_code = None

    def stop(self, timeout=10.0):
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
    def __init__(self, definitions, workspace):
        self.workspace = os.path.expanduser(os.path.expandvars(workspace))
        if not os.path.isdir(self.workspace):
            raise RuntimeError(f"Workspace directory does not exist: {self.workspace}")
        self.processes = {}
        for key, item in definitions.items():
            command = [
                os.path.expandvars(os.path.expanduser(str(x)))
                for x in item["command"]
            ]
            self.processes[key] = ManagedProcess(
                key, item.get("label", key), command
            )

    def start(self, key, substitutions=None):
        if key not in self.processes:
            raise KeyError(f"Unknown managed process: {key}")
        self.processes[key].start(self.workspace, substitutions)

    def stop(self, key):
        if key not in self.processes:
            raise KeyError(f"Unknown managed process: {key}")
        self.processes[key].stop()

    def stop_all(self):
        for proc in reversed(list(self.processes.values())):
            proc.stop()

    def status(self):
        return {
            key: {
                "running": proc.running,
                "pid": proc.process.pid if proc.running else None,
                "exit_code": proc.last_exit_code,
                "log_path": proc.log_path,
            }
            for key, proc in self.processes.items()
        }
