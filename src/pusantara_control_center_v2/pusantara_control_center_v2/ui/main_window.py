import os
import json
import shlex
import subprocess
import signal
import psutil
from pathlib import Path
from datetime import datetime

from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel,
    QPushButton, QTabWidget, QTableWidget, QTableWidgetItem, QHeaderView,
    QPlainTextEdit, QLineEdit, QComboBox, QMessageBox, QSplitter, QGroupBox,
    QFormLayout, QDoubleSpinBox, QListWidget, QListWidgetItem, QInputDialog,
    QFileDialog, QCheckBox, QScrollArea
)
from ..core.workspace import discover_executables, launch_files, workspace_root
from ..core.process_manager import ManagedProcess
from ..core.ros_bridge import RosBridge

class UiSignals(QObject):
    log = pyqtSignal(str)
    pose = pyqtSignal(object)
    ros_status = pyqtSignal(str)

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PUSANTARA Control Center V2")
        self.resize(1024, 600)
        self.setMinimumSize(760, 480)
        self.setStyleSheet("""
            QWidget { background:#151a22; color:#e8edf4; font-size:12px; }
            QMainWindow { background:#11161d; }
            QTabWidget::pane { border:1px solid #303b49; }
            QTabBar::tab { background:#202936; padding:9px 16px; margin-right:2px; }
            QTabBar::tab:selected { background:#304258; color:#ffffff; }
            QGroupBox { border:1px solid #344252; border-radius:6px; margin-top:8px; padding:8px; }
            QGroupBox::title { subcontrol-origin:margin; left:8px; padding:0 4px; color:#9db8d6; }
            QPushButton { background:#2c4057; border:0; border-radius:5px; padding:7px 11px; min-height:22px; }
            QPushButton:hover { background:#3b5877; }
            QPushButton:disabled { color:#77818d; background:#242c36; }
            QPushButton#stop { background:#713b43; }
            QPushButton#primary { background:#176b58; }
            QLineEdit, QComboBox, QDoubleSpinBox { background:#202936; border:1px solid #3b4a5c; border-radius:4px; padding:6px; }
            QTableWidget, QListWidget, QPlainTextEdit { background:#111820; border:1px solid #303b49; gridline-color:#2b3541; }
            QHeaderView::section { background:#253140; padding:6px; border:0; }
            QLabel#muted { color:#9aa8b8; }
        """)
        self.signals = UiSignals()
        self.manager = ManagedProcess()
        self.manager.output.connect(self.on_process_output)
        self.manager.exited.connect(self.on_process_exit)
        self.manager_status = {}
        self.executables = []
        self.selected_exe = None
        self.pose = None
        self.waypoint_path = Path.home()/".ros"/"pusantara_control_center_v2"/"waypoints.json"
        self.waypoint_path.parent.mkdir(parents=True, exist_ok=True)
        self.waypoints = self.load_waypoints()
        self._build_ui()
        self.bridge = RosBridge(self.signals.ros_status.emit, self.signals.pose.emit)
        self.signals.ros_status.connect(self.set_ros_status)
        self.signals.pose.connect(self.on_pose)
        self.bridge.start()
        self.refresh_executables()
        self.refresh_timer = QTimer(self)
        self.refresh_timer.timeout.connect(self.refresh_states)
        self.refresh_timer.start(1500)
        self.append_log("SYSTEM", "PUSANTARA Control Center V2 started")
        self.append_log("SYSTEM", f"Workspace: {workspace_root()}")

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)

        top = QHBoxLayout()
        title = QLabel("PUSANTARA  /  CONTROL CENTER V2")
        title.setFont(QFont("Sans Serif", 14, QFont.Bold))
        top.addWidget(title)
        top.addStretch()
        self.ros_badge = QLabel("ROS: starting…")
        self.ros_badge.setObjectName("muted")
        top.addWidget(self.ros_badge)
        root.addLayout(top)

        self.tabs = QTabWidget()
        root.addWidget(self.tabs)

        self.nodes_tab = QWidget()
        self.tabs.addTab(self.nodes_tab, "NODES")
        self._build_nodes_tab()

        self.nav_tab = QWidget()
        self.tabs.addTab(self.nav_tab, "NAVIGATION")
        self._build_nav_tab()

        self.logs_tab = QWidget()
        self.tabs.addTab(self.logs_tab, "LOGS")
        self._build_logs_tab()

        bottom = QHBoxLayout()
        self.status_label = QLabel("Ready")
        self.status_label.setObjectName("muted")
        bottom.addWidget(self.status_label)
        bottom.addStretch()
        self.stop_all_btn = QPushButton("STOP APP-MANAGED")
        self.stop_all_btn.setObjectName("stop")
        self.stop_all_btn.clicked.connect(self.stop_all_managed)
        bottom.addWidget(self.stop_all_btn)
        root.addLayout(bottom)

    def _build_nodes_tab(self):
        layout = QVBoxLayout(self.nodes_tab)
        toolbar = QHBoxLayout()
        self.search = QLineEdit()
        self.search.setPlaceholderText("Search your workspace nodes…")
        self.search.textChanged.connect(self.filter_nodes)
        toolbar.addWidget(self.search, 1)
        self.category_filter = QComboBox()
        self.category_filter.addItem("All categories")
        self.category_filter.currentTextChanged.connect(self.filter_nodes)
        toolbar.addWidget(self.category_filter)
        refresh = QPushButton("Refresh")
        refresh.clicked.connect(self.refresh_executables)
        toolbar.addWidget(refresh)
        layout.addLayout(toolbar)

        split = QSplitter(Qt.Horizontal)
        self.node_table = QTableWidget(0, 5)
        self.node_table.setHorizontalHeaderLabels(["PACKAGE", "EXECUTABLE", "CATEGORY", "STATE / PID", "ACTION"])
        self.node_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.node_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.node_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeToContents)
        self.node_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeToContents)
        self.node_table.horizontalHeader().setSectionResizeMode(4, QHeaderView.ResizeToContents)
        self.node_table.verticalHeader().setDefaultSectionSize(38)
        self.node_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.node_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.node_table.cellClicked.connect(self.select_table_row)
        split.addWidget(self.node_table)

        side = QWidget()
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(5, 0, 0, 0)
        group = QGroupBox("Selected executable")
        form = QFormLayout(group)
        self.selected_label = QLabel("Select a node")
        self.selected_label.setWordWrap(True)
        form.addRow("Node:", self.selected_label)
        self.args_edit = QLineEdit()
        self.args_edit.setPlaceholderText("--ros-args -p parameter:=value")
        form.addRow("Arguments:", self.args_edit)
        self.start_selected = QPushButton("START SELECTED")
        self.start_selected.setObjectName("primary")
        self.start_selected.clicked.connect(self.start_selected_node)
        form.addRow(self.start_selected)
        self.stop_selected = QPushButton("STOP SELECTED")
        self.stop_selected.setObjectName("stop")
        self.stop_selected.clicked.connect(self.stop_selected_node)
        form.addRow(self.stop_selected)
        self.params_btn = QPushButton("Inspect / edit parameters")
        self.params_btn.clicked.connect(self.inspect_parameters)
        form.addRow(self.params_btn)
        self.external_btn = QPushButton("Inspect external ROS PIDs")
        self.external_btn.clicked.connect(self.inspect_external_processes)
        form.addRow(self.external_btn)
        side_layout.addWidget(group)

        launches = QGroupBox("Useful launch files")
        ll = QVBoxLayout(launches)
        self.launch_combo = QComboBox()
        ll.addWidget(self.launch_combo)
        self.launch_args = QLineEdit()
        self.launch_args.setPlaceholderText("launch arguments, e.g. start_on_launch:=false")
        ll.addWidget(self.launch_args)
        launch_btn = QPushButton("START LAUNCH FILE")
        launch_btn.setObjectName("primary")
        launch_btn.clicked.connect(self.start_launch_file)
        ll.addWidget(launch_btn)
        side_layout.addWidget(launches)
        side_layout.addStretch()
        split.addWidget(side)
        split.setSizes([680, 300])
        layout.addWidget(split)

    def _build_nav_tab(self):
        layout = QHBoxLayout(self.nav_tab)
        left = QVBoxLayout()
        map_group = QGroupBox("Navigation launch")
        mg = QFormLayout(map_group)
        self.map_path = QLineEdit(str(Path.home()/"vectra_ws"/"maps"/"pusantara_map1.yaml"))
        browse = QPushButton("…")
        browse.setFixedWidth(36)
        br = QHBoxLayout()
        br.addWidget(self.map_path)
        br.addWidget(browse)
        browse.clicked.connect(self.browse_map)
        mg.addRow("Map YAML:", br)
        self.nav_params = QLineEdit(str(Path.home()/"vectra_ws"/"src"/"pusantara_navigation"/"config"/"nav2_params.yaml"))
        mg.addRow("Nav2 params:", self.nav_params)
        nav_buttons = QHBoxLayout()
        self.nav_start = QPushButton("START NAV2")
        self.nav_start.setObjectName("primary")
        self.nav_start.clicked.connect(self.start_navigation)
        self.nav_stop = QPushButton("STOP NAV2")
        self.nav_stop.setObjectName("stop")
        self.nav_stop.clicked.connect(lambda: self.stop_process("NAV2"))
        nav_buttons.addWidget(self.nav_start)
        nav_buttons.addWidget(self.nav_stop)
        mg.addRow(nav_buttons)
        rviz_row = QHBoxLayout()
        rviz_start = QPushButton("OPEN RVIZ2")
        rviz_start.clicked.connect(self.start_rviz)
        rviz_stop = QPushButton("CLOSE RVIZ2")
        rviz_stop.setObjectName("stop")
        rviz_stop.clicked.connect(lambda: self.stop_process("RVIZ2"))
        rviz_row.addWidget(rviz_start)
        rviz_row.addWidget(rviz_stop)
        mg.addRow(rviz_row)
        left.addWidget(map_group)

        pose_group = QGroupBox("Current robot pose")
        pg = QFormLayout(pose_group)
        self.pose_label = QLabel("Waiting for /amcl_pose or /odom…")
        self.pose_label.setWordWrap(True)
        pg.addRow(self.pose_label)
        home_btn = QPushButton("SET CURRENT POSE AS HOME")
        home_btn.clicked.connect(self.set_home)
        pg.addRow(home_btn)
        save_btn = QPushButton("SAVE CURRENT POSE AS WAYPOINT")
        save_btn.clicked.connect(self.save_current_waypoint)
        pg.addRow(save_btn)
        left.addWidget(pose_group)
        left.addStretch()
        layout.addLayout(left, 3)

        right = QVBoxLayout()
        wp_group = QGroupBox("Saved destinations")
        wg = QVBoxLayout(wp_group)
        self.waypoint_list = QListWidget()
        self.waypoint_list.itemDoubleClicked.connect(self.go_selected_waypoint)
        wg.addWidget(self.waypoint_list, 1)
        actions = QGridLayout()
        go = QPushButton("GO")
        go.setObjectName("primary")
        go.clicked.connect(self.go_selected_waypoint)
        rename = QPushButton("RENAME")
        rename.clicked.connect(self.rename_waypoint)
        delete = QPushButton("DELETE")
        delete.setObjectName("stop")
        delete.clicked.connect(self.delete_waypoint)
        actions.addWidget(go, 0, 0)
        actions.addWidget(rename, 0, 1)
        actions.addWidget(delete, 0, 2)
        wg.addLayout(actions)
        note = QLabel("Use RViz2 SetInitialPose to initialize localization and 2D Goal Pose for manual goals. Saved destinations use Nav2 NavigateToPose.")
        note.setObjectName("muted")
        note.setWordWrap(True)
        wg.addWidget(note)
        right.addWidget(wp_group)
        layout.addLayout(right, 2)
        self.refresh_waypoint_list()

    def _build_logs_tab(self):
        layout = QVBoxLayout(self.logs_tab)
        bar = QHBoxLayout()
        self.log_filter = QComboBox()
        self.log_filter.addItem("All logs")
        self.log_filter.currentTextChanged.connect(self.render_logs)
        bar.addWidget(self.log_filter)
        clear = QPushButton("CLEAR VIEW")
        clear.clicked.connect(self.clear_log_view)
        bar.addWidget(clear)
        layout.addLayout(bar)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(4000)
        self.log_view.setLineWrapMode(QPlainTextEdit.NoWrap)
        layout.addWidget(self.log_view)

    def refresh_executables(self):
        self.executables = discover_executables()
        self.category_filter.blockSignals(True)
        current = self.category_filter.currentText()
        self.category_filter.clear()
        self.category_filter.addItem("All categories")
        for cat in sorted(set(x.category for x in self.executables)):
            self.category_filter.addItem(cat)
        idx = self.category_filter.findText(current)
        if idx >= 0: self.category_filter.setCurrentIndex(idx)
        self.category_filter.blockSignals(False)
        self.launch_combo.clear()
        self.launch_files = launch_files()
        for pkg, name, path in self.launch_files:
            self.launch_combo.addItem(f"{pkg} / {name}", (pkg, name, path))
        self.render_node_table()
        self.append_log("SYSTEM", f"Discovered {len(self.executables)} executables in workspace packages")

    def filter_nodes(self, *_):
        self.render_node_table()

    def render_node_table(self):
        term = self.search.text().lower()
        cat = self.category_filter.currentText()
        rows = [e for e in self.executables if
                (cat == "All categories" or e.category == cat) and
                (term in e.package.lower() or term in e.executable.lower() or term in e.category.lower())]
        self.node_table.setRowCount(len(rows))
        for r, exe in enumerate(rows):
            key = f"NODE:{exe.package}:{exe.executable}"
            for c, value in enumerate([exe.package, exe.executable, exe.category, self.state_text(key)]):
                item = QTableWidgetItem(value)
                if c == 3 and value.startswith("RUNNING"):
                    item.setForeground(Qt.green)
                self.node_table.setItem(r, c, item)
            start = QPushButton("START")
            start.clicked.connect(lambda checked=False, e=exe: self.start_node(e))
            start.setObjectName("primary")
            self.node_table.setCellWidget(r, 4, start)
            self.node_table.item(r, 0).setData(Qt.UserRole, exe)

    def select_table_row(self, row, col):
        item = self.node_table.item(row, 0)
        if not item: return
        self.selected_exe = item.data(Qt.UserRole)
        self.selected_label.setText(f"{self.selected_exe.package} / {self.selected_exe.executable}")
        self.args_edit.setText(self.default_args(self.selected_exe))
        self.update_selected_buttons()

    def default_args(self, exe):
        if exe.package == "vectra_yolo" and exe.executable == "yolo_detector":
            return "--ros-args -p debug:=true -p confidence_threshold:=0.6"
        if exe.package == "colour_detector" and exe.executable == "colour_detector":
            return "--ros-args -p colour:=red"
        if exe.package == "mold_detector":
            return "--ros-args -p image_topic:=/image_raw"
        return ""

    def start_selected_node(self):
        if self.selected_exe:
            self.start_node(self.selected_exe, self.args_edit.text())

    def start_node(self, exe, args=None):
        key = f"NODE:{exe.package}:{exe.executable}"
        if self.manager.is_running(key):
            QMessageBox.information(self, "Already running", f"{exe.package}/{exe.executable} is already managed by this application.")
            return
        external = self.external_ros_processes(exe.package, exe.executable)
        if external:
            details = "\n".join(f"PID {pid}: {cmd}" for pid, _, cmd in external)
            QMessageBox.warning(self, "Possible duplicate process",
                f"{exe.package}/{exe.executable} appears to be running outside this application.\n\n{details}\n\nStop or inspect the external PID first. Launch blocked to avoid duplicates.")
            return
        command = ["ros2", "run", exe.package, exe.executable]
        arg_text = args if args is not None else self.default_args(exe)
        try:
            command.extend(shlex.split(arg_text))
        except ValueError as exc:
            QMessageBox.warning(self, "Invalid arguments", str(exc))
            return
        self._start_process(key, command)

    def stop_selected_node(self):
        if self.selected_exe:
            self.stop_process(f"NODE:{self.selected_exe.package}:{self.selected_exe.executable}")

    def start_launch_file(self):
        data = self.launch_combo.currentData()
        if not data: return
        pkg, name, path = data
        key = f"LAUNCH:{pkg}:{name}"
        if self.manager.is_running(key):
            QMessageBox.information(self, "Already running", "This launch file is already running.")
            return
        args = shlex.split(self.launch_args.text())
        self._start_process(key, ["ros2", "launch", pkg, name] + args)

    def _start_process(self, key, command):
        env = os.environ.copy()
        env.setdefault("ROS_DOMAIN_ID", "1")
        env.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
        ok, message = self.manager.start(key, command, cwd=str(workspace_root()), env=env)
        self.append_log(key, message)
        self.status_label.setText(message)
        self.refresh_node_state_later()

    def stop_process(self, key):
        if not self.manager.is_running(key):
            QMessageBox.information(self, "Not managed", "This process was not started by Control Center V2. It will not be stopped automatically.")
            return
        ok, message = self.manager.stop(key)
        self.append_log(key, message)
        self.status_label.setText(message)
        self.refresh_node_state_later()

    def refresh_node_state_later(self):
        QTimer.singleShot(350, self.render_node_table)

    def state_text(self, key):
        snap = self.manager.snapshot()
        if key in snap and snap[key][1]:
            return f"RUNNING · PID {snap[key][0]}"
        return "STOPPED"

    def refresh_states(self):
        self.render_node_table()

    def update_selected_buttons(self):
        if not self.selected_exe: return
        key = f"NODE:{self.selected_exe.package}:{self.selected_exe.executable}"
        self.start_selected.setEnabled(not self.manager.is_running(key))
        self.stop_selected.setEnabled(self.manager.is_running(key))


    def external_ros_processes(self, package=None, executable=None):
        found = []
        uid = os.getuid() if hasattr(os, "getuid") else None
        for proc in psutil.process_iter(["pid", "name", "cmdline", "username"]):
            try:
                info = proc.info
                pid = int(info.get("pid") or 0)
                if pid <= 1 or pid == os.getpid():
                    continue
                if uid is not None and proc.uids().real != uid:
                    continue
                cmd = info.get("cmdline") or []
                joined = " ".join(str(x) for x in cmd)
                if not joined:
                    continue
                looks_ros = ("ros2 run" in joined or "ros2 launch" in joined or
                             ("lib/" in joined and ("ros2" in joined or "rclpy" in joined)))
                if not looks_ros:
                    continue
                if package and package not in joined:
                    continue
                if executable and executable not in joined:
                    continue
                found.append((pid, info.get("name") or "process", joined[:220]))
            except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                continue
        return found

    def inspect_external_processes(self):
        processes = self.external_ros_processes()
        if not processes:
            QMessageBox.information(self, "External ROS processes", "No external ros2 run/launch processes were found for your user.")
            return
        choices = [f"PID {pid} · {name} · {cmd}" for pid, name, cmd in processes]
        selected, ok = QInputDialog.getItem(self, "External ROS processes",
                                             "Select an external process (not started by this app):",
                                             choices, 0, False)
        if not ok or not selected:
            return
        try:
            pid = int(selected.split("PID ", 1)[1].split(" ", 1)[0])
            proc = psutil.Process(pid)
            if proc.uids().real != os.getuid():
                QMessageBox.warning(self, "Permission denied", "Only processes owned by your current user can be stopped here.")
                return
            cmd = " ".join(proc.cmdline())
            confirm = QMessageBox.warning(
                self, "Confirm external process stop",
                f"This process was NOT started by Control Center V2.\n\nPID: {pid}\nCommand: {cmd[:500]}\n\nSend SIGINT to this process only?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No
            )
            if confirm != QMessageBox.Yes:
                return
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=4)
                self.append_log("EXTERNAL", f"Stopped external PID {pid} with SIGINT")
            except psutil.TimeoutExpired:
                second = QMessageBox.question(self, "Process still running",
                    f"PID {pid} did not exit after SIGINT. Send SIGTERM?", QMessageBox.Yes | QMessageBox.No,
                    QMessageBox.No)
                if second == QMessageBox.Yes:
                    proc.terminate()
                    try:
                        proc.wait(timeout=2)
                    except psutil.TimeoutExpired:
                        third = QMessageBox.warning(self, "Force stop",
                            f"PID {pid} still has not exited. Send SIGKILL?", QMessageBox.Yes | QMessageBox.No,
                            QMessageBox.No)
                        if third == QMessageBox.Yes:
                            proc.kill()
                    self.append_log("EXTERNAL", f"Escalated stop for external PID {pid}")
            self.render_node_table()
        except (psutil.NoSuchProcess, psutil.AccessDenied, ValueError) as exc:
            QMessageBox.warning(self, "Could not stop process", str(exc))

    def inspect_parameters(self):
        if not self.selected_exe:
            QMessageBox.information(self, "Select node", "Select a node first.")
            return
        node_name, ok = QInputDialog.getText(self, "ROS parameters", "ROS node name (from ros2 node list):")
        if not ok or not node_name.strip(): return
        node_name = node_name.strip()
        try:
            env = os.environ.copy()
            p = subprocess.run(["ros2", "param", "list", node_name], capture_output=True, text=True, timeout=6, env=env)
            if p.returncode != 0:
                raise RuntimeError(p.stderr.strip() or "Node is not available")
            names = [x.strip() for x in p.stdout.splitlines() if x.strip()]
            values = []
            for name in names:
                v = subprocess.run(["ros2", "param", "get", node_name, name], capture_output=True, text=True, timeout=4, env=env)
                values.append((name, (v.stdout or v.stderr).strip()))
            summary = "\\n".join(f"{name} = {value}" for name, value in values) or "No parameters returned."
            if not values:
                QMessageBox.information(self, f"Parameters: {node_name}", summary)
                return
            selected, edit = QInputDialog.getItem(
                self, f"Parameters: {node_name}",
                "Live parameters (choose one to edit):",
                [f"{name} = {value}" for name, value in values], 0, False
            )
            if not edit or not selected:
                QMessageBox.information(self, f"Parameters: {node_name}", summary[:12000])
                return
            param_name = selected.split(" = ", 1)[0]
            old_value = dict(values).get(param_name, "")
            new_value, change = QInputDialog.getText(
                self, f"Edit {param_name}",
                f"Current value: {old_value}\\nEnter new value (ROS CLI syntax):",
                text=old_value.split(": ", 1)[-1]
            )
            if change:
                result = subprocess.run(
                    ["ros2", "param", "set", node_name, param_name, new_value],
                    capture_output=True, text=True, timeout=8, env=env
                )
                output = (result.stdout or result.stderr).strip()
                self.append_log("PARAMS", f"{node_name}.{param_name} := {new_value} | {output}")
                QMessageBox.information(self, "Parameter update", output or "Parameter command completed.")
            else:
                QMessageBox.information(self, f"Parameters: {node_name}", summary[:12000])
        except Exception as exc:
            QMessageBox.warning(self, "Parameter inspection failed", str(exc))

    def start_navigation(self):
        pkg = "pusantara_navigation"
        launch = "navigation.launch.py"
        map_file = Path(self.map_path.text()).expanduser()
        params_file = Path(self.nav_params.text()).expanduser()
        if not map_file.exists():
            QMessageBox.warning(self, "Map not found", f"Map YAML does not exist:\n{map_file}")
            return
        if not params_file.exists():
            QMessageBox.warning(self, "Params not found", f"Nav2 params file does not exist:\n{params_file}")
            return
        key = "NAV2"
        if self.manager.is_running(key):
            QMessageBox.information(self, "Already running", "Nav2 launch is already managed and running.")
            return
        cmd = ["ros2", "launch", pkg, launch, "use_sim_time:=False", "autostart:=True",
               f"map:={map_file}", f"params_file:={params_file}"]
        self._start_process(key, cmd)

    def start_rviz(self):
        key = "RVIZ2"
        if self.manager.is_running(key):
            QMessageBox.information(self, "Already open", "RViz2 is already open from this application.")
            return
        try:
            from ament_index_python.packages import get_package_share_directory
            config = str(Path(get_package_share_directory("pusantara_control_center_v2"))/"rviz"/"control_center_v2.rviz")
        except Exception:
            config = str(Path(__file__).resolve().parents[2]/"rviz"/"control_center_v2.rviz")
        self._start_process(key, ["rviz2", "-d", config])

    def browse_map(self):
        path, _ = QFileDialog.getOpenFileName(self, "Select map YAML", str(Path.home()/"vectra_ws"/"maps"), "Map YAML (*.yaml *.yml)")
        if path: self.map_path.setText(path)

    def on_pose(self, pose):
        self.pose = pose
        x, y, yaw, source = pose
        self.pose_label.setText(f"x: {x:.2f} m    y: {y:.2f} m    yaw: {yaw:.2f} rad\nSource: /{ 'amcl_pose' if source == 'amcl' else 'odom' }")

    def set_ros_status(self, text):
        self.ros_badge.setText("ROS: " + text[:52])
        self.append_log("ROS", text)

    def load_waypoints(self):
        try:
            data = json.loads(self.waypoint_path.read_text())
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}

    def save_waypoints(self):
        self.waypoint_path.parent.mkdir(parents=True, exist_ok=True)
        self.waypoint_path.write_text(json.dumps(self.waypoints, indent=2))

    def refresh_waypoint_list(self):
        self.waypoint_list.clear()
        for name, pose in self.waypoints.items():
            suffix = "  [HOME]" if name == "Home" else ""
            item = QListWidgetItem(f"{name}{suffix}   ({pose['x']:.2f}, {pose['y']:.2f})")
            item.setData(Qt.UserRole, name)
            self.waypoint_list.addItem(item)

    def require_pose(self):
        if not self.pose:
            QMessageBox.warning(self, "Pose unavailable", "No pose received yet. Start localization and wait for /amcl_pose, or check /odom.")
            return False
        if self.pose[3] != "amcl":
            reply = QMessageBox.question(self, "Odometry pose", "Only /odom is available. This pose may not be in the map frame. Save/use it anyway?", QMessageBox.Yes | QMessageBox.No)
            return reply == QMessageBox.Yes
        return True

    def set_home(self):
        if not self.require_pose(): return
        x, y, yaw, source = self.pose
        self.waypoints["Home"] = {"x":x, "y":y, "yaw":yaw, "source":source}
        self.save_waypoints()
        self.refresh_waypoint_list()
        self.append_log("WAYPOINT", f"Home saved at x={x:.2f}, y={y:.2f}")

    def save_current_waypoint(self):
        if not self.require_pose(): return
        name, ok = QInputDialog.getText(self, "Save waypoint", "Waypoint name:")
        if not ok or not name.strip(): return
        name = name.strip()
        x, y, yaw, source = self.pose
        self.waypoints[name] = {"x":x, "y":y, "yaw":yaw, "source":source}
        self.save_waypoints()
        self.refresh_waypoint_list()
        self.append_log("WAYPOINT", f"Saved {name} at x={x:.2f}, y={y:.2f}")

    def selected_waypoint_name(self):
        item = self.waypoint_list.currentItem()
        return item.data(Qt.UserRole) if item else None

    def go_selected_waypoint(self, *_):
        name = self.selected_waypoint_name()
        if not name: return
        pose = self.waypoints[name]
        if not self.bridge.ready:
            QMessageBox.warning(self, "ROS unavailable", "ROS pose/action bridge is not connected.")
            return
        confirm = QMessageBox.question(self, "Navigate", f"Send robot to '{name}'?\nX={pose['x']:.2f}, Y={pose['y']:.2f}", QMessageBox.Yes | QMessageBox.No)
        if confirm == QMessageBox.Yes:
            self.bridge.send_goal(pose["x"], pose["y"], pose.get("yaw", 0.0))

    def rename_waypoint(self):
        old = self.selected_waypoint_name()
        if not old: return
        new, ok = QInputDialog.getText(self, "Rename waypoint", "New name:", text=old)
        if not ok or not new.strip(): return
        new = new.strip()
        if new in self.waypoints and new != old:
            QMessageBox.warning(self, "Name exists", "A waypoint with that name already exists.")
            return
        self.waypoints[new] = self.waypoints.pop(old)
        self.save_waypoints()
        self.refresh_waypoint_list()

    def delete_waypoint(self):
        name = self.selected_waypoint_name()
        if not name: return
        if name == "Home":
            QMessageBox.warning(self, "Home protected", "Rename or replace Home; it cannot be deleted.")
            return
        if QMessageBox.question(self, "Delete waypoint", f"Delete '{name}'?", QMessageBox.Yes | QMessageBox.No) == QMessageBox.Yes:
            self.waypoints.pop(name, None)
            self.save_waypoints()
            self.refresh_waypoint_list()

    def on_process_output(self, key, line):
        self.append_log(key, line)

    def on_process_exit(self, key, code):
        self.append_log(key, f"Process exited with code {code}")
        self.status_label.setText(f"{key} exited ({code})")
        self.render_node_table()

    def append_log(self, source, message):
        stamp = datetime.now().strftime("%H:%M:%S")
        line = f"[{stamp}] [{source}] {message}"
        if hasattr(self, "log_view"):
            self._all_logs.append(line) if hasattr(self, "_all_logs") else None
            if not hasattr(self, "_all_logs"): self._all_logs = [line]
            selected = self.log_filter.currentText() if hasattr(self, "log_filter") else "All logs"
            if selected == "All logs" or selected == source:
                self.log_view.appendPlainText(line)
        if hasattr(self, "log_filter") and self.log_filter.findText(source) < 0:
            self.log_filter.addItem(source)

    def render_logs(self):
        if not hasattr(self, "_all_logs"): return
        selected = self.log_filter.currentText()
        self.log_view.setPlainText("\n".join(
            line for line in self._all_logs
            if selected == "All logs" or f"[{selected}]" in line
        ))

    def clear_log_view(self):
        self._all_logs = []
        self.log_view.clear()

    def stop_all_managed(self):
        if QMessageBox.question(self, "Stop managed processes",
            "Send SIGINT to every process started by this application?\nProcesses started in other terminals will not be touched.",
            QMessageBox.Yes | QMessageBox.No) != QMessageBox.Yes:
            return
        for result in self.manager.stop_all():
            self.append_log("SYSTEM", str(result))
        self.render_node_table()

    def closeEvent(self, event):
        self.refresh_timer.stop()
        self.manager.stop_all()
        self.bridge.shutdown()
        event.accept()
