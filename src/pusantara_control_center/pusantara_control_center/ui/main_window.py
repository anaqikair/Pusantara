"""Subsystem-first PyQt5 user interface."""
import os, time
from pathlib import Path
import psutil
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (
    QAbstractItemView, QComboBox, QDoubleSpinBox, QFrame, QGridLayout,
    QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton, QPlainTextEdit,
    QTabWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget, QHeaderView
)
from ..core.process_manager import ProcessManager
from ..core.ros_bridge import RosBridge
from ..core.workspace import PROFILES, discover_executables, rviz_config

STYLE = """
QWidget{background:#10171e;color:#e7edf3;font-family:'Inter','Segoe UI';font-size:13px}
QMainWindow{background:#0b1117} QFrame#card{background:#17232e;border:1px solid #2a3a48;border-radius:9px}
QLabel#brand{font-size:18px;font-weight:700;letter-spacing:1px} QLabel#muted{color:#91a2b1}
QLabel#metric{font-size:24px;font-weight:650}
QPushButton{background:#263847;border:1px solid #3b5264;border-radius:6px;padding:8px 12px}
QPushButton:hover{background:#344d60} QPushButton#primary{background:#176c58;border-color:#238b70}
QPushButton#danger{background:#722e35;border-color:#9c414a}
QComboBox,QDoubleSpinBox,QPlainTextEdit,QTableWidget{background:#131e27;border:1px solid #334654;border-radius:5px;padding:5px}
QHeaderView::section{background:#1d2b37;color:#aebdca;padding:7px;border:0}
QTabWidget::pane{border:1px solid #293b49;border-radius:7px}
QTabBar::tab{background:#15212b;padding:10px 15px;margin-right:3px}
QTabBar::tab:selected{background:#293e50}
"""

class Metric(QFrame):
    def __init__(self, title):
        super().__init__()
        self.setObjectName("card")
        box = QVBoxLayout(self)
        t = QLabel(title); t.setObjectName("muted")
        self.value = QLabel("—"); self.value.setObjectName("metric")
        box.addWidget(t); box.addWidget(self.value)

class ControlCenter(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PUSANTARA Control Center")
        self.resize(1240, 800); self.setMinimumSize(980, 650); self.setStyleSheet(STYLE)
        self.manager = ProcessManager()
        self.ros = RosBridge()
        self.graph = {"nodes": [], "topics": [], "connected": False}
        self.ros.graph_updated.connect(self.on_graph)
        self.ros.exploration_status.connect(lambda s: self.explore_status.setText("Exploration: "+s))
        self.ros.nav_status.connect(lambda s: self.nav_status.setText("Nav2: "+s))
        self.ros.ros_error.connect(self.on_ros_error)
        self.ros.start()

        central = QWidget(); self.setCentralWidget(central); outer = QVBoxLayout(central)
        head = QHBoxLayout()
        brand = QLabel("PUSANTARA  /  CONTROL CENTER"); brand.setObjectName("brand")
        self.ros_state = QLabel("ROS 2 • CONNECTING"); self.ros_state.setObjectName("muted")
        head.addWidget(brand); head.addStretch(); head.addWidget(self.ros_state); outer.addLayout(head)
        self.tabs = QTabWidget(); outer.addWidget(self.tabs)
        self.tabs.addTab(self.make_overview(), "Overview")
        self.tabs.addTab(self.make_navigation(), "Navigation")
        self.tabs.addTab(self.make_exploration(), "Exploration")
        self.tabs.addTab(self.make_subsystems(), "Subsystems")
        self.tabs.addTab(self.make_nodes(), "ROS nodes")
        self.tabs.addTab(self.make_processes(), "Processes & logs")
        self.timer = QTimer(self); self.timer.timeout.connect(self.refresh); self.timer.start(1800)
        self.refresh(); self.discover()

    def panel(self, title, subtitle=""):
        f = QFrame(); f.setObjectName("card"); v = QVBoxLayout(f)
        h = QLabel(title); h.setStyleSheet("font-weight:650;font-size:14px"); v.addWidget(h)
        if subtitle:
            s = QLabel(subtitle); s.setObjectName("muted"); s.setWordWrap(True); v.addWidget(s)
        return f, v

    def table(self, headers):
        t = QTableWidget(0, len(headers)); t.setHorizontalHeaderLabels(headers)
        t.setSelectionBehavior(QAbstractItemView.SelectRows)
        t.setSelectionMode(QAbstractItemView.SingleSelection)
        t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        t.horizontalHeader().setStretchLastSection(True); t.verticalHeader().hide()
        return t

    def spin(self, lo=-1000, hi=1000, step=.1):
        s=QDoubleSpinBox(); s.setRange(lo,hi); s.setDecimals(3); s.setSingleStep(step); return s

    def make_overview(self):
        p=QWidget(); v=QVBoxLayout(p); g=QGridLayout(); self.metrics={}
        for i,(k,n) in enumerate([("cpu","CPU"),("ram","Memory"),("disk","Disk"),
            ("temp","Thermal"),("nodes","ROS nodes"),("uptime","Uptime")]):
            m=Metric(n); self.metrics[k]=m; g.addWidget(m,i//3,i%3)
        v.addLayout(g)
        f,box=self.panel("Subsystem health","Presence is inferred from discovered ROS node names; it is not a hardware self-test.")
        self.subtable=self.table(["Subsystem","Expected node hints","Detected"])
        self.expected={
            "Hardware":["serial_bridge","motion_manager","imu_node","hlds_laser_publisher"],
            "Odometry / TF":["odometry_node","laser_tf"],
            "Navigation":["map_server","amcl","planner_server","controller_server","bt_navigator"],
            "Exploration":["frontier_explorer"],
            "Perception":["webcam_pub","yolo_detector","apriltag_detector"],
        }
        for label,nodes in self.expected.items():
            r=self.subtable.rowCount(); self.subtable.insertRow(r)
            self.subtable.setItem(r,0,QTableWidgetItem(label))
            self.subtable.setItem(r,1,QTableWidgetItem(", ".join(nodes)))
            self.subtable.setItem(r,2,QTableWidgetItem("Discovering…"))
        box.addWidget(self.subtable); v.addWidget(f,1)
        self.events=QPlainTextEdit(); self.events.setReadOnly(True); self.events.setMaximumHeight(100)
        self.events.setPlaceholderText("Application events…"); v.addWidget(self.events)
        return p

    def make_navigation(self):
        p=QWidget(); v=QVBoxLayout(p)
        f,box=self.panel("Nav2 navigation","Saved-map mode uses navigation.launch.py (map_server + AMCL). SLAM mode uses navigation_slam.launch.py and expects SLAM Toolbox to publish /map.")
        row=QHBoxLayout(); self.nav_mode=QComboBox()
        self.nav_mode.addItems(["Saved map / AMCL","SLAM map source"])
        b=QPushButton("Start navigation"); b.setObjectName("primary"); b.clicked.connect(self.start_navigation)
        rv=QPushButton("Open RViz map"); rv.clicked.connect(self.open_rviz)
        row.addWidget(self.nav_mode,1); row.addWidget(b); row.addWidget(rv); box.addLayout(row)
        pose=QHBoxLayout()
        self.px,self.py,self.pyaw=self.spin(),self.spin(),self.spin(-3.14,3.14,.05)
        for text,w in [("Initial X",self.px),("Initial Y",self.py),("Yaw rad",self.pyaw)]:
            pose.addWidget(QLabel(text)); pose.addWidget(w)
        pb=QPushButton("Publish initial pose"); pb.clicked.connect(self.publish_pose); pose.addWidget(pb); box.addLayout(pose)
        goal=QHBoxLayout()
        self.gx,self.gy,self.gyaw=self.spin(),self.spin(),self.spin(-3.14,3.14,.05)
        for text,w in [("Goal X",self.gx),("Goal Y",self.gy),("Yaw rad",self.gyaw)]:
            goal.addWidget(QLabel(text)); goal.addWidget(w)
        send=QPushButton("Send goal"); send.setObjectName("primary"); send.clicked.connect(self.send_goal)
        cancel=QPushButton("Cancel goal"); cancel.setObjectName("danger"); cancel.clicked.connect(self.ros.cancel_goal)
        goal.addWidget(send); goal.addWidget(cancel); box.addLayout(goal)
        self.nav_status=QLabel("Nav2: waiting for navigate_to_pose"); self.nav_status.setObjectName("muted"); box.addWidget(self.nav_status)
        v.addWidget(f)
        note=QLabel("RViz is launched as a separate managed window. Use its 2D Pose Estimate and 2D Goal Pose tools for map interaction.")
        note.setObjectName("muted"); note.setWordWrap(True); v.addWidget(note); return p

    def make_exploration(self):
        p=QWidget(); v=QVBoxLayout(p)
        f,box=self.panel("Frontier exploration","Repository node: pusantara_exploration/frontier_explorer. It subscribes to /map, sends Nav2 navigate_to_pose goals, listens to /exploration/enable and publishes /exploration/status.")
        row=QHBoxLayout()
        launch=QPushButton("Launch explorer"); launch.clicked.connect(self.launch_explorer)
        enable=QPushButton("Enable exploration"); enable.setObjectName("primary")
        enable.clicked.connect(lambda:self.ros.set_exploration(True))
        pause=QPushButton("Pause exploration"); pause.setObjectName("danger")
        pause.clicked.connect(lambda:self.ros.set_exploration(False))
        row.addWidget(launch); row.addWidget(enable); row.addWidget(pause); box.addLayout(row)
        self.explore_status=QLabel("Exploration: waiting for /exploration/status")
        self.explore_status.setStyleSheet("font-size:16px;font-weight:650"); box.addWidget(self.explore_status)
        v.addWidget(f); return p

    def make_subsystems(self):
        p=QWidget(); v=QVBoxLayout(p)
        f,box=self.panel("Launch profiles","Profiles match launch files in the PUSANTARA repository. Check the ROS graph before starting a profile to avoid duplicate nodes.")
        row=QHBoxLayout(); self.profile=QComboBox(); self.profile.addItems(PROFILES.keys())
        start=QPushButton("Start profile"); start.setObjectName("primary"); start.clicked.connect(self.start_profile)
        row.addWidget(self.profile,1); row.addWidget(start); box.addLayout(row)
        self.launch_table=self.table(["Profile","State","PID","Log"]); box.addWidget(self.launch_table)
        stop=QPushButton("Stop selected profile"); stop.setObjectName("danger"); stop.clicked.connect(self.stop_selected)
        box.addWidget(stop); v.addWidget(f); return p

    def make_nodes(self):
        p=QWidget(); v=QVBoxLayout(p)
        f,box=self.panel("ROS graph and installed executables","ROS graph entries are observational. The executable picker launches a new ros2 run child process; it does not attach ownership to existing nodes.")
        row=QHBoxLayout(); self.executable=QComboBox(); self.executable.setEditable(True)
        refresh=QPushButton("Refresh executables"); refresh.clicked.connect(self.discover)
        run=QPushButton("Run selected"); run.clicked.connect(self.run_executable)
        row.addWidget(self.executable,1); row.addWidget(run); row.addWidget(refresh); box.addLayout(row)
        self.nodes_table=self.table(["Discovered ROS node"]); box.addWidget(self.nodes_table)
        v.addWidget(f); return p

    def make_processes(self):
        p=QWidget(); v=QVBoxLayout(p)
        f,box=self.panel("Managed processes","Only process groups started by this Control Center can be stopped here. Unmanaged processes are never killed by name.")
        self.process_table=self.table(["Name","PID","State","Uptime","Log"]); box.addWidget(self.process_table)
        stop=QPushButton("Stop all managed processes"); stop.setObjectName("danger"); stop.clicked.connect(self.stop_all)
        box.addWidget(stop); v.addWidget(f); return p

    def log(self,msg):
        self.events.appendPlainText(msg)

    def start(self,key,cmd):
        try:
            pid=self.manager.start(key,cmd,os.environ.copy())
            self.log(f"Started {key} (PID {pid})"); self.refresh_tables()
        except Exception as e:
            QMessageBox.warning(self,"Launch failed",str(e)); self.log(f"ERROR {key}: {e}")

    def start_navigation(self):
        if self.nav_mode.currentIndex()==0:
            self.start("Navigation",["ros2","launch","pusantara_navigation","navigation.launch.py"])
        else:
            self.start("Navigation",["ros2","launch","pusantara_navigation","navigation_slam.launch.py"])

    def launch_explorer(self):
        self.start("Frontier exploration",PROFILES["Frontier exploration"])

    def start_profile(self):
        key=self.profile.currentText(); self.start(key,PROFILES[key])

    def open_rviz(self):
        try:
            config=rviz_config()
            if not Path(config).exists(): raise RuntimeError("RViz config not found; rebuild/source package.")
            self.start("RViz2",["ros2","run","rviz2","rviz2","-d",config])
        except Exception as e: QMessageBox.warning(self,"RViz unavailable",str(e))

    def publish_pose(self):
        self.ros.set_initial_pose(self.px.value(),self.py.value(),self.pyaw.value())
        self.log("Published initial pose to /initialpose")

    def send_goal(self):
        self.ros.send_goal(self.gx.value(),self.gy.value(),self.gyaw.value())

    def discover(self):
        pairs,error=discover_executables(os.environ.copy())
        self.executable.clear()
        self.executable.addItems([f"{p}/{e}" for p,e in pairs])
        if error: self.log("Executable discovery: "+error)

    def run_executable(self):
        value=self.executable.currentText().strip()
        if "/" not in value:
            QMessageBox.information(self,"Select executable","Choose a package/executable pair."); return
        package,exe=value.split("/",1)
        self.start(f"node:{package}/{exe}",["ros2","run",package,exe])

    def stop_selected(self):
        row=self.launch_table.currentRow()
        if row<0:return
        item=self.launch_table.item(row,0)
        if item:self.stop_key(item.text())

    def stop_key(self,key):
        ok,msg=self.manager.stop(key); self.log(f"{key}: {msg}"); self.refresh_tables()

    def stop_all(self):
        answer=QMessageBox.question(self,"Stop managed processes",
            "Gracefully stop every process started by this Control Center?",
            QMessageBox.Yes|QMessageBox.No,QMessageBox.No)
        if answer==QMessageBox.Yes:
            for k,result in self.manager.stop_all().items(): self.log(f"{k}: {result[1]}")
            self.refresh_tables()

    def on_graph(self,data):
        self.graph=data
        self.ros_state.setText(f"ROS 2 • CONNECTED • {len(data['nodes'])} nodes")
        self.nodes_table.setRowCount(0)
        for name in data["nodes"]:
            r=self.nodes_table.rowCount(); self.nodes_table.insertRow(r)
            self.nodes_table.setItem(r,0,QTableWidgetItem(name))
        observed=data["nodes"]
        for r,label in enumerate(self.expected):
            found=[hint for hint in self.expected[label] if any(hint in n for n in observed)]
            self.subtable.setItem(r,2,QTableWidgetItem(f"{len(found)}/{len(self.expected[label])} detected"))
        self.refresh_tables()

    def on_ros_error(self,msg):
        self.ros_state.setText("ROS 2 • ERROR"); self.log("ROS: "+msg)

    def refresh_tables(self):
        rows=self.manager.snapshot()
        self.launch_table.setRowCount(0); self.process_table.setRowCount(0)
        for item in rows:
            if item["key"]=="RViz2" or item["key"].startswith("node:"): pass
            else:
                r=self.launch_table.rowCount(); self.launch_table.insertRow(r)
                for c,val in enumerate([item["key"],item["state"],str(item["pid"]),item["log"]]):
                    self.launch_table.setItem(r,c,QTableWidgetItem(val))
            r=self.process_table.rowCount(); self.process_table.insertRow(r)
            vals=[item["key"],str(item["pid"]),item["state"],self.uptime(item["uptime"]),item["log"]]
            for c,val in enumerate(vals): self.process_table.setItem(r,c,QTableWidgetItem(val))

    @staticmethod
    def uptime(sec):
        d,rem=divmod(int(sec),86400); h,rem=divmod(rem,3600); m=rem//60
        return f"{d}d {h:02d}h" if d else f"{h:02d}h {m:02d}m"

    def refresh(self):
        try:
            mem=psutil.virtual_memory(); disk=psutil.disk_usage("/")
            temps=[]
            for f in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
                try:
                    x=float(f.read_text().strip()); temps.append(x/1000 if x>1000 else x)
                except (OSError,ValueError): pass
            up=int(time.time()-psutil.boot_time())
            vals={"cpu":f"{psutil.cpu_percent():.0f}%","ram":f"{mem.percent:.0f}%",
                "disk":f"{disk.percent:.0f}%","temp":f"{max(temps):.1f} °C" if temps else "N/A",
                "nodes":str(len(self.graph["nodes"])),"uptime":self.uptime(up)}
            for k,val in vals.items(): self.metrics[k].value.setText(val)
            self.refresh_tables()
        except Exception as e: self.log(f"Metrics error: {e}")

    def closeEvent(self,event):
        ans=QMessageBox.question(self,"Exit Control Center",
            "Stop processes managed by this application before exiting?",
            QMessageBox.Yes|QMessageBox.No|QMessageBox.Cancel,QMessageBox.Yes)
        if ans==QMessageBox.Cancel: event.ignore(); return
        self.timer.stop()
        if ans==QMessageBox.Yes: self.manager.stop_all()
        self.ros.close(); event.accept()
