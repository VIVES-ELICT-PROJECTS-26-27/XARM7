#!/usr/bin/env python3
"""Hoofdbestand voor Dammen 10x10 op de xArm via MoveIt."""

import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass

from PySide6.QtCore import QObject, QTimer, Signal
from PySide6.QtWidgets import QApplication

for _extra_dir in ("/home/ubuntu/src", "/home/ubuntu/ros2_ws/src"):
    if os.path.isdir(_extra_dir) and _extra_dir not in sys.path:
        sys.path.insert(0, _extra_dir)

from agentgui import Agent
from board import Board
from game import CheckerGame

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Pose
from xarm_msgs.srv import PlanPose, PlanExec, PlanJoint
try:
    from xarm_msgs.msg import RobotMsg
except ImportError:  # oudere xarm_msgs
    RobotMsg = None


# ======================================================================
# 1. INSTELLINGEN
# ======================================================================

AUTEURS = "Senne Herman, Keano Ruelle, Brighten Delbaere, Jan-Lennert Sels"
COPYRIGHT_JAAR = "2026"
COPYRIGHT_HOUDER = "Hogeschool VIVES"
LICENSE_INFO = "Alle rechten voorbehouden"

ROBOT_IP = "192.168.1.237"
AUTO_CONNECT = True

# True: de GUI start zelf de juiste MoveIt-stack (echte driver of fake/simulatie)
# en stopt/herstart die bij het wisselen tussen 'robotarm' en 'simulatie'.
# False: je start de stack zelf; de GUI controleert dan wel of die bij de gekozen modus past.
AUTO_START_LAUNCH = True

# Model voor de launchbestanden: xarm_planner/<model>_planner_{realmove|fake}.launch.py
XARM_MODEL = "xarm7"            # gelijk aan entrypoint.sh
LAUNCH_TIMEOUT_SEC = 60.0
LAUNCH_GRIPPER_ARGS = ["add_gripper:=true", "gripper_version:=G2"]
LAUNCH_EXTRA_ARGS = []          # bv. ["show_rviz:=false"]
ROS_SETUP_FILES = [             # worden in volgorde gesourced (bestaande bestanden)
    "/opt/ros/humble/setup.bash",
    "/opt/ros/jazzy/setup.bash",
    "/home/ubuntu/ros2_ws/install/setup.bash",
    "/home/ubuntu/overlay_ws/install/setup.bash",
]
# In robotarm-modus moet de xArm-driver (met echte verbinding) actief zijn
REAL_STATE_TOPIC = "/xarm/robot_states"   # sinds 2022 heet het topic robot_states (was xarm_states)
STATE_TOPIC_SUFFIXES = ("robot_states", "xarm_states")
REAL_DRIVER_NODES = ("ufactory_driver", "xarm_driver", "xarm_driver_node")
# True: een niet door de GUI gestarte stack die niet bij de modus past wordt gekilld.
# LET OP: draait de stack als hoofdproces van de Docker-container (entrypoint 'planner'),
# dan stopt de container hiermee. Laat dit dan op False en start de container met het robot-IP.
KILL_EXTERNAL_STACK = True
EXTERNAL_STACK_PATTERN = ("xarm_planner|xarm_moveit_config|xarm_api|move_group|ros2_control_node|"
                          "rviz2|robot_state_publisher|ufactory_driver|xarm_driver")
# False: de simulatiestack start zonder eigen RViz-venster (dan zie je alleen het echte RViz)
SIM_SHOW_RVIZ = True
# Aparte ROS-domeinen: de simulatie draait in een EIGEN domein en ziet de echte arm niet
# (en andersom). Het echte domein is gelijk aan ROS_DOMAIN_ID van de container (42).
REAL_DOMAIN_ID = int(os.environ.get("ROS_DOMAIN_ID", "42"))
SIM_DOMAIN_ID = REAL_DOMAIN_ID + 1
# Seconden wachten op statusdata van de fysieke arm na het starten van de driver
REAL_ARM_TIMEOUT_SEC = 40.0
# True: bij 'geen statusdata' blijft de stack (en RViz) draaien zodat je de oorzaak kunt zien
# en gewoon op 'opnieuw proberen' kunt klikken.
KEEP_STACK_ON_ARM_ERROR = True
# TCP-poorten van de xArm-controller die bereikbaar moeten zijn voordat de driver start
ARM_CHECK_PORTS = (502, 30001)
# Grijper is verplicht op de echte arm (anders zou de arm 'blind' bewegen)
REQUIRE_GRIPPER_REAL = True

# Eventuele aparte ROS 2 service-prefixes indien beide tegelijk actief zijn
ARM_SERVICE_PREFIX = ""
SIM_SERVICE_PREFIX = ""

BOARD_DIM_MM = 450.0
BOARD_SQUARES_PER_SIDE = 10
N = BOARD_SQUARES_PER_SIDE
FILES = "abcdefghijklmnopqrstuvwxyz"[:N]
SQUARE_SIZE_MM = BOARD_DIM_MM / N

BASE_TO_BOARD_EDGE_X_MM = 175.0
BOARD_BASE_X_MM = 0.0
BOARD_BASE_Y_MM = 0.0

GLOBAL_OFFSET_X_MM = 0.0
GLOBAL_OFFSET_Y_MM = 0.0
CORNER_OFFSETS_MM = {
    "a1":  (0.0, 0.0),
    "j1":  (0.0, 0.0),
    "a10": (0.0, 0.0),
    "j10": (0.0, 0.0),
}

# Extra X/Y-offset enkel actief in simulatie- (fake-)modus
SIM_OFFSET_X_MM = 220.0
SIM_OFFSET_Y_MM = 0.0

Z_TRAVEL_HEIGHT_MM = 125.0
Z_PICK_HEIGHT_MM = 98.0
Z_PLACE_HEIGHT_MM = 110.0
Z_BOARD_CHECK_HEIGHT_MM = 125.0

# G2 gripper: 0 = dicht (0.85 rad), 850 = open (0.0 rad)
GRIPPER_CLOSE_POS = 28.5
GRIPPER_OPEN_POS = 800.0
GRIPPER_MAX_POS = 850.0
GRIPPER_MAX_RAD = 0.85

DISCARD_BASE_X_MM = 45.0
DISCARD_BASE_Y_MM = -480.0
DISCARD_STEP_X_MM = 35.0
DISCARD_ROW_STEP_Y_MM = -35.0

PAUSE_AFTER_MOVE_SEC = 1.0

ROLL_DEG = 180.0
PITCH_DEG = 0.0
YAW_DEG = 0.0

RANK_DIR_X = 1
FILE_DIR_Y = -1

SERVICE_TIMEOUT_SEC = 10.0


@dataclass(frozen=True)
class Mode:
    id: str
    title: str
    description: str
    ai_sides: tuple = ()
    needs_difficulty: bool = False
    names: tuple = ("Speler 1", "Speler 2")


@dataclass(frozen=True)
class Difficulty:
    label: str
    description: str
    depth: int


MODES = [
    Mode("pva", "Speler vs AI",
         "Speel tegen de computer. De arm voert jouw zet en de zet van de AI uit.",
         ai_sides=(1,), needs_difficulty=True, names=("Jij", "AI")),
    Mode("pvp", "Speler vs Speler",
         "Twee spelers spelen om de beurt op het scherm; de arm verzet de stukken.",
         ai_sides=(), needs_difficulty=False, names=("Speler 1", "Speler 2")),
    Mode("aivai", "AI vs AI",
         "Demonstratie: twee computers spelen tegen elkaar op het fysieke bord.",
         ai_sides=(-1, 1), needs_difficulty=True, names=("AI 1", "AI 2")),
]

DIFFICULTIES = [
    Difficulty("Makkelijk", "Kijkt 2 zetten vooruit. Goed om te oefenen.", 2),
    Difficulty("Gemiddeld", "Kijkt 3 zetten vooruit. Een eerlijke tegenstander.", 3),
    Difficulty("Moeilijk", "Kijkt 4 zetten vooruit. Denkt langer na per zet.", 4),
]


# ======================================================================
# 2. ROBOT (MOVEIT) & COÖRDINATEN
# ======================================================================

def is_playable(col: int, row: int) -> bool:
    return (col + row) % 2 == 0


def ros_to_game_rc(col: int, row: int) -> tuple[int, int]:
    return row, (N - 1) - col


def game_to_ros_col_row(r: int, c: int) -> tuple[int, int]:
    return (N - 1) - c, r


def draughts_number(col: int, row: int) -> int:
    gr, gc = ros_to_game_rc(col, row)
    return ((gr * N + gc) // 2) + 1


def format_sq(col: int, row: int) -> str:
    return f"{FILES[col]}{row + 1}"


def active_offsets_mm(simulation_mode: bool = False) -> tuple[float, float]:
    sim_x = SIM_OFFSET_X_MM if simulation_mode else 0.0
    sim_y = SIM_OFFSET_Y_MM if simulation_mode else 0.0
    return GLOBAL_OFFSET_X_MM + sim_x, GLOBAL_OFFSET_Y_MM + sim_y


def square_to_board_coords(col: int, row: int, simulation_mode: bool = False) -> tuple[float, float]:
    target_x = BOARD_BASE_X_MM + RANK_DIR_X * row * SQUARE_SIZE_MM
    target_y = BOARD_BASE_Y_MM + FILE_DIR_Y * col * SQUARE_SIZE_MM

    n = N - 1
    u = col / n
    v = row / n
    c = CORNER_OFFSETS_MM
    dx = ((1 - u) * (1 - v) * c["a1"][0] + u * (1 - v) * c["j1"][0]
          + (1 - u) * v * c["a10"][0] + u * v * c["j10"][0])
    dy = ((1 - u) * (1 - v) * c["a1"][1] + u * (1 - v) * c["j1"][1]
          + (1 - u) * v * c["a10"][1] + u * v * c["j10"][1])

    ox, oy = active_offsets_mm(simulation_mode)
    return (target_x + ox + dx,
            target_y + oy + dy)


def get_captured_squares(old_matrix, new_matrix, from_grc, to_grc):
    captured = []
    for r in range(N):
        for c in range(N):
            if (r, c) in (from_grc, to_grc):
                continue
            if old_matrix[r][c] != 0 and new_matrix[r][c] == 0:
                captured.append(game_to_ros_col_row(r, c))
    return captured


def rpy_deg_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float):
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    sr, cr = math.sin(r), math.cos(r)
    sp, cp = math.sin(p), math.cos(p)
    sy, cy = math.sin(y), math.cos(y)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def gripper_pos_to_rad(pos: float) -> float:
    clamped = max(0.0, min(GRIPPER_MAX_POS, float(pos)))
    return ((GRIPPER_MAX_POS - clamped) / GRIPPER_MAX_POS) * GRIPPER_MAX_RAD


def _srv_name(prefix: str, base_name: str) -> str:
    clean_prefix = prefix.strip()
    if not clean_prefix or clean_prefix == "/":
        return base_name
    if not clean_prefix.startswith("/"):
        clean_prefix = "/" + clean_prefix
    clean_prefix = clean_prefix.rstrip("/")
    return f"{clean_prefix}{base_name}"


class RobotError(Exception):
    pass


class RobotController:
    def __init__(self, log=print, simulation_mode: bool = False):
        self.log = log
        self.simulation_mode = bool(simulation_mode)
        self.captured_count = 0
        self._node = None
        self._executor = None
        self._spin_thread = None
        self._arm_plan_cli = None
        self._arm_exec_cli = None
        self._gripper_plan_cli = None
        self._gripper_exec_cli = None
        self._launch_proc = None
        self._launch_mode = None
        self._lock = threading.RLock()
        self._ctx = None
        self._launch_log = None
        self._cal = None
        self._check_state = None
        self._quat = rpy_deg_to_quat(ROLL_DEG, PITCH_DEG, YAW_DEG)

    @property
    def connected(self) -> bool:
        if self._node is None or self._arm_plan_cli is None or self._arm_exec_cli is None:
            return False
        return self._arm_plan_cli.service_is_ready() and self._arm_exec_cli.service_is_ready()

    @property
    def mode_label(self) -> str:
        return "simulatie" if self.simulation_mode else "robotarm"

    @property
    def service_prefix(self) -> str:
        return SIM_SERVICE_PREFIX if self.simulation_mode else ARM_SERVICE_PREFIX

    def set_simulation_mode(self, enabled: bool) -> None:
        self.simulation_mode = bool(enabled)
        self._cal = None
        self._check_state = None

    def _wait_services(self, node, clients: dict, timeout_sec: float) -> list[str]:
        deadline = time.monotonic() + timeout_sec
        missing = list(clients.keys())
        while time.monotonic() < deadline:
            available = {name for name, _ in node.get_service_names_and_types()}
            missing = []
            all_ready = True
            for srv_name, cli in clients.items():
                if srv_name not in available:
                    missing.append(srv_name)
                    all_ready = False
                    continue
                if not cli.service_is_ready():
                    cli.wait_for_service(timeout_sec=0.2)
                if not cli.service_is_ready():
                    missing.append(srv_name)
                    all_ready = False
            if all_ready:
                return []
            time.sleep(0.25)
        return missing

    # ---- stack-beheer (echte driver <-> simulatie) -------------------------
    @property
    def _wanted(self) -> str:
        return "sim" if self.simulation_mode else "real"

    @staticmethod
    def _srv_present(node, names) -> bool:
        available = {n for n, _ in node.get_service_names_and_types()}
        return all(n in available for n in names)

    @staticmethod
    def _stack_kind(node) -> str:
        """'real' als de xArm-driver draait, anders 'sim' (fake/mock hardware)."""
        nodes = {n.lstrip("/") for n in node.get_node_names()}
        if any(d in nodes for d in REAL_DRIVER_NODES):
            return "real"
        if any(t.endswith(STATE_TOPIC_SUFFIXES) for t, _ in node.get_topic_names_and_types()):
            return "real"
        return "sim"

    @staticmethod
    def _domain(mode: str) -> int:
        return SIM_DOMAIN_ID if mode == "sim" else REAL_DOMAIN_ID

    def _launch_cmd(self, mode: str) -> str:
        variant = "fake" if mode == "sim" else "realmove"
        args = ["ros2", "launch", "xarm_planner", f"{XARM_MODEL}_planner_{variant}.launch.py"]
        if mode == "real":
            args.append(f"robot_ip:={ROBOT_IP}")
        args += LAUNCH_GRIPPER_ARGS + LAUNCH_EXTRA_ARGS
        if mode == "sim" and not SIM_SHOW_RVIZ:
            args.append("show_rviz:=false")
        sources = " ".join(f"[ -f {f} ] && source {f};" for f in ROS_SETUP_FILES)
        return f"{sources} exec {' '.join(args)}"

    def _start_launch(self, mode: str) -> None:
        cmd = self._launch_cmd(mode)
        self.log(f"Start MoveIt-stack ({'simulatie' if mode == 'sim' else 'echte robotarm'}): {cmd.split('exec ')[-1]}")
        self._launch_log = f"/tmp/xarm_{mode}_launch.log"
        logf = open(self._launch_log, "w")
        self._launch_proc = subprocess.Popen(
            ["bash", "-c", cmd], start_new_session=True,
            env={**os.environ, "ROS_DOMAIN_ID": str(self._domain(mode))},
            stdout=logf, stderr=subprocess.STDOUT)
        logf.close()
        self._launch_mode = mode

    def _stop_launch(self, node=None, srv_names=()) -> None:
        proc, self._launch_proc, self._launch_mode = self._launch_proc, None, None
        if proc is None or proc.poll() is not None:
            return
        for sig, wait in ((signal.SIGINT, 8.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(timeout=wait)
                break
            except subprocess.TimeoutExpired:
                continue
        # wacht tot de oude services uit de ROS-graph verdwenen zijn
        if node is not None and srv_names:
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline:
                available = {n for n, _ in node.get_service_names_and_types()}
                if not any(n in available for n in srv_names):
                    break
                time.sleep(0.3)

    def _kill_external_stack(self) -> None:
        me = {os.getpid(), os.getppid()}
        def pids():
            out = subprocess.run(["pgrep", "-f", EXTERNAL_STACK_PATTERN],
                                 capture_output=True, text=True).stdout.split()
            return [int(x) for x in out if int(x) not in me]
        if 1 in [int(x) for x in subprocess.run(["pgrep", "-f", EXTERNAL_STACK_PATTERN],
                                                capture_output=True, text=True).stdout.split()]:
            raise RobotError("De stack is het hoofdproces van de container en kan niet vanuit de GUI "
                             "gewisseld worden. Start de container met 'command: sleep infinity'.")
        self.log("Externe MoveIt-stack wordt afgesloten...")
        for sig, wait in ((signal.SIGINT, 8.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
            for pid in pids():
                try:
                    os.kill(pid, sig)
                except (ProcessLookupError, PermissionError):
                    pass
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline and pids():
                time.sleep(0.3)
            if not pids():
                break

    @staticmethod
    def _check_arm_reachable() -> None:
        """Voorkomt dat de driver crasht: eerst testen of de arm via TCP bereikbaar is."""
        bad = []
        for port in ARM_CHECK_PORTS:
            try:
                with socket.create_connection((ROBOT_IP, port), timeout=3.0):
                    pass
            except OSError as err:
                bad.append(f"{port} ({err.strerror or err})")
        if bad:
            raise RobotError(f"Arm niet bereikbaar op {ROBOT_IP}, poort {', '.join(bad)}. "
                             f"Controleer: arm aan, noodstop los, netwerk/IP, firewall.")

    def _driver_crashed(self) -> bool:
        path = self._launch_log
        if not path or not os.path.exists(path):
            return False
        try:
            with open(path, errors="replace") as fh:
                txt = fh.read()
        except OSError:
            return False
        return "process has died" in txt and "ros2_control_node" in txt

    def _log_tail_grip(self) -> str:
        path = self._launch_log
        if not path or not os.path.exists(path):
            return ""
        try:
            with open(path, errors="replace") as fh:
                lines = [l.strip() for l in fh if "gripper" in l.lower() and "rviz2" not in l]
        except OSError:
            return ""
        self.log("Gripper-logregels:\n" + "\n".join(lines[-10:]))
        return f" [log: {path}" + (f" | {lines[-1][:120]}" if lines else "") + "]"

    def _log_tail(self) -> str:
        """Laatste foutregels uit het launchlog, om de oorzaak zichtbaar te maken."""
        path = self._launch_log
        if not path or not os.path.exists(path):
            return ""
        try:
            with open(path, errors="replace") as fh:
                lines = fh.read().splitlines()
        except OSError:
            return ""
        drv = [l.strip() for l in lines
               if any(k in l for k in ("ros2_control_node", "ufactory_driver", "xarm_driver", "controller_manager"))
               and "spawner" not in l]
        keys = ("error", "fail", "timeout", "unable", "cannot", "not connected", "no route", "connect")
        errs = [l.strip() for l in lines if any(k in l.lower() for k in keys) and "rviz2" not in l]
        hits = (drv or errs)[-3:]
        self.log("Launchlog " + path + " (driver/controller-regels):\n" + "\n".join((drv or lines)[-15:]))
        return f" [log: {path}" + (f" | {hits[-1][:120]}" if hits else "") + "]"

    def _wait_real_arm(self, node, timeout_sec: float) -> None:
        """Controleer dat de driver echt met de fysieke arm praat (state-berichten, geen fout)."""
        if RobotMsg is None:
            return
        deadline = time.monotonic() + timeout_sec
        topic = REAL_STATE_TOPIC
        while time.monotonic() < deadline:
            if self._driver_crashed():
                raise RobotError("Arm-driver is gecrasht")
            found = [t for t, _ in node.get_topic_names_and_types() if t.endswith(STATE_TOPIC_SUFFIXES)]
            if found:
                topic = found[0]
                break
            time.sleep(0.3)
        box = {}
        evt = threading.Event()

        def _cb(msg):
            box["msg"] = msg
            evt.set()

        sub = node.create_subscription(RobotMsg, topic, _cb, qos_profile_sensor_data)
        ok = evt.wait(max(1.0, deadline - time.monotonic()))
        node.destroy_subscription(sub)
        if not ok:
            raise RobotError(f"Geen statusdata van de fysieke arm op {topic} - "
                             f"is de arm aan en bereikbaar op {ROBOT_IP}?")
        err = getattr(box["msg"], "err", 0)
        if err:
            raise RobotError(f"Fysieke arm meldt foutcode {err}; wis de fout / zet de arm in ready-modus.")

    def _abort(self, node, executor, msg: str):
        try:
            executor.shutdown()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        self._shutdown_ctx()
        raise RobotError(msg)

    def _shutdown_ctx(self) -> None:
        ctx, self._ctx = self._ctx, None
        if ctx is not None:
            try:
                ctx.try_shutdown()
            except Exception:
                pass

    def connect(self) -> None:
        with self._lock:
            self._connect_locked()

    def _connect_locked(self) -> None:
        if self.connected:
            return
        if self._node is not None or self._executor is not None:
            self.disconnect(stop_launch=False)

        # eigen context per modus: simulatie en echte arm zitten in verschillende ROS-domeinen
        ctx = rclpy.Context()
        try:
            rclpy.init(context=ctx, domain_id=self._domain(self._wanted),
                       signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        except (TypeError, AttributeError):
            rclpy.init(context=ctx, domain_id=self._domain(self._wanted))
        self._ctx = ctx

        node_name = f"xarm_draughts_{self.mode_label}_{os.getpid()}_{int(time.monotonic() * 1000) % 100000}"
        node = rclpy.create_node(node_name, context=ctx)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        prefix = self.service_prefix
        arm_plan_name = _srv_name(prefix, "/xarm_pose_plan")
        arm_exec_name = _srv_name(prefix, "/xarm_exec_plan")
        grip_plan_name = _srv_name(prefix, "/xarm_gripper_joint_plan")
        grip_exec_name = _srv_name(prefix, "/xarm_gripper_exec_plan")
        all_srv = (arm_plan_name, arm_exec_name, grip_plan_name, grip_exec_name)
        arm_srv = (arm_plan_name, arm_exec_name)
        wanted = self._wanted
        wanted_txt = "simulatie" if wanted == "sim" else "echte robotarm"

        time.sleep(1.0)  # even DDS-discovery afwachten

        # 1. Draait er al een stack? Zo ja: hoort die bij de gekozen modus?
        if self._srv_present(node, arm_srv):
            running = self._stack_kind(node)
            if running != wanted:
                if self._launch_proc is not None:
                    self._stop_launch(node, all_srv)
                elif KILL_EXTERNAL_STACK:
                    try:
                        self._kill_external_stack()
                    except RobotError as err:
                        self._abort(node, executor, str(err))
                    deadline = time.monotonic() + 15.0
                    while self._srv_present(node, arm_srv) and time.monotonic() < deadline:
                        time.sleep(0.3)
                    if self._srv_present(node, arm_srv):
                        self._abort(node, executor, "Externe MoveIt-stack kon niet worden afgesloten; sluit hem handmatig.")
                else:
                    other = "simulatie" if running == "sim" else "echte robotarm"
                    hint = (f"Herstart de container met het robot-IP: ROBOT_IP={ROBOT_IP} (of 'planner {ROBOT_IP}')."
                            if wanted == "real" else "Herstart de container zonder ROBOT_IP.")
                    self._abort(node, executor,
                                f"De draaiende MoveIt-stack is '{other}', niet '{wanted_txt}'. {hint}")
            elif self._launch_proc is not None and self._launch_mode != wanted:
                self._stop_launch(node, all_srv)

        # 2. Geen (passende) stack: zelf starten
        if not self._srv_present(node, arm_srv):
            if not AUTO_START_LAUNCH:
                self._abort(node, executor,
                            f"Geen MoveIt-services gevonden voor {wanted_txt}. "
                            f"Start de stack zelf of zet AUTO_START_LAUNCH = True.")
            if wanted == "real":
                try:
                    self._check_arm_reachable()
                except RobotError as err:
                    self._abort(node, executor, str(err))
            self._start_launch(wanted)

        # 3. Wachten tot services er zijn
        timeout = LAUNCH_TIMEOUT_SEC if AUTO_START_LAUNCH else SERVICE_TIMEOUT_SEC
        arm_plan = node.create_client(PlanPose, arm_plan_name)
        arm_exec = node.create_client(PlanExec, arm_exec_name)
        grip_plan = node.create_client(PlanJoint, grip_plan_name)
        grip_exec = node.create_client(PlanExec, grip_exec_name)

        missing_arm = self._wait_services(node, {arm_plan_name: arm_plan, arm_exec_name: arm_exec}, timeout)
        if missing_arm:
            self._stop_launch()
            self._abort(node, executor, f"MoveIt-services ({self.mode_label}) niet gereed: {', '.join(missing_arm)}")

        # 4. Controleer dat het echt de juiste stack is (dit voorkomt 'verbonden' maar alleen RViz)
        if wanted == "real":
            deadline = time.monotonic() + 20.0
            while self._stack_kind(node) != "real" and time.monotonic() < deadline:
                time.sleep(0.5)
            if self._stack_kind(node) != "real":
                self._stop_launch()
                self._abort(node, executor,
                            "MoveIt draait wel, maar de xArm-driver (echte arm) niet. "
                            "Dit is een fake/simulatie-stack; er wordt NIET naar de fysieke arm gestuurd.")
            try:
                self._wait_real_arm(node, REAL_ARM_TIMEOUT_SEC)
            except RobotError as err:
                crashed = self._driver_crashed()
                tail = self._log_tail()
                if crashed:
                    # de arm-driver is gecrasht: stack stoppen zodat 'opnieuw proberen' vers start
                    self._stop_launch()
                    self._abort(node, executor,
                                f"Arm-driver (ros2_control_node) crasht bij het verbinden met {ROBOT_IP}: "
                                f"geen verbinding met de arm.{tail}")
                if not KEEP_STACK_ON_ARM_ERROR:
                    self._stop_launch()
                self._abort(node, executor, f"{err}{tail}")
        else:
            if self._stack_kind(node) == "real":
                self._abort(node, executor,
                            "Er draait een echte xArm-driver; simulatie weigert om de fysieke arm niet aan te sturen. "
                            "Stop eerst de echte stack.")

        missing_grip = self._wait_services(node, {grip_plan_name: grip_plan, grip_exec_name: grip_exec},
                                           20.0 if wanted == "real" else 5.0)
        if missing_grip and wanted == "real" and REQUIRE_GRIPPER_REAL:
            tail = self._log_tail_grip()
            if not KEEP_STACK_ON_ARM_ERROR:
                self._stop_launch()
            self._abort(node, executor,
                        f"Grijperservices ontbreken op de echte arm ({', '.join(missing_grip)}). "
                        f"Controleer LAUNCH_GRIPPER_ARGS (nu {LAUNCH_GRIPPER_ARGS}).{tail}")

        self._node = node
        self._executor = executor
        self._spin_thread = spin_thread
        self._arm_plan_cli = arm_plan
        self._arm_exec_cli = arm_exec
        self._gripper_plan_cli = None if missing_grip else grip_plan
        self._gripper_exec_cli = None if missing_grip else grip_exec

        if missing_grip:
            self.log(f"Grijperservices ({self.mode_label}) niet actief; arm beweegt via MoveIt.")
        else:
            self._set_gripper(GRIPPER_OPEN_POS)

    def disconnect(self, stop_launch: bool = True) -> None:
        with self._lock:
            self._disconnect_locked(stop_launch)

    def _disconnect_locked(self, stop_launch: bool = True) -> None:
        self._check_state = None
        self._cal = None
        self._arm_plan_cli = None
        self._arm_exec_cli = None
        self._gripper_plan_cli = None
        self._gripper_exec_cli = None

        node = self._node
        if stop_launch and self._launch_proc is not None:
            prefix = self.service_prefix
            names = tuple(_srv_name(prefix, n) for n in
                          ("/xarm_pose_plan", "/xarm_exec_plan", "/xarm_gripper_joint_plan", "/xarm_gripper_exec_plan"))
            self._stop_launch(node, names)

        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
            self._executor = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
        self._shutdown_ctx()

    def _call_service(self, client, req, label: str):
        if client is None or not self.connected:
            raise RobotError("MoveIt niet verbonden")
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=2.0):
            raise RobotError(f"MoveIt-service {label} niet gereed")
        fut = client.call_async(req)
        deadline = time.monotonic() + SERVICE_TIMEOUT_SEC
        while not fut.done():
            if time.monotonic() > deadline:
                raise RobotError(f"Timeout bij MoveIt-service {label}")
            time.sleep(0.01)
        res = fut.result()
        if res is None or not res.success:
            raise RobotError(f"MoveIt {label} mislukt")
        return res

    def _set_gripper(self, pos: float) -> bool:
        if not self.connected:
            raise RobotError("MoveIt niet verbonden")
        if self._gripper_plan_cli is None or self._gripper_exec_cli is None:
            if not self.simulation_mode and REQUIRE_GRIPPER_REAL:
                raise RobotError("Grijper niet beschikbaar op de echte arm")
            return True
        try:
            plan_req = PlanJoint.Request()
            plan_req.target = [float(gripper_pos_to_rad(pos))]
            self._call_service(self._gripper_plan_cli, plan_req, "gripper plan")

            exec_req = PlanExec.Request()
            exec_req.wait = True
            self._call_service(self._gripper_exec_cli, exec_req, "gripper exec")
            return True
        except Exception as err:
            if not self.simulation_mode and REQUIRE_GRIPPER_REAL:
                raise RobotError(f"Grijper mislukt: {err}")
            self.log(f"Grijper overgeslagen ({self.mode_label}): {err}")
            return True

    def _move(self, x: float, y: float, z: float) -> bool:
        if not self.connected:
            raise RobotError("MoveIt niet verbonden")
        try:
            pose = Pose()
            pose.position.x = float(x) / 1000.0
            pose.position.y = float(y) / 1000.0
            pose.position.z = float(z) / 1000.0
            pose.orientation.x = self._quat[0]
            pose.orientation.y = self._quat[1]
            pose.orientation.z = self._quat[2]
            pose.orientation.w = self._quat[3]

            plan_req = PlanPose.Request()
            plan_req.target = pose
            self._call_service(self._arm_plan_cli, plan_req, "arm pose plan")

            exec_req = PlanExec.Request()
            exec_req.wait = True
            self._call_service(self._arm_exec_cli, exec_req, "arm exec")
            return True
        except Exception as err:
            self.log(f"MoveIt-beweging ({self.mode_label}) naar ({x:.1f}, {y:.1f}, {z:.1f}) mislukt: {err}")
            return False

    def pick_and_place(self, from_xy, to_xy) -> bool:
        fx, fy = from_xy
        tx, ty = to_xy
        for step in [(fx, fy, Z_TRAVEL_HEIGHT_MM), (fx, fy, Z_PICK_HEIGHT_MM)]:
            if not self._move(*step):
                return False
        if not self._set_gripper(GRIPPER_CLOSE_POS):
            return False
        time.sleep(0.2)
        for step in [(fx, fy, Z_TRAVEL_HEIGHT_MM), (tx, ty, Z_TRAVEL_HEIGHT_MM),
                     (tx, ty, Z_PLACE_HEIGHT_MM)]:
            if not self._move(*step):
                self.log("Let op: het stuk kan nog in de grijper zitten.")
                return False
        if not self._set_gripper(GRIPPER_OPEN_POS):
            return False
        time.sleep(0.2)
        return self._move(tx, ty, Z_TRAVEL_HEIGHT_MM)

    def _next_discard_xy(self):
        n = self.captured_count
        ox, oy = active_offsets_mm(self.simulation_mode)
        return (DISCARD_BASE_X_MM + ox + (n % 10) * DISCARD_STEP_X_MM,
                DISCARD_BASE_Y_MM + oy + (n // 10) * DISCARD_ROW_STEP_Y_MM)

    def execute_board_move(self, from_cr, to_cr, captured_crs) -> bool:
        if not self.connected:
            self.log(f"Geen MoveIt-verbinding ({self.mode_label}): zet alleen op het scherm bijgewerkt.")
            time.sleep(0.4)
            self.captured_count += len(captured_crs)
            return True

        f_xy = square_to_board_coords(*from_cr, simulation_mode=self.simulation_mode)
        t_xy = square_to_board_coords(*to_cr, simulation_mode=self.simulation_mode)
        if not self.pick_and_place(f_xy, t_xy):
            self.log("WAARSCHUWING: stuk niet verzet. Controleer het bord handmatig.")
            return False
        ok = True
        for cap in captured_crs:
            c_xy = square_to_board_coords(*cap, simulation_mode=self.simulation_mode)
            if self.pick_and_place(c_xy, self._next_discard_xy()):
                self.captured_count += 1
            else:
                ok = False
                self.log(f"WAARSCHUWING: geslagen stuk op {format_sq(*cap)} niet weggehaald.")
        return ok

    # ---- Bordpositie checken ----
    def board_check_step(self, step_idx: int) -> dict:
        if not self.connected:
            raise RobotError(f"MoveIt ({self.mode_label}) niet verbonden. Verbind eerst.")

        ox, oy = active_offsets_mm(self.simulation_mode)
        marge_mm = 22.5
        x_voor = BOARD_BASE_X_MM - marge_mm + ox
        x_achter = BOARD_BASE_X_MM + (N - 1) * SQUARE_SIZE_MM + marge_mm + ox
        x_midden = (x_voor + x_achter) / 2.0

        y_links = BOARD_BASE_Y_MM + marge_mm + oy
        y_rechts = BOARD_BASE_Y_MM - (N - 1) * SQUARE_SIZE_MM - marge_mm + oy
        y_midden = (y_links + y_rechts) / 2.0

        zijden = [
            ("Voorzijde (robotkant)", x_voor, y_midden),
            ("Rechterzijde (-Y)", x_midden, y_rechts),
            ("Achterzijde (overkant)", x_achter, y_midden),
            ("Linkerzijde (+Y)", x_midden, y_links),
        ]

        z_wijs = Z_BOARD_CHECK_HEIGHT_MM
        z_hover = max(Z_TRAVEL_HEIGHT_MM, Z_BOARD_CHECK_HEIGHT_MM + 15.0)

        if self._check_state is None:
            self._set_gripper(GRIPPER_CLOSE_POS)
            time.sleep(0.3)
            self._check_state = {"last_pos": None}
        else:
            if self._check_state["last_pos"] is not None:
                px, py, pz_hoog = self._check_state["last_pos"]
                self._move(px, py, pz_hoog)
                self._check_state["last_pos"] = None

        naam, x, y = zijden[step_idx]
        if not self._move(x, y, z_hover):
            raise RobotError(f"Beweging boven {naam} mislukt.")
        if not self._move(x, y, z_wijs):
            raise RobotError(f"Beweging naar {naam} mislukt.")

        self._check_state["last_pos"] = (x, y, z_hover)
        return {
            "index": step_idx,
            "total": len(zijden),
            "name": naam,
            "x": x,
            "y": y,
            "z": z_wijs,
        }

    def board_check_finish(self) -> None:
        if self._check_state is None:
            return
        ctx = self._check_state
        self._check_state = None
        if ctx["last_pos"] is not None and self.connected:
            px, py, pz_hoog = ctx["last_pos"]
            self._move(px, py, pz_hoog)
        if self.connected:
            self._set_gripper(GRIPPER_OPEN_POS)

    # ---- Kalibratie ----
    def calibrate_goto(self, col: int, row: int):
        if not self.connected:
            raise RobotError(f"MoveIt ({self.mode_label}) niet verbonden.")
        bx, by = square_to_board_coords(col, row, simulation_mode=self.simulation_mode)
        self._cal = {"base": (bx, by), "off": [0.0, 0.0]}
        if not (self._move(bx, by, Z_TRAVEL_HEIGHT_MM) and self._move(bx, by, Z_PICK_HEIGHT_MM)):
            raise RobotError("Beweging naar het vak mislukt")
        return 0.0, 0.0

    def calibrate_nudge(self, dx: float, dy: float):
        if not self.connected or not self._cal:
            raise RobotError("Bijsturen mislukt")
        c = self._cal
        c["off"][0] += dx
        c["off"][1] += dy
        bx, by = c["base"]
        if not self._move(bx + c["off"][0], by + c["off"][1], Z_PICK_HEIGHT_MM):
            raise RobotError("Bijsturen mislukt")
        return tuple(c["off"])

    def calibrate_finish(self):
        c = self._cal
        self._cal = None
        if c and self.connected:
            bx, by = c["base"]
            self._move(bx + c["off"][0], by + c["off"][1], Z_TRAVEL_HEIGHT_MM)
            return tuple(c["off"])
        return 0.0, 0.0


# ======================================================================
# 3. SPELSESSIE
# ======================================================================

class GameSession(QObject):
    board_changed = Signal()
    status = Signal(str)
    busy_changed = Signal(bool)
    game_over = Signal(int)
    stopped = Signal()

    def __init__(self, mode, difficulty, robot):
        super().__init__()
        self.mode = mode
        self.difficulty = difficulty
        self.robot = robot
        self.robot.log = self.status.emit

        self.bord = Board(size=10)
        self.game = CheckerGame(self.bord)
        self.agent = Agent(depth=difficulty.depth) if (mode.ai_sides and difficulty) else None

        # Speler 1 (-1) is altijd wit en begint
        self.turn = -1
        self.busy = False
        self.over = False
        self.winner = 0
        self.last_move = None
        self.captured = {1: 0, -1: 0}
        self._stop = False
        self.snapshot = [r[:] for r in self.bord.matrix]

    def side_label(self, side: int) -> str:
        # side == -1: Speler 1 (wit), side == 1: Speler 2 (zwart)
        if side < 0:
            return f"{self.mode.names[0]} (wit)"
        return f"{self.mode.names[1]} (zwart)"

    def side_at(self, col: int, row: int) -> int:
        v = self.snapshot[ros_to_game_rc(col, row)[0]][ros_to_game_rc(col, row)[1]]
        return (v > 0) - (v < 0)

    def counts(self):
        flat = [v for r in self.snapshot for v in r]
        return sum(1 for v in flat if v > 0), sum(1 for v in flat if v < 0)

    def is_human_turn(self) -> bool:
        return not self.busy and not self.over and self.turn not in self.mode.ai_sides

    def legal_destinations(self, col: int, row: int):
        frm = self.game.row_col_to_pos(*ros_to_game_rc(col, row))
        if frm is None:
            return []
        out = []
        for mv in self.game.rules_engine.legal_moves():
            if mv.steps_move[0] == frm:
                out.append(game_to_ros_col_row(*self.game.pos_to_row_col(mv.steps_move[-1])))
        return out

    def start(self):
        self.board_changed.emit()
        self.busy_changed.emit(False)
        if self.turn in self.mode.ai_sides:
            self._launch()
        else:
            self.status.emit(f"{self.side_label(self.turn)} is aan zet.")

    def request_stop(self):
        self._stop = True
        if not self.busy:
            self.stopped.emit()

    def try_move(self, from_cr, to_cr) -> bool:
        if not self.is_human_turn():
            return False
        fg, tg = ros_to_game_rc(*from_cr), ros_to_game_rc(*to_cr)
        old = [r[:] for r in self.bord.matrix]
        if not self.game.execute_move(fg, tg):
            self.status.emit("Ongeldige zet volgens de damregels (slaan is verplicht).")
            return False
        captured = self._record(self.turn, from_cr, to_cr, fg, tg, old)
        self._launch(lambda: self.robot.execute_board_move(from_cr, to_cr, captured))
        return True

    def _record(self, mover, from_cr, to_cr, fg, tg, old):
        captured = get_captured_squares(old, self.bord.matrix, fg, tg)
        self.snapshot = [r[:] for r in self.bord.matrix]
        self.last_move = (from_cr, to_cr)
        self.captured[mover] += len(captured)
        self.turn = -mover
        extra = f" (slaat {len(captured)})" if captured else ""
        self.status.emit(f"{self.side_label(mover)}: {format_sq(*from_cr)} → {format_sq(*to_cr)}{extra}")
        self.board_changed.emit()
        return captured

    def _set_busy(self, value: bool):
        self.busy = value
        self.busy_changed.emit(value)

    def _launch(self, job=None):
        self._set_busy(True)
        threading.Thread(target=self._run, args=(job,), daemon=True).start()

    def _run(self, job):
        try:
            if job:
                job()
            self._continue()
        except Exception as err:
            self.status.emit(f"Fout: {err}")
        finally:
            self._set_busy(False)
            if self._stop:
                self.stopped.emit()

    def _continue(self):
        while not self._stop:
            if self.game.is_game_over():
                self._finish()
                return
            if self.turn not in self.mode.ai_sides:
                self.status.emit(f"{self.side_label(self.turn)} is aan zet.")
                return

            side = self.turn
            self.status.emit(f"{self.side_label(side)} denkt na...")
            time.sleep(PAUSE_AFTER_MOVE_SEC)
            zet = self.agent.get_best_move(self.game, maximizing=(side == -1))
            if zet is None:
                self._finish(winner=-side)
                return
            fg, tg = zet
            old = [r[:] for r in self.bord.matrix]
            if not self.game.execute_move(fg, tg):
                self.status.emit("AI gaf een ongeldige zet; partij gestopt.")
                return
            from_cr, to_cr = game_to_ros_col_row(*fg), game_to_ros_col_row(*tg)
            captured = self._record(side, from_cr, to_cr, fg, tg, old)
            self.robot.execute_board_move(from_cr, to_cr, captured)

    def _finish(self, winner=None):
        self.winner = self.game.get_winner() if winner is None else winner
        self.over = True
        self.game_over.emit(self.winner)


# ======================================================================
# 4. OPSTARTEN
# ======================================================================

def run():
    from gui import MainWindow, THEME, build_stylesheet

    app = QApplication(sys.argv)
    app.setStyleSheet(build_stylesheet(THEME))
    win = MainWindow()
    win.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    tick = QTimer()
    tick.start(200)
    tick.timeout.connect(lambda: None)
    sys.exit(app.exec())


if __name__ == "__main__":
    run()
