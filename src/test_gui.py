#!/usr/bin/env python3
"""Hoofdbestand voor Dammen 10x10 op de xArm: instellingen, robotbesturing en spelsessie."""

import math
import os
import signal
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


# ======================================================================
# 1. INSTELLINGEN (exact volgens ros_draught.py)
# ======================================================================

# ============================ AUTEURS & COPYRIGHT ============================
AUTEURS = "Senne Herman, Keano Ruelle, Brighten Delbaere, Jan-Lennert Sels"
COPYRIGHT_JAAR = "2026"
COPYRIGHT_HOUDER = "Hogeschool VIVES"
LICENSE_INFO = "Alle rechten voorbehouden"

# ============================ ROBOT ============================
ROBOT_IP = "192.168.1.237"
AUTO_CONNECT = True

BOARD_DIM_MM = 450.0                  # Bord is 45 x 45 cm
BOARD_SQUARES_PER_SIDE = 10
N = BOARD_SQUARES_PER_SIDE
FILES = "abcdefghijklmnopqrstuvwxyz"[:N]
SQUARE_SIZE_MM = BOARD_DIM_MM / N     # 45.0 mm per veld

BASE_TO_BOARD_EDGE_X_MM = 175.0       # 17.5 cm vanaf de robotbasis
BOARD_BASE_X_MM = 0.0
BOARD_BASE_Y_MM = 0.0

GLOBAL_OFFSET_X_MM = 0.0
GLOBAL_OFFSET_Y_MM = 0.0
CORNER_OFFSETS_MM = {
    "a1":  (0.0, 0.0),   # col 0, rij 0
    "j1":  (0.0, 0.0),   # col 9, rij 0
    "a10": (0.0, 0.0),   # col 0, rij 9
    "j10": (0.0, 0.0),   # col 9, rij 9
}

# Exacte Z-hoogtes & grijperwaarde uit ros_draught.py
Z_TRAVEL_HEIGHT_MM = 125.0            # Vaste verplaatsingshoogte (125 mm)
Z_PICK_HEIGHT_MM = 98.0               # Zakt van 125 naar 98 mm om te grijpen
Z_PLACE_HEIGHT_MM = 110.0             # Zakt naar 110 mm zodat stuk in slot valt

GRIPPER_CLOSE_POS = 28.5
GRIPPER_OPEN_POS = 800
GRIPPER_SPEED = 3000

DISCARD_BASE_X_MM = 45.0
DISCARD_BASE_Y_MM = -480.0
DISCARD_STEP_X_MM = 35.0
DISCARD_ROW_STEP_Y_MM = -35.0

PAUSE_AFTER_MOVE_SEC = 1.0

ROLL_DEG = 180.0
PITCH_DEG = 0.0
YAW_DEG = 0.0

SPEED_VAL = 40.0
ACC_VAL = 300.0

RANK_DIR_X = 1
FILE_DIR_Y = -1

ROS_ENABLED = True
JOINT_STATE_TOPIC = "/joint_states"
JOINT_STATE_RATE_HZ = 30.0
JOINT_NAME_PREFIX = ""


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
         ai_sides=(-1,), needs_difficulty=True, names=("Jij", "AI")),
    Mode("pvp", "Speler vs Speler",
         "Twee spelers spelen om de beurt op het scherm; de arm verzet de stukken.",
         ai_sides=(), needs_difficulty=False, names=("Speler 1", "Speler 2")),
    Mode("aivai", "AI vs AI",
         "Demonstratie: twee computers spelen tegen elkaar op het fysieke bord.",
         ai_sides=(1, -1), needs_difficulty=True, names=("AI 1", "AI 2")),
]

DIFFICULTIES = [
    Difficulty("Makkelijk", "Kijkt 2 zetten vooruit. Goed om te oefenen.", 2),
    Difficulty("Gemiddeld", "Kijkt 3 zetten vooruit. Een eerlijke tegenstander.", 3),
    Difficulty("Moeilijk", "Kijkt 4 zetten vooruit. Denkt langer na per zet.", 4),
]


# ======================================================================
# 2. ROBOT & COÖRDINATEN
# ======================================================================

try:
    import rclpy
    from sensor_msgs.msg import JointState
    ROS_VERSION = 2
except ImportError:
    try:
        import rospy
        from sensor_msgs.msg import JointState
        ROS_VERSION = 1
    except ImportError:
        ROS_VERSION = 0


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


def square_to_board_coords(col: int, row: int) -> tuple[float, float]:
    """Veldcoördinaten + globale offset + bilineair geïnterpoleerde hoekcorrectie."""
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

    return (target_x + GLOBAL_OFFSET_X_MM + dx,
            target_y + GLOBAL_OFFSET_Y_MM + dy)


def get_captured_squares(old_matrix, new_matrix, from_grc, to_grc):
    captured = []
    for r in range(N):
        for c in range(N):
            if (r, c) in (from_grc, to_grc):
                continue
            if old_matrix[r][c] != 0 and new_matrix[r][c] == 0:
                captured.append(game_to_ros_col_row(r, c))
    return captured


class RosJointPublisher:
    """Publiceert de echte jointhoeken (arm.angles, graden) als sensor_msgs/JointState."""

    def __init__(self, xarm):
        self.xarm = xarm
        self.n_joints = int(xarm.axis)
        self.names = [f"{JOINT_NAME_PREFIX}joint{i}" for i in range(1, self.n_joints + 1)]
        self._stop = threading.Event()
        self._thread = None
        self._node = None
        self._pub = None

    def start(self) -> bool:
        if ROS_VERSION == 0:
            print("ROS: rclpy/rospy niet gevonden. Doorgaan zonder ROS-visualisatie.")
            return False
        try:
            if ROS_VERSION == 2:
                if not rclpy.ok():
                    try:
                        rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
                    except (TypeError, AttributeError):
                        rclpy.init()
                self._node = rclpy.create_node("xarm_joint_state_publisher")
                self._pub = self._node.create_publisher(JointState, JOINT_STATE_TOPIC, 10)
            else:
                rospy.init_node("xarm_joint_state_publisher", anonymous=True,
                                disable_signals=True)
                self._pub = rospy.Publisher(JOINT_STATE_TOPIC, JointState, queue_size=10)
        except Exception as err:
            print(f"ROS: starten mislukt ({err}). Doorgaan zonder ROS-visualisatie.")
            return False
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        print(f"ROS {ROS_VERSION}: jointhoeken worden gepubliceerd op {JOINT_STATE_TOPIC}")
        return True

    def _loop(self) -> None:
        period = 1.0 / JOINT_STATE_RATE_HZ
        while not self._stop.is_set():
            try:
                angles_deg = self.xarm.angles
                if angles_deg and len(angles_deg) >= self.n_joints:
                    msg = JointState()
                    if ROS_VERSION == 2:
                        msg.header.stamp = self._node.get_clock().now().to_msg()
                    else:
                        msg.header.stamp = rospy.Time.now()
                    msg.name = self.names
                    msg.position = [math.radians(a) for a in angles_deg[:self.n_joints]]
                    self._pub.publish(msg)
            except Exception:
                pass
            time.sleep(period)

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if ROS_VERSION == 2 and self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None


class RobotError(Exception):
    pass


class RobotController:
    def __init__(self, log=print):
        self.arm = None
        self.log = log
        self.captured_count = 0
        self._ros = None
        self._cal = None
        self._check_state = None

    @property
    def connected(self) -> bool:
        return self.arm is not None

    def connect(self) -> None:
        try:
            from xarm.wrapper import XArmAPI
        except ImportError as err:
            raise RobotError("xArm-SDK niet geïnstalleerd (pip install xarm-python-sdk)") from err

        arm = XArmAPI(ROBOT_IP)
        time.sleep(1.0)
        if not arm.connected:
            raise RobotError(f"Geen verbinding met {ROBOT_IP}. Controleer kabel en IP.")
        self.arm = arm
        try:
            self._check("clean_warn", arm.clean_warn())
            self._check("clean_error", arm.clean_error())
            self._check("motion_enable", arm.motion_enable(enable=True))
            self._check("set_mode", arm.set_mode(0))
            self._check("set_state", arm.set_state(0))
            time.sleep(1.0)
            arm.set_gripper_mode(0)
            arm.set_gripper_enable(True)
            arm.set_gripper_speed(GRIPPER_SPEED)
            arm.set_gripper_position(GRIPPER_OPEN_POS, wait=True)
        except Exception:
            self.disconnect()
            raise
        if ROS_ENABLED and self._ros is None:
            self._ros = RosJointPublisher(arm)
            if not self._ros.start():
                self._ros = None

    def disconnect(self) -> None:
        self.board_check_finish()
        if self._ros is not None:
            self._ros.stop()
            self._ros = None
        if self.arm is not None:
            try:
                self.arm.disconnect()
            except Exception:
                pass
            self.arm = None

    def _check(self, name: str, code: int) -> None:
        if code != 0:
            raise RobotError(f"{name} mislukt (code {code}, fout {self.arm.error_code}, "
                             f"waarschuwing {self.arm.warn_code})")

    def _recover(self) -> None:
        a = self.arm
        a.clean_warn()
        a.clean_error()
        a.motion_enable(enable=True)
        a.set_mode(0)
        a.set_state(0)
        time.sleep(0.5)

    def _move(self, x: float, y: float, z: float) -> bool:
        a = self.arm
        if a is None:
            raise RobotError("Robot niet verbonden")
        if a.error_code != 0 or a.state in (4, 5):
            self.log("Arm in foutstatus, herstellen...")
            self._recover()
        code = a.set_position(x=x, y=y, z=z, roll=ROLL_DEG, pitch=PITCH_DEG,
                              yaw=YAW_DEG, speed=SPEED_VAL, mvacc=ACC_VAL, wait=True)
        if code == 0 and a.error_code == 0:
            return True
        self.log(f"Beweging mislukt (code {code}, fout {a.error_code}).")
        self._recover()
        return False

    def pick_and_place(self, from_xy, to_xy) -> bool:
        fx, fy = from_xy
        tx, ty = to_xy
        for step in [(fx, fy, Z_TRAVEL_HEIGHT_MM), (fx, fy, Z_PICK_HEIGHT_MM)]:
            if not self._move(*step):
                return False
        self.arm.set_gripper_position(GRIPPER_CLOSE_POS, wait=True)
        time.sleep(0.2)
        for step in [(fx, fy, Z_TRAVEL_HEIGHT_MM), (tx, ty, Z_TRAVEL_HEIGHT_MM),
                     (tx, ty, Z_PLACE_HEIGHT_MM)]:
            if not self._move(*step):
                self.log("Let op: het stuk kan nog in de grijper zitten.")
                return False
        self.arm.set_gripper_position(GRIPPER_OPEN_POS, wait=True)
        time.sleep(0.2)
        return self._move(tx, ty, Z_TRAVEL_HEIGHT_MM)

    def _next_discard_xy(self):
        n = self.captured_count
        return (DISCARD_BASE_X_MM + (n % 10) * DISCARD_STEP_X_MM,
                DISCARD_BASE_Y_MM + (n // 10) * DISCARD_ROW_STEP_Y_MM)

    def execute_board_move(self, from_cr, to_cr, captured_crs) -> bool:
        if not self.connected:
            time.sleep(0.4)
            self.captured_count += len(captured_crs)
            return True

        if not self.pick_and_place(square_to_board_coords(*from_cr), square_to_board_coords(*to_cr)):
            self.log("WAARSCHUWING: stuk niet verzet. Controleer het bord handmatig.")
            return False
        ok = True
        for cap in captured_crs:
            if self.pick_and_place(square_to_board_coords(*cap), self._next_discard_xy()):
                self.captured_count += 1
            else:
                ok = False
                self.log(f"WAARSCHUWING: geslagen stuk op {format_sq(*cap)} niet weggehaald.")
        return ok

    # ---- Bordpositie checken (uitgelijnd op BOARD_BASE_X_MM / BOARD_BASE_Y_MM) ----
    def board_check_step(self, step_idx: int) -> dict:
        if not self.connected:
            raise RobotError("Robot niet verbonden. Verbind eerst met de robot.")

        marge_mm = 22.5
        x_voor = BOARD_BASE_X_MM - marge_mm + GLOBAL_OFFSET_X_MM
        x_achter = BOARD_BASE_X_MM + (N - 1) * SQUARE_SIZE_MM + marge_mm + GLOBAL_OFFSET_X_MM
        x_midden = (x_voor + x_achter) / 2.0

        y_links = BOARD_BASE_Y_MM + marge_mm + GLOBAL_OFFSET_Y_MM
        y_rechts = BOARD_BASE_Y_MM - (N - 1) * SQUARE_SIZE_MM - marge_mm + GLOBAL_OFFSET_Y_MM
        y_midden = (y_links + y_rechts) / 2.0

        zijden = [
            ("Voorzijde (robotkant)", x_voor, y_midden),
            ("Rechterzijde (-Y)", x_midden, y_rechts),
            ("Achterzijde (overkant)", x_achter, y_midden),
            ("Linkerzijde (+Y)", x_midden, y_links),
        ]

        z_wijs = Z_PICK_HEIGHT_MM
        z_hover = Z_TRAVEL_HEIGHT_MM

        if self._check_state is None:
            self.arm.set_gripper_position(GRIPPER_CLOSE_POS, wait=True)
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
        if ctx["last_pos"] is not None:
            px, py, pz_hoog = ctx["last_pos"]
            self._move(px, py, pz_hoog)
        if self.arm is not None:
            self.arm.set_gripper_position(GRIPPER_OPEN_POS, wait=True)

    # ---- Kalibratie ----
    def calibrate_goto(self, col: int, row: int):
        bx, by = square_to_board_coords(col, row)
        self._cal = {"base": (bx, by), "off": [0.0, 0.0]}
        if not (self._move(bx, by, Z_TRAVEL_HEIGHT_MM) and self._move(bx, by, Z_PICK_HEIGHT_MM)):
            raise RobotError("Beweging naar het vak mislukt")
        return 0.0, 0.0

    def calibrate_nudge(self, dx: float, dy: float):
        c = self._cal
        c["off"][0] += dx
        c["off"][1] += dy
        bx, by = c["base"]
        if not self._move(bx + c["off"][0], by + c["off"][1], Z_PICK_HEIGHT_MM):
            raise RobotError("Bijsturen mislukt")
        return tuple(c["off"])

    def calibrate_finish(self):
        c = self._cal
        if c:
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

        self.turn = 1
        self.busy = False
        self.over = False
        self.winner = 0
        self.last_move = None
        self.captured = {1: 0, -1: 0}
        self._stop = False
        self.snapshot = [r[:] for r in self.bord.matrix]

    def side_label(self, side: int) -> str:
        name = self.mode.names[0] if side > 0 else self.mode.names[1]
        return f"{name} ({'zwart' if side > 0 else 'wit'})"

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