#!/usr/bin/env python3
"""10x10 Dammen in ROS 2 ZONDER fysieke arm, met live ROS-visualisatie.

- Terminal-invoer met officiële 10x10 damregels (CheckerGame & Agent)
- Pick-and-place op Z=125 -> 100 (grijper 42) -> 125 -> 112 (loslaten) -> 125
- Geslagen stukken (door speler of AI, ook meerslag) worden automatisch opgepakt
  en netjes naast het bord gelegd voordat het aanvallende stuk verplaatst wordt.
"""

import math
import re
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster

try:
    from xarm_msgs.srv import MoveCartesian, GripperMove
    HAS_XARM_MSGS = True
except ImportError:
    HAS_XARM_MSGS = False

try:
    from moveit_msgs.srv import GetPositionIK
    HAS_MOVEIT_IK = True
except ImportError:
    HAS_MOVEIT_IK = False

from board import Board
from game import CheckerGame
from agent import Agent

# ================= CONFIGURATIE (uit ros_move.py) =================
BOARD_DIM_MM = 450.0                  # Bord is 45 x 45 cm
BOARD_SQUARES_PER_SIDE = 10
SQUARE_SIZE_MM = BOARD_DIM_MM / BOARD_SQUARES_PER_SIDE  # 45.0 mm per veld

BASE_TO_BOARD_EDGE_X_MM = 175.0       # 17.5 cm vanaf de robotbasis
BOARD_BASE_X_MM = 0.0
BOARD_BASE_Y_MM = 0.0

# Exacte Z-hoogtes & grijperwaarde
Z_TRAVEL_HEIGHT_MM = 125.0            # Vaste verplaatsingshoogte (125 mm)
Z_PICK_HEIGHT_MM = 100.0              # Zakt van 125 naar 100 mm om te grijpen
Z_PLACE_HEIGHT_MM = 112.0             # Zakt naar 110-115 mm zodat stuk in slot valt

GRIPPER_CLOSE_POS = 42.0
GRIPPER_OPEN_POS = 800.0

# Aflegzone naast het bord voor geslagen stukken (links naast kolom a, buiten speelveld)
DISCARD_BASE_X_MM = 45.0
DISCARD_BASE_Y_MM = 75.0
DISCARD_STEP_X_MM = 35.0

PAUSE_AFTER_PLAYER_MOVE_SEC = 1.5

ROLL_DEG = 180.0
PITCH_DEG = 0.0
YAW_DEG = 0.0

SPEED_VAL = 40.0
ACC_VAL = 300.0

RANK_DIR_X = 1
FILE_DIR_Y = -1
ONLY_DARK_SQUARES = True

BASE_FRAME = "link_base"
JOINT_STATE_TOPIC = "/joint_states"
POSE_TOPIC = "/dam_tcp_pose"
PUBLISH_RATE_HZ = 30.0
JOINT_NAME_PREFIX = ""
# =================================================================

FILES = "abcdefghijklmnopqrstuvwxyz"[:BOARD_SQUARES_PER_SIDE]
captured_pieces_count = 0


def parse_square(text: str) -> tuple[int, int]:
    """'e5' -> (kolom-index 4, rij-index 4)."""
    m = re.fullmatch(r"([a-z])\s*(\d{1,2})", text.strip().lower())
    msg = (f"Ongeldig vak. Gebruik een letter a-{FILES[-1]} en een cijfer 1-{BOARD_SQUARES_PER_SIDE}, "
           f"bijvoorbeeld e5.")
    if not m:
        raise ValueError(msg)
    letter, rank = m.group(1), int(m.group(2))
    if letter not in FILES or not 1 <= rank <= BOARD_SQUARES_PER_SIDE:
        raise ValueError(msg)
    return FILES.index(letter), rank - 1


def is_playable(col: int, row: int) -> bool:
    """Donker (speelbaar) veld: a1 (col=0, row=0) is donker, net als in ros_move.py."""
    return (col + row) % 2 == 0


def ros_to_game_rc(col: int, row: int) -> tuple[int, int]:
    """Spiegelt kolom zodat a1 donker is en alle diagonalen 100% kloppen."""
    return row, (BOARD_SQUARES_PER_SIDE - 1) - col


def game_to_ros_col_row(r: int, c: int) -> tuple[int, int]:
    """Spiegelt game.py (r, c) terug naar (col, row) op het bord."""
    return (BOARD_SQUARES_PER_SIDE - 1) - c, r


def draughts_number(col: int, row: int) -> int:
    gr, gc = ros_to_game_rc(col, row)
    return ((gr * BOARD_SQUARES_PER_SIDE + gc) // 2) + 1


def square_to_board_coords(col: int, row: int) -> tuple[float, float]:
    target_x = BOARD_BASE_X_MM + RANK_DIR_X * row * SQUARE_SIZE_MM
    target_y = BOARD_BASE_Y_MM + FILE_DIR_Y * col * SQUARE_SIZE_MM
    return target_x, target_y


def format_sq(col: int, row: int) -> str:
    return f"{FILES[col]}{row + 1} (nr {draughts_number(col, row)})"


def print_board(matrix: list[list[int]]) -> None:
    symbols = {0: ".", 1: "w", 2: "W", -1: "z", -2: "Z"}
    print("\n     " + " ".join(FILES))
    print("   +" + "-" * 21 + "+")
    for row in range(9, -1, -1):
        cells = []
        for col in range(10):
            if not is_playable(col, row):
                cells.append(" ")
            else:
                gr, gc = ros_to_game_rc(col, row)
                cells.append(symbols[matrix[gr][gc]])
        print(f"{row + 1:2d} | {' '.join(cells)} | {row + 1}")
    print("   +" + "-" * 21 + "+")
    print("     " + " ".join(FILES))
    print("  (w/W = Wit/Speler, z/Z = Zwart/AI)\n")


def rpy_deg_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class UrdfCartesianSolver:
    def __init__(self, node: Node):
        self.joint_names: list[str] = []
        self.model_dof = 7
        self._load_from_robot_state_publisher(node)

    def _load_from_robot_state_publisher(self, node: Node) -> None:
        client = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
        if not client.wait_for_service(timeout_sec=1.5):
            self.joint_names = [f"{JOINT_NAME_PREFIX}joint{i}" for i in range(1, 8)]
            return

        req = GetParameters.Request()
        req.names = ["robot_description"]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        res = future.result()
        if not res or not res.values or not res.values[0].string_value:
            self.joint_names = [f"{JOINT_NAME_PREFIX}joint{i}" for i in range(1, 8)]
            return

        try:
            root = ET.fromstring(res.values[0].string_value)
            arm_joints = [
                j.attrib.get("name", "")
                for j in root.findall("joint")
                if j.attrib.get("type", "") == "revolute" and re.search(r"joint[1-7]$", j.attrib.get("name", ""))
            ]
            if arm_joints:
                self.joint_names = arm_joints
                self.model_dof = len(arm_joints)
            else:
                self.joint_names = [f"{JOINT_NAME_PREFIX}joint{i}" for i in range(1, 8)]
        except Exception:
            self.joint_names = [f"{JOINT_NAME_PREFIX}joint{i}" for i in range(1, 8)]

    def solve_xyz_down(self, x_mm: float, y_mm: float, z_mm: float) -> list[float]:
        bx = x_mm + BASE_TO_BOARD_EDGE_X_MM if BOARD_BASE_X_MM == 0.0 else x_mm
        by = y_mm
        bz = z_mm

        j1 = math.atan2(by, bx)
        r = math.hypot(bx, by)

        if self.model_dof == 6:
            base_z, l1, l2, tool_z = 267.0, 289.48866, 342.5, 172.0
        else:
            base_z, l1, l2, tool_z = 267.0, 293.0, 342.5, 172.0

        zw = (bz + tool_z) - base_z
        d = max(60.0, min(l1 + l2 - 2.0, math.hypot(r, zw)))

        cos_e = max(-1.0, min(1.0, (l1**2 + l2**2 - d**2) / (2.0 * l1 * l2)))
        elbow = math.pi - math.acos(cos_e)

        alpha = math.atan2(zw, r)
        cos_b = max(-1.0, min(1.0, (l1**2 + d**2 - l2**2) / (2.0 * l1 * d)))
        beta = math.acos(cos_b)

        shoulder = (math.pi / 2.0) - (alpha + beta)
        elbow_signed = -elbow
        wrist_pitch = math.pi - shoulder - elbow_signed

        if self.model_dof == 6:
            return [j1, shoulder, elbow_signed, 0.0, wrist_pitch, 0.0]
        return [j1, shoulder, 0.0, elbow_signed, 0.0, wrist_pitch, 0.0]


class RosCartesianController(Node):
    def __init__(self):
        super().__init__("xarm_draughts_cartesian_node")
        self.pose_pub = self.create_publisher(PoseStamped, POSE_TOPIC, 10)
        self.joint_pub = self.create_publisher(JointState, JOINT_STATE_TOPIC, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.urdf_solver = UrdfCartesianSolver(self)

        self.curr_x = BOARD_BASE_X_MM
        self.curr_y = BOARD_BASE_Y_MM
        self.curr_z = Z_TRAVEL_HEIGHT_MM
        self.quat = rpy_deg_to_quat(ROLL_DEG, PITCH_DEG, YAW_DEG)
        self.current_joints = self.urdf_solver.solve_xyz_down(self.curr_x, self.curr_y, self.curr_z)

        self.set_pos_client = None
        self.gripper_client = None
        if HAS_XARM_MSGS:
            self.set_pos_client = self.create_client(MoveCartesian, "/xarm/set_position")
            self.gripper_client = self.create_client(GripperMove, "/xarm/set_gripper_position")

        self.ik_client = None
        if HAS_MOVEIT_IK:
            self.ik_client = self.create_client(GetPositionIK, "/compute_ik")

        self.use_xarm_srv = bool(self.set_pos_client and self.set_pos_client.wait_for_service(timeout_sec=0.8))
        self.use_moveit_ik = bool(self.ik_client and self.ik_client.wait_for_service(timeout_sec=0.8))

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._publish_loop, daemon=True)
        self._thread.start()

    def _query_moveit_ik(self, x_mm: float, y_mm: float, z_mm: float) -> list[float] | None:
        if not self.use_moveit_ik:
            return None
        req = GetPositionIK.Request()
        req.ik_request.group_name = f"xarm{self.urdf_solver.model_dof}"
        req.ik_request.pose_stamped.header.frame_id = BASE_FRAME
        req.ik_request.pose_stamped.pose.position.x = (x_mm + BASE_TO_BOARD_EDGE_X_MM) / 1000.0
        req.ik_request.pose_stamped.pose.position.y = y_mm / 1000.0
        req.ik_request.pose_stamped.pose.position.z = z_mm / 1000.0
        qx, qy, qz, qw = self.quat
        req.ik_request.pose_stamped.pose.orientation.x = qx
        req.ik_request.pose_stamped.pose.orientation.y = qy
        req.ik_request.pose_stamped.pose.orientation.z = qz
        req.ik_request.pose_stamped.pose.orientation.w = qw
        future = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
        res = future.result()
        if res and res.error_code.val == 1 and res.solution.joint_state.position:
            return list(res.solution.joint_state.position[:self.urdf_solver.model_dof])
        return None

    def _publish_loop(self) -> None:
        period = 1.0 / PUBLISH_RATE_HZ
        qx, qy, qz, qw = self.quat
        while not self._stop.is_set():
            now = self.get_clock().now().to_msg()
            with self._lock:
                cx, cy, cz = self.curr_x, self.curr_y, self.curr_z
                joints = list(self.current_joints)

            if not self.use_xarm_srv and joints:
                js = JointState()
                js.header.stamp = now
                js.name = self.urdf_solver.joint_names
                js.position = joints
                self.joint_pub.publish(js)

            pose_msg = PoseStamped()
            pose_msg.header.stamp = now
            pose_msg.header.frame_id = BASE_FRAME
            pose_msg.pose.position.x = cx / 1000.0
            pose_msg.pose.position.y = cy / 1000.0
            pose_msg.pose.position.z = cz / 1000.0
            pose_msg.pose.orientation.x = qx
            pose_msg.pose.orientation.y = qy
            pose_msg.pose.orientation.z = qz
            pose_msg.pose.orientation.w = qw
            self.pose_pub.publish(pose_msg)

            tf_msg = TransformStamped()
            tf_msg.header.stamp = now
            tf_msg.header.frame_id = BASE_FRAME
            tf_msg.child_frame_id = "dam_tcp_target"
            tf_msg.transform.translation.x = cx / 1000.0
            tf_msg.transform.translation.y = cy / 1000.0
            tf_msg.transform.translation.z = cz / 1000.0
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

            time.sleep(period)

    def move_to_coords(self, target_x: float, target_y: float, target_z: float) -> None:
        print(f"Beweeg -> X: {target_x:.1f} mm, Y: {target_y:.1f} mm, Z: {target_z:.1f} mm")

        if self.use_xarm_srv:
            req = MoveCartesian.Request()
            req.pose = [
                float(target_x),
                float(target_y),
                float(target_z),
                math.radians(ROLL_DEG),
                math.radians(PITCH_DEG),
                math.radians(YAW_DEG),
            ]
            req.speed = float(SPEED_VAL)
            req.acc = float(ACC_VAL)
            req.mvtime = 0.0
            future = self.set_pos_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            with self._lock:
                self.curr_x, self.curr_y, self.curr_z = target_x, target_y, target_z
            return

        dist = math.sqrt(
            (target_x - self.curr_x) ** 2 +
            (target_y - self.curr_y) ** 2 +
            (target_z - self.curr_z) ** 2
        )
        if dist < 0.1:
            return

        t_acc = SPEED_VAL / ACC_VAL
        duration = max(0.3, (dist / SPEED_VAL) + t_acc)
        steps = max(10, int(duration * PUBLISH_RATE_HZ))

        sx, sy, sz = self.curr_x, self.curr_y, self.curr_z
        for i in range(1, steps + 1):
            u = i / steps
            s = u * u * (3.0 - 2.0 * u)
            nx = sx + (target_x - sx) * s
            ny = sy + (target_y - sy) * s
            nz = sz + (target_z - sz) * s

            ik_joints = self._query_moveit_ik(nx, ny, nz)
            if ik_joints is None:
                ik_joints = self.urdf_solver.solve_xyz_down(nx, ny, nz)

            with self._lock:
                self.curr_x, self.curr_y, self.curr_z = nx, ny, nz
                self.current_joints = ik_joints

            time.sleep(duration / steps)

    def set_gripper(self, pos: float) -> None:
        print(f"Grijper -> positie {pos:.0f}")
        if self.gripper_client and self.gripper_client.service_is_ready():
            req = GripperMove.Request()
            req.pos = float(pos)
            req.speed = 3000.0
            future = self.gripper_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        else:
            time.sleep(0.25)

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)


def pick_and_place_cartesian(
    ctrl: RosCartesianController,
    from_xy: tuple[float, float],
    to_xy: tuple[float, float]
) -> None:
    fx, fy = from_xy
    tx, ty = to_xy

    # 1. Naar bronvak op Z = 125 mm
    ctrl.move_to_coords(fx, fy, Z_TRAVEL_HEIGHT_MM)

    # 2. Zakken van 125 naar 100 mm, grijper op 42, stijgen naar 125 mm
    ctrl.move_to_coords(fx, fy, Z_PICK_HEIGHT_MM)
    ctrl.set_gripper(GRIPPER_CLOSE_POS)
    ctrl.move_to_coords(fx, fy, Z_TRAVEL_HEIGHT_MM)

    # 3. Verplaatsen naar doelvak op Z = 125 mm
    ctrl.move_to_coords(tx, ty, Z_TRAVEL_HEIGHT_MM)

    # 4. Zakken naar 112 mm (110-115 mm), loslaten, stijgen naar 125 mm
    ctrl.move_to_coords(tx, ty, Z_PLACE_HEIGHT_MM)
    ctrl.set_gripper(GRIPPER_OPEN_POS)
    ctrl.move_to_coords(tx, ty, Z_TRAVEL_HEIGHT_MM)


def execute_board_move_cartesian(
    ctrl: RosCartesianController,
    from_col_row: tuple[int, int],
    to_col_row: tuple[int, int],
    captured_col_rows: list[tuple[int, int]]
) -> None:
    """Haalt eerst alle geslagen stukken weg naast het bord, en verplaatst daarna het aanvallende stuk."""
    global captured_pieces_count

    for cap_col, cap_row in captured_col_rows:
        drop_x = DISCARD_BASE_X_MM + (captured_pieces_count % 10) * DISCARD_STEP_X_MM
        drop_y = DISCARD_BASE_Y_MM + (captured_pieces_count // 10) * DISCARD_STEP_X_MM
        print(
            f"  Geslagen stuk op {format_sq(cap_col, cap_row)} weghalen "
            f"-> naast bord (X={drop_x:.1f} mm, Y={drop_y:.1f} mm)..."
        )
        cap_xy = square_to_board_coords(cap_col, cap_row)
        pick_and_place_cartesian(ctrl, cap_xy, (drop_x, drop_y))
        captured_pieces_count += 1

    from_xy = square_to_board_coords(*from_col_row)
    to_xy = square_to_board_coords(*to_col_row)
    print(f"  Damstuk verplaatsen van {format_sq(*from_col_row)} naar {format_sq(*to_col_row)}...")
    pick_and_place_cartesian(ctrl, from_xy, to_xy)


def get_captured_squares(
    old_matrix: list[list[int]],
    new_matrix: list[list[int]],
    from_grc: tuple[int, int],
    to_grc: tuple[int, int]
) -> list[tuple[int, int]]:
    captured = []
    for r in range(10):
        for c in range(10):
            if (r, c) == from_grc or (r, c) == to_grc:
                continue
            if old_matrix[r][c] != 0 and new_matrix[r][c] == 0:
                captured.append(game_to_ros_col_row(r, c))
    return captured


def main():
    try:
        rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    except (TypeError, AttributeError):
        rclpy.init()

    ctrl = RosCartesianController()

    bord = Board(size=10)
    game = CheckerGame(bord)
    ai_agent = Agent(depth=3)

    try:
        while not game.is_game_over():
            print_board(bord.matrix)

            # --- 1. BEURT SPELER ---
            while True:
                try:
                    user_input = input(
                        "\nJouw zet (van naar, bijv. a7 b6; q om te stoppen): "
                    ).strip().lower()
                except (KeyboardInterrupt, EOFError):
                    return

                if user_input in {"q", "quit", "stop"}:
                    return

                parts = re.findall(r"[a-z]\s*\d{1,2}", user_input)
                if len(parts) != 2:
                    print("Geef twee speelbare vakken op (van en naar), bijvoorbeeld: a7 b6")
                    continue

                try:
                    from_col, from_row = parse_square(parts[0])
                    to_col, to_row = parse_square(parts[1])

                    for col, row in [(from_col, from_row), (to_col, to_row)]:
                        if ONLY_DARK_SQUARES and not is_playable(col, row):
                            speelbaar = ", ".join(
                                f"{FILES[c]}{row + 1}" for c in range(len(FILES)) if is_playable(c, row)
                            )
                            raise ValueError(
                                f"{FILES[col]}{row + 1} is een licht veld en niet speelbaar. "
                                f"Speelbaar in rij {row + 1}: {speelbaar}."
                            )
                except ValueError as err:
                    print(err)
                    continue

                from_grc = ros_to_game_rc(from_col, from_row)
                to_grc = ros_to_game_rc(to_col, to_row)

                if bord.matrix[from_grc[0]][from_grc[1]] <= 0:
                    print(f"Op {FILES[from_col]}{from_row + 1} staat geen wit stuk van jou.")
                    continue

                old_matrix = [r[:] for r in bord.matrix]

                if game.execute_move(from_grc, to_grc):
                    captured = get_captured_squares(old_matrix, bord.matrix, from_grc, to_grc)
                    print(f"Geldige zet: {format_sq(from_col, from_row)} -> {format_sq(to_col, to_row)}")
                    execute_board_move_cartesian(ctrl, (from_col, from_row), (to_col, to_row), captured)
                    print("Jouw zet is uitgevoerd in ROS.")
                    break
                else:
                    print("Ongeldige zet volgens de damregels (let op: slaan is verplicht!). Probeer opnieuw.")

            if game.is_game_over():
                break

            time.sleep(PAUSE_AFTER_PLAYER_MOVE_SEC)

            # --- 2. BEURT AI ---
            print("\nAI berekent tegenzet...")
            ai_zet = ai_agent.get_best_move(game)
            if ai_zet is None:
                print("AI heeft geen geldige zetten meer. Jij wint!")
                break

            ai_from_grc, ai_to_grc = ai_zet
            old_matrix = [r[:] for r in bord.matrix]
            game.execute_move(ai_from_grc, ai_to_grc)
            captured_ai = get_captured_squares(old_matrix, bord.matrix, ai_from_grc, ai_to_grc)

            ai_from_cr = game_to_ros_col_row(*ai_from_grc)
            ai_to_cr = game_to_ros_col_row(*ai_to_grc)

            print(f"AI speelt: {format_sq(*ai_from_cr)} -> {format_sq(*ai_to_cr)}")
            execute_board_move_cartesian(ctrl, ai_from_cr, ai_to_cr, captured_ai)
            print("Tegenzet van de AI is uitgevoerd in ROS.")

        print_board(bord.matrix)
        winner = game.get_winner()
        if winner == 1:
            print("Gefeliciteerd, je hebt gewonnen!")
        elif winner == -1:
            print("De AI heeft gewonnen!")
        else:
            print("Gelijkspel!")

    finally:
        ctrl.stop()
        ctrl.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()