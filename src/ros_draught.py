#!/usr/bin/env python3
"""10x10 Dammen op de fysieke xArm via IP-adres + live ROS-visualisatie (RViz).

- Terminal-invoer met officiële 10x10 damregels (CheckerGame & Agent)
- Pick-and-place op Z=125 -> 98 (grijper 28.5) -> 125 -> 110 (loslaten) -> 125
- Eerst wordt het aanvallende stuk verzet, daarna worden geslagen stukken
  (door speler of AI, ook meerslag) opgepakt en rechts naast het bord gelegd.
- Kalibratie: globale offset + bilineair geïnterpoleerde hoekcorrectie.
"""

import math
import re
import sys
import threading
import time
from xarm.wrapper import XArmAPI

from board import Board
from game import CheckerGame
from agent import Agent

# ROS 2 (rclpy) of ROS 1 (rospy)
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

# ================= CONFIGURATIE (uit ros_move.py) =================
ROBOT_IP = "192.168.1.237"

BOARD_DIM_MM = 450.0                  # Bord is 45 x 45 cm
BOARD_SQUARES_PER_SIDE = 10
SQUARE_SIZE_MM = BOARD_DIM_MM / BOARD_SQUARES_PER_SIDE  # 45.0 mm per veld

BASE_TO_BOARD_EDGE_X_MM = 175.0       # 17.5 cm vanaf de robotbasis
BOARD_BASE_X_MM = 0.0
BOARD_BASE_Y_MM = 0.0

# --- Kalibratie: afwijking van het midden van het vak (mm) ---
# Positief X = verder van de robot, positief Y = naar links (zelfde assen als de arm).
GLOBAL_OFFSET_X_MM = 0.0
GLOBAL_OFFSET_Y_MM = 0.0

# Extra correctie per hoek (dx, dy) in mm, bovenop de globale offset.
# Wordt voor alle vakken ertussen vloeiend geïnterpoleerd.
CORNER_OFFSETS_MM = {
    "a1":  (0.0, 0.0),   # col 0, rij 0
    "j1":  (0.0, 0.0),   # col 9, rij 0
    "a10": (0.0, 0.0),   # col 0, rij 9
    "j10": (0.0, 0.0),   # col 9, rij 9
}

# Exacte Z-hoogtes & grijperwaarde
Z_TRAVEL_HEIGHT_MM = 125.0            # Vaste verplaatsingshoogte (125 mm)
Z_PICK_HEIGHT_MM = 98.0               # Zakt van 125 naar 98 mm om te grijpen
Z_PLACE_HEIGHT_MM = 110.0             # Zakt naar 110 mm zodat stuk in slot valt

GRIPPER_CLOSE_POS = 28.5              # Grijper op 28.5 bij oppakken
GRIPPER_OPEN_POS = 800                # Grijper open bij loslaten
GRIPPER_SPEED = 3000

# Aflegzone naast het bord voor geslagen stukken: rechts naast kolom j
# (de andere kant dan kolom a, die op Y=0 ligt; kolom j ligt op Y=-405)
DISCARD_BASE_X_MM = 45.0              # Start ter hoogte van rij 2
DISCARD_BASE_Y_MM = -480.0            # Rechts naast kolom j. Te ver? Probeer -460.
DISCARD_STEP_X_MM = 35.0              # Schuift elk volgend geslagen stuk 35 mm op langs X
DISCARD_ROW_STEP_Y_MM = -35.0         # Tweede rij (na 10 stukken) ligt verder van het bord af

# Rusttijd na jouw zet zodat de arm klaar is voordat de AI begint
PAUSE_AFTER_PLAYER_MOVE_SEC = 1.5

# Gereedschapsoriëntatie (Roll, Pitch, Yaw): loodrecht naar beneden
ROLL_DEG = 180.0
PITCH_DEG = 0.0
YAW_DEG = 0.0

SPEED_VAL = 40.0
ACC_VAL = 300.0

RANK_DIR_X = 1       # +1: rij 10 ligt verder van de robot dan rij 1
FILE_DIR_Y = -1      # -1: kolom j ligt op -Y ten opzichte van kolom a

ONLY_DARK_SQUARES = True

ROS_ENABLED = True
JOINT_STATE_TOPIC = "/joint_states"
JOINT_STATE_RATE_HZ = 30.0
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
    """Veldcoördinaten + globale offset + bilineair geïnterpoleerde hoekcorrectie."""
    target_x = BOARD_BASE_X_MM + RANK_DIR_X * row * SQUARE_SIZE_MM
    target_y = BOARD_BASE_Y_MM + FILE_DIR_Y * col * SQUARE_SIZE_MM

    n = BOARD_SQUARES_PER_SIDE - 1
    u = col / n   # 0 bij kolom a, 1 bij kolom j
    v = row / n   # 0 bij rij 1, 1 bij rij 10
    c = CORNER_OFFSETS_MM
    dx = ((1 - u) * (1 - v) * c["a1"][0] + u * (1 - v) * c["j1"][0]
          + (1 - u) * v * c["a10"][0] + u * v * c["j10"][0])
    dy = ((1 - u) * (1 - v) * c["a1"][1] + u * (1 - v) * c["j1"][1]
          + (1 - u) * v * c["a10"][1] + u * v * c["j10"][1])

    return (target_x + GLOBAL_OFFSET_X_MM + dx,
            target_y + GLOBAL_OFFSET_Y_MM + dy)


def format_sq(col: int, row: int) -> str:
    return f"{FILES[col]}{row + 1} (nr {draughts_number(col, row)})"


def print_board(matrix: list[list[int]]) -> None:
    # In het echt zijn de kleuren omgekeerd: de speler (verste kant van de robot) is zwart,
    # de AI (dichtst bij de robot) is wit.
    symbols = {0: ".", 1: "z", 2: "Z", -1: "w", -2: "W"}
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
    print("  (z/Z = Zwart/Speler, w/W = Wit/AI)\n")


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
                rclpy.shutdown()
            except Exception:
                pass


def check(name: str, code: int) -> None:
    if code != 0:
        print(f"{name} mislukt (code {code}). "
              f"Fout: {arm.error_code}, waarschuwing: {arm.warn_code}")
        arm.disconnect()
        sys.exit(1)


def recover() -> None:
    arm.clean_warn()
    arm.clean_error()
    arm.motion_enable(enable=True)
    arm.set_mode(0)
    arm.set_state(0)
    time.sleep(0.5)


def move_to_coords(target_x: float, target_y: float, target_z: float) -> bool:
    """Exacte Cartesische verplaatsing uit ros_move.py."""
    print(f"Beweeg -> X: {target_x:.1f} mm, Y: {target_y:.1f} mm, Z: {target_z:.1f} mm")

    # Let op: arm.is_tcp_limit meldde hier voor ALLE punten "buiten bereik" (ook gewone
    # bordvakken), dus die controle is verwijderd. set_position geeft zelf een foutcode
    # terug als een punt echt onbereikbaar is.

    if arm.error_code != 0 or arm.state in (4, 5):
        print(f"Arm in foutstatus (fout={arm.error_code}), herstellen...")
        recover()

    code = arm.set_position(
        x=target_x,
        y=target_y,
        z=target_z,
        roll=ROLL_DEG,
        pitch=PITCH_DEG,
        yaw=YAW_DEG,
        speed=SPEED_VAL,
        mvacc=ACC_VAL,
        wait=True
    )

    if code == 0 and arm.error_code == 0:
        return True
    else:
        print(f"Beweging mislukt. Returncode: {code}, "
              f"foutcode: {arm.error_code}, waarschuwing: {arm.warn_code}")
        recover()
        return False


def pick_and_place(from_xy: tuple[float, float], to_xy: tuple[float, float]) -> bool:
    """Geeft True als alle bewegingen gelukt zijn. Stopt direct bij de eerste mislukte beweging."""
    fx, fy = from_xy
    tx, ty = to_xy

    steps_before_grip = [
        (fx, fy, Z_TRAVEL_HEIGHT_MM),   # 1. Naar bronvak
        (fx, fy, Z_PICK_HEIGHT_MM),     # 2. Zakken
    ]
    for step in steps_before_grip:
        if not move_to_coords(*step):
            print("  Zet afgebroken: beweging mislukt.")
            return False

    arm.set_gripper_position(GRIPPER_CLOSE_POS, wait=True)
    time.sleep(0.2)

    steps_to_target = [
        (fx, fy, Z_TRAVEL_HEIGHT_MM),   # 3. Omhoog
        (tx, ty, Z_TRAVEL_HEIGHT_MM),   # 4. Naar doelvak
        (tx, ty, Z_PLACE_HEIGHT_MM),    # 5. Zakken
    ]
    for step in steps_to_target:
        if not move_to_coords(*step):
            print("  Zet afgebroken: beweging mislukt (let op: stuk kan nog in de grijper zitten).")
            return False

    arm.set_gripper_position(GRIPPER_OPEN_POS, wait=True)
    time.sleep(0.2)
    return move_to_coords(tx, ty, Z_TRAVEL_HEIGHT_MM)   # 6. Omhoog


def calibrate_square(square_text: str) -> None:
    """Zet de grijper op pickhoogte boven een vak en laat je de positie stap voor stap bijsturen.
    Aan het eind print het de offset die je in GLOBAL_OFFSET_* of CORNER_OFFSETS_MM kunt zetten."""
    col, row = parse_square(square_text)
    base_x, base_y = square_to_board_coords(col, row)
    off_x = off_y = 0.0

    if not move_to_coords(base_x, base_y, Z_TRAVEL_HEIGHT_MM):
        return
    if not move_to_coords(base_x, base_y, Z_PICK_HEIGHT_MM):
        return

    print(f"Kalibratie {FILES[col]}{row + 1}: kijk hoever de grijper van het midden staat.")
    print("Geef een correctie als 'dx dy' in mm (+X = weg van de robot, +Y = richting kolom a).")
    print("Voorbeeld: '3 -2'. Gewoon Enter als het goed staat.")
    while True:
        raw = input("Correctie: ").strip().replace(",", ".")
        if not raw:
            break
        try:
            ddx, ddy = (float(v) for v in raw.split())
        except ValueError:
            print("Geef twee getallen, bijvoorbeeld: 3 -2")
            continue
        off_x += ddx
        off_y += ddy
        move_to_coords(base_x + off_x, base_y + off_y, Z_PICK_HEIGHT_MM)

    print(f"Gemeten afwijking voor {FILES[col]}{row + 1}: dx = {off_x:.1f} mm, dy = {off_y:.1f} mm")
    move_to_coords(base_x + off_x, base_y + off_y, Z_TRAVEL_HEIGHT_MM)


def execute_board_move(
    from_col_row: tuple[int, int],
    to_col_row: tuple[int, int],
    captured_col_rows: list[tuple[int, int]]
) -> None:
    """Verplaatst eerst het aanvallende stuk, haalt daarna de geslagen stukken van het bord."""
    global captured_pieces_count

    # 1. Eerst het aanvallende stuk verzetten
    from_xy = square_to_board_coords(*from_col_row)
    to_xy = square_to_board_coords(*to_col_row)
    print(f"  Damstuk verplaatsen van {format_sq(*from_col_row)} naar {format_sq(*to_col_row)}...")
    if not pick_and_place(from_xy, to_xy):
        print("  WAARSCHUWING: het stuk is niet verzet. Controleer het bord handmatig.")
        return

    # 2. Daarna alle geslagen stukken rechts naast het bord leggen
    for cap_col, cap_row in captured_col_rows:
        drop_x = DISCARD_BASE_X_MM + (captured_pieces_count % 10) * DISCARD_STEP_X_MM
        drop_y = DISCARD_BASE_Y_MM + (captured_pieces_count // 10) * DISCARD_ROW_STEP_Y_MM
        print(
            f"  Geslagen stuk op {format_sq(cap_col, cap_row)} weghalen "
            f"-> naast bord (X={drop_x:.1f} mm, Y={drop_y:.1f} mm)..."
        )
        cap_xy = square_to_board_coords(cap_col, cap_row)
        if pick_and_place(cap_xy, (drop_x, drop_y)):
            captured_pieces_count += 1
        else:
            print("  WAARSCHUWING: geslagen stuk niet weggehaald. Haal het handmatig van het bord.")


def get_captured_squares(
    old_matrix: list[list[int]],
    new_matrix: list[list[int]],
    from_grc: tuple[int, int],
    to_grc: tuple[int, int]
) -> list[tuple[int, int]]:
    """Detecteert alle geslagen vakken tussen oude en nieuwe bordtoestand (ook meerslag)."""
    captured = []
    for r in range(10):
        for c in range(10):
            if (r, c) == from_grc or (r, c) == to_grc:
                continue
            if old_matrix[r][c] != 0 and new_matrix[r][c] == 0:
                captured.append(game_to_ros_col_row(r, c))
    return captured


def main():
    global arm
    print(f"Verbinden met fysieke xArm op {ROBOT_IP}...")
    arm = XArmAPI(ROBOT_IP)
    time.sleep(1.0)

    if not arm.connected:
        print(f"Kan geen verbinding maken met {ROBOT_IP}. Controleer de kabel en het IP.")
        sys.exit(1)

    print(f"Firmware: {arm.version} | assen: {arm.axis}")
    print(f"Start: fout={arm.error_code}, waarschuwing={arm.warn_code}, "
          f"status={arm.state}, mode={arm.mode}")

    check("clean_warn", arm.clean_warn())
    check("clean_error", arm.clean_error())
    check("motion_enable", arm.motion_enable(enable=True))
    check("set_mode", arm.set_mode(0))
    check("set_state", arm.set_state(0))
    time.sleep(1.0)

    arm.set_gripper_mode(0)
    arm.set_gripper_enable(True)
    arm.set_gripper_speed(GRIPPER_SPEED)
    arm.set_gripper_position(GRIPPER_OPEN_POS, wait=True)

    print(f"Huidige positie: {arm.get_position()}")
    print("Verbonden met de robot. Motoren zijn ingeschakeld.")

    ros_pub = None
    if ROS_ENABLED:
        ros_pub = RosJointPublisher(arm)
        ros_pub.start()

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
                        "\nJouw zet (van naar, bijv. a7 b6; 'kal a1' = kalibreren; q om te stoppen): "
                    ).strip().lower()
                except (KeyboardInterrupt, EOFError):
                    return

                if user_input in {"q", "quit", "stop"}:
                    return

                if user_input.startswith("kal"):
                    try:
                        calibrate_square(user_input[3:])
                    except ValueError as err:
                        print(err)
                    continue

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
                    print(f"Op {FILES[from_col]}{from_row + 1} staat geen zwart stuk van jou.")
                    continue

                old_matrix = [r[:] for r in bord.matrix]

                if game.execute_move(from_grc, to_grc):
                    captured = get_captured_squares(old_matrix, bord.matrix, from_grc, to_grc)
                    print(f"Geldige zet: {format_sq(from_col, from_row)} -> {format_sq(to_col, to_row)}")
                    execute_board_move((from_col, from_row), (to_col, to_row), captured)
                    print("Jouw zet is uitgevoerd op de arm.")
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
            execute_board_move(ai_from_cr, ai_to_cr, captured_ai)
            print("Tegenzet van de AI is uitgevoerd op de arm.")

        print_board(bord.matrix)
        winner = game.get_winner()
        if winner == 1:
            print("Gefeliciteerd, je hebt gewonnen!")
        elif winner == -1:
            print("De AI heeft gewonnen!")
        else:
            print("Gelijkspel!")

    finally:
        print("Verbinding verbreken...")
        if ros_pub is not None:
            ros_pub.stop()
        arm.disconnect()


if __name__ == "__main__":
    main()