#!/usr/bin/env python3
"""Volledig dambord 4: 10x10 dammen, PUUR met MoveIt (planning scene, planner-services en gripper via ROS).

Samengesteld uit:
  - dammen_totaal.py : MoveIt-beweging (rechte lijnen, attach/detach in de planning scene, home),
                       bord (STL) + 40 gekleurde dammen in de scene
  - volledig_bord_3.py : officiële 10x10 damregels (pydraughts) + AI, spelmodi (1 / 2 / 3 spelers),
                       geslagen stukken gestapeld naast het bord, terugzetten met botsende kleuren,
                       stoppen bij AI tegen AI

Er is GEEN xArm-SDK nodig: alle bewegingen gaan via de planner-services van de xArm-driver
(/xarm_straight_plan, /xarm_pose_plan, /xarm_exec_plan), net als in simple_move_velocity.py.
De snelheid van de rechte lijnen wordt bij het starten ingesteld met de planner-parameter
'velocity_scale' (/xarm_planner_node), standaard 0.05 (5 % van de gewrichtssnelheidslimieten).
  - Simulatie: start de fake-launch (docker compose up) -> de arm beweegt in RViz.
  - Echte arm: start de planner met de echte arm (realmove-launch, robot_ip:=192.168.1.237); de
    exec-service stuurt het plan dan naar de echte arm. De G2-gripper wordt via een ROS-service van
    de xArm-driver bediend; die service wordt bij het starten automatisch gezocht.

Gebruik:  python3 volledig_bord_4.py
Opties:   --spelers N        1 = jij tegen de AI, 2 = twee personen, 3 = AI tegen AI (anders wordt het gevraagd)
          --diepte N         zoekdiepte van de AI (standaard 3)
          --snelheid X       snelheidsfactor van de rechte lijnen, tussen 0 en 1 (standaard 0.05)
          --mesh PAD         eigen pad naar dambord_volledig.stl
          --gripper-via X    actie (standaard: GripperCommand-actie) of planner (/xarm_gripper_joint_plan)
          --zonder-gripper   de gripper niet gebruiken (alleen attach in de scene)
          --tip              eerst controleren of de planner de flens of de vingertoppen volgt
          --reset            alleen het bord en alle dammen uit de scene verwijderen en stoppen
Nodig: pip install pydraughts (module 'draughts').
"""

import argparse
import copy
import glob
import math
import os
import re
import struct
import threading
import time

import rclpy
from draughts import Board as DraughtsBoard, WHITE, BLACK
from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AllowedCollisionMatrix,
    AttachedCollisionObject,
    CollisionObject,
    ObjectColor,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from control_msgs.action import GripperCommand
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.time import Time
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformListener
from xarm_msgs.srv import PlanSingleStraight, PlanPose, PlanJoint, PlanExec

WORLD_FRAME = "world"  # frame van de planning scene

# =====================================================================================
# Instellingen: scene
# =====================================================================================

# --- Dambord (waarden uit RViz: Change object pose/scale) ---
BORD_ID = "dambord_volledig.stl_0"
BORD_LINK = "world"                     # link waar het bord aan vastgemaakt wordt (zoals "Attach" in RViz)
BORD_POSITIE = (0.18, 0.22, 0.00)       # x, y, z in meter
BORD_ROTATIE = (0.0, 0.0, -1.57)        # roll, pitch, yaw in radialen
MESH_SCHAAL = 0.001                     # STL is in millimeter getekend -> naar meter (1.0 = al meter)
MESH_NAAM = "dambord_volledig.stl"
MESH_PADEN = [
    "/home/ubuntu/src/scene_objects/dambord_volledig.stl",
    "/home/ubuntu/src/dambord_volledig.stl",
    "/home/ubuntu/ros2_ws/scene_objects/dambord_volledig.stl",
]
ZOEKMAPPEN = ["/home/ubuntu", "/root", "/mnt", "/workspace"]

# --- Dammen (cilinders): naam in de scene -> beginvak ---
EERSTE_20 = ["A1", "C1", "E1", "G1", "I1",
             "A3", "B2", "B4", "C3", "D2", "D4", "E3", "F2", "F4", "G3", "H2", "H4", "I3", "J2", "J4"]
TWEEDE_20 = ["A7", "C7", "E7", "G7", "I7",
             "B8", "D8", "F8", "H8", "J8",
             "A9", "C9", "E9", "G9", "I9",
             "B10", "D10", "F10", "H10", "J10"]
BEGINVAKKEN = EERSTE_20 + TWEEDE_20
SCHIJVEN = {f"Cylinder_{i}": vak for i, vak in enumerate(BEGINVAKKEN)}   # alle 40 dammen
SCHIJF_IDS = list(SCHIJVEN)
SCHIJF_Z = 0.02                         # z van het middelpunt van elke dam in meter
CILINDER_ROTATIE = (0.0, 0.0, 0.0)
CILINDER_HOOGTE = 0.01                  # hoogte in meter (ook de dikte waarmee geslagen stukken stapelen)
CILINDER_DIAMETER = 0.03
CILINDER_STRAAL = CILINDER_DIAMETER / 2.0

# --- Kleuren (r, g, b): rijen 1-4 zijn wit (speler), rijen 7-10 zwart (AI) ---
BORD_KLEUR = (0.55, 0.35, 0.17)
WIT = (0.95, 0.95, 0.90)
ZWART = (0.08, 0.08, 0.08)
EERSTE_20_KLEUR = WIT
TWEEDE_20_KLEUR = ZWART

# --- Bordindeling in het base-frame van de robot (mm) ---
# Middelpunten van twee hoekvakken. Het bord is 180 graden gedraaid ten opzichte van dammen_totaal.py:
# A1 ligt achteraan (ver van de robot, -Y-kant), J10 vooraan (bij de robot, +Y-kant).
# Pas deze twee punten aan om het hele bord te verschuiven of te schalen.
A1_MM = (601.0, -197.0)     # gemeten met tf2_echo link_base link_tcp (vingertoppen boven A1)
J10_MM = (215.0, 194.0)     # gemeten met tf2_echo link_base link_tcp (vingertoppen boven J10)
LETTERS_ALONG_Y = True     # letters (A..J) lopen langs de Y-as, cijfers (1..10) langs de X-as
GLOBAL_OFFSET_X_MM = 0.0   # extra verschuiving van alle vakken (mm), bv. -15 = 1,5 cm naar de robot toe
GLOBAL_OFFSET_Y_MM = 0.0
BOARD_SQUARES_PER_SIDE = 10
FILES = "abcdefghij"
COLUMNS = "ABCDEFGHIJ"
NUM_ROWS = 10

# --- Geslagen stukken: alle stukken aan één kant, 10 op een rij, daarna gestapeld ---
TAFEL_Z = 0.0                    # hoogte van de tafel naast het bord (m)
AFLEG_NEGATIEVE_Y = True         # True: aan de -Y-kant (kant van kolom A); False: aan de +Y-kant (kant van J)
AFLEG_AFSTAND_MM = 75.0          # afstand van de buitenste kolom tot de rij geslagen stukken
AFLEG_START_X_MM = 45.0          # eerste plek ligt zoveel voorbij de rand van het bord (langs X)
AFLEG_STAP_X_MM = 35.0           # volgend stuk schuift zoveel op langs X
AFLEG_RIJ_STAP_Y_MM = 35.0       # alleen voor tijdelijk opzij zetten bij het terugzetten (tweede rij)

# =====================================================================================
# Instellingen: bewegen met MoveIt (uit dammen_totaal.py)
# =====================================================================================

CLEARANCE = 0.002      # afstand boven de bovenkant van het voorwerp (m)
APPROACH_EXTRA = 0.15  # tussenpunt ligt zoveel hoger dan het doel (m)
TCP_OFFSET = 0.0       # de planner volgt link_tcp (vingertoppen); volgt hij de flens: start met --tip
HOME_TOLERANTIE = 0.005
GRIPPER_LENGTE = 0.172
BASIS_FRAME = "link_base"
TRAVEL_Y = None
# Hoogtecorrectie (m): alle doelen van de vingertoppen worden zoveel hoger naar de planner gestuurd dan het
# model van het bord (bovenkant schijf = 25 mm) aangeeft. Gemeten: grijpen gebeurt op z = 36 mm in link_base,
# terwijl het model 5 mm uitrekent -> 0,031 m. Alleen de armbewegingen schuiven mee, de scene in RViz niet.
# Bij 0.0 geldt het model zoals het is. Meer grip? Verlaag dit; te laag? Verhoog dit (bv. 0.035).
Z_CORRECTIE = 0.031
OPTILLEN = 0.045       # de schijf wordt zoveel opgetild tijdens het verplaatsen (m); bepaalt ook de home-hoogte
GRIJP_DIEPTE = 0.022   # de arm zakt zoveel (m) onder de bovenkant van de schijf
LOSLAAT_HOGER_BORD = 0.005       # op het bord wordt een schijf zoveel (m) hoger losgelaten (0,5 cm)
LOSLAAT_HOGER_KANT = 0.010       # naast het bord (geslagen stukken, tijdelijk opzij) zoveel (m) hoger (1 cm)
RESET_EXTRA_PAK_DIEPTE = 0.005   # bij het terugzetten (s) 0,5 cm dieper grijpen
HOME_JOINTS = None
EEF_LINK = "link_tcp"
TOUCH_LINKS = ["link6", "link7", "link_eef", "link_tcp", "xarm_gripper_base_link",
               "left_outer_knuckle", "left_finger", "left_inner_knuckle",
               "right_outer_knuckle", "right_finger", "right_inner_knuckle"]
BOX_ID = SCHIJF_IDS[0]  # de schijf die nu wordt verplaatst; wordt per zet gekozen

# --- Gripper (G2) via een ROS-service van de xArm-driver; waarden zoals in de SDK ---
GRIPPER_DICHT = 28.5
GRIPPER_OPEN = 800.0
GRIPPER_SNELHEID = 3000.0
GRIPPER_WACHT_SEC = 0.5
# De ROS-gripper wordt aangestuurd via de GripperCommand-actie van de controller (positie = drive_joint in rad).
# drive_joint: 0 = helemaal open, 0.85 = helemaal dicht. SDK-waarde 800 -> ~0.05 rad, 28.5 -> ~0.82 rad.
GRIPPER_ACTIE = "/xarm_gripper/gripper_action"
GRIPPER_VIA = "actie"               # "actie" = GripperCommand-actie (werkt op de echte arm, getest met ros2 action send_goal),
                                    # "planner" = /xarm_gripper_joint_plan + /xarm_gripper_exec_plan (meldt succes, maar de
                                    # echte gripper bewoog er niet mee)
GRIPPER_PLAN_SERVICE = "/xarm_gripper_joint_plan"
GRIPPER_EXEC_SERVICE = "/xarm_gripper_exec_plan"
GRIPPER_PLAN_TIMEOUT_SEC = 15.0
GRIPPER_JOINT_MAX = 0.85            # rad bij helemaal dicht (SDK-waarde 0)
GRIPPER_SDK_MAX = 850.0             # SDK-waarde bij helemaal open
GRIPPER_MAX_KRACHT = 0.0            # max_effort in het doel; 0 = standaard van de controller
GRIPPER_ACTIE_TIMEOUT_SEC = 5.0     # een dichte gripper om een schijf blijft stilstaan: niet langer wachten

# --- Snelheid van de rechte lijnen (planner-parameter 'velocity_scale', zie simple_move_velocity.py) ---
# Een deel van de gewrichtssnelheidslimieten, in (0, 1]. 0.05 = langzaam; te hoog geeft fout C60 op de echte arm.
SNELHEID_SCHAAL = 0.05

# --- Spel ---
GA_NAAR_HOME_NA_ZET = True
PAUSE_AFTER_PLAYER_MOVE_SEC = 1.5
MAX_ZETTEN_AI_TEGEN_AI = 200
ONLY_DARK_SQUARES = True
BEZET_TOLERANTIE = 0.015      # m: een schijf binnen zoveel van een plek telt als "staat op die plek"
PLAN_CLIENTS = {}             # straight / pose / execute: gevuld in main()


# =====================================================================================
# Vakken en coördinaten
# =====================================================================================

def parse_square(text):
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


def is_playable(col, row):
    """Donker (speelbaar) veld: a1 (col=0, row=0) is donker."""
    return (col + row) % 2 == 0


def ros_to_game_rc(col, row):
    """Bordvak (kolom, rij) -> matrixpositie (rij, kolom) van de damregels (wit staat op rij 1-4)."""
    return (BOARD_SQUARES_PER_SIDE - 1) - row, col


def game_to_ros_col_row(r, c):
    """Matrixpositie (rij, kolom) van de damregels -> bordvak (kolom, rij)."""
    return c, (BOARD_SQUARES_PER_SIDE - 1) - r


def draughts_number(col, row):
    gr, gc = ros_to_game_rc(col, row)
    return ((gr * BOARD_SQUARES_PER_SIDE + gc) // 2) + 1


def format_sq(col, row):
    return f"{FILES[col]}{row + 1} (nr {draughts_number(col, row)})"


def vak_naar_col_row(vak):
    """Beginvak als 'C3' (hoofdletter) -> (kolom, rij)."""
    return parse_square(vak)


def col_row_naar_xy(col, row):
    """Vakmidden (x, y) in meter in het base-frame van de robot, lineair tussen de hoekvakken A1 en J10."""
    f_col = col / (BOARD_SQUARES_PER_SIDE - 1)
    f_row = row / (BOARD_SQUARES_PER_SIDE - 1)
    (x0, y0), (x1, y1) = A1_MM, J10_MM
    if LETTERS_ALONG_Y:
        x = x0 + (x1 - x0) * f_row
        y = y0 + (y1 - y0) * f_col
    else:
        x = x0 + (x1 - x0) * f_col
        y = y0 + (y1 - y0) * f_row
    return (x + GLOBAL_OFFSET_X_MM) / 1000.0, (y + GLOBAL_OFFSET_Y_MM) / 1000.0


def vak_naar_xy(vak):
    return col_row_naar_xy(*vak_naar_col_row(vak))


def print_board(matrix):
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


# Home: midden van het bord (midden tussen de hoekvakken), op reishoogte
HOME_XY = (col_row_naar_xy(0, 0)[0] / 2.0 + col_row_naar_xy(9, 9)[0] / 2.0,
           col_row_naar_xy(0, 0)[1] / 2.0 + col_row_naar_xy(9, 9)[1] / 2.0)   # m


def op_bord(x, y):
    """True als (x, y) in m binnen het speelveld ligt (de vakken A1..J10, met een halve vak marge)."""
    xs = [col_row_naar_xy(0, 0)[0], col_row_naar_xy(9, 9)[0]]
    ys = [col_row_naar_xy(0, 0)[1], col_row_naar_xy(9, 9)[1]]
    marge = 0.025
    return min(xs) - marge <= x <= max(xs) + marge and min(ys) - marge <= y <= max(ys) + marge


def midden_z_op(x, y, hoogte, laag=0):
    """z van het middelpunt van een schijf die op (x, y) staat: op het bord of (gestapeld) op de tafel ernaast."""
    if op_bord(x, y):
        return SCHIJF_Z
    return TAFEL_Z + hoogte / 2.0 + laag * hoogte


# =====================================================================================
# Damregels (uit board.py, game.py en agent.py)
# =====================================================================================

class Board:
    def __init__(self, size=10):
        self.size = size
        self.matrix = []
        self.board_reset()

    def board_reset(self):
        # begin opstelling van het bord
        self.matrix = [[0 for _ in range(self.size)] for _ in range(self.size)]
        for r in range(self.size):
            for c in range(self.size):
                # Stukken staan alleen op donkere vakken ((r + c) % 2 == 1)
                if (r + c) % 2 == 1:
                    if r < 4:
                        self.matrix[r][c] = -1  # AI / Zwart
                    elif r > self.size - 5:
                        self.matrix[r][c] = 1   # Speler / Wit

    def get_piece(self, row, col):
        return self.matrix[row][col]

    def piece_move(self, from_pos, to_pos):
        r1, c1 = from_pos
        r2, c2 = to_pos
        piece = self.matrix[r1][c1]
        self.matrix[r1][c1] = 0
        self.matrix[r2][c2] = piece
        if piece == 1 and r2 == 0:
            self.matrix[r2][c2] = 2
        elif piece == -1 and r2 == self.size - 1:
            self.matrix[r2][c2] = -2

    def remove_piece(self, pos):
        r, c = pos
        self.matrix[r][c] = 0

    def clone(self):
        new_board = Board(self.size)
        new_board.matrix = copy.deepcopy(self.matrix)
        return new_board


class CheckerGame:
    def __init__(self, my_board):
        self.my_board = my_board
        self.size = my_board.size
        self.variant = "international" if self.size == 10 else "standard"
        self.rules_engine = DraughtsBoard(variant=self.variant)
        self.sync_to_board()

    def row_col_to_pos(self, row, col):
        # rij/kolom van de matrix -> positie in de draughts-bibliotheek (1..50)
        if (row + col) % 2 == 0:
            return None
        return ((row * self.size + col) // 2) + 1

    def pos_to_row_col(self, pos):
        idx = (pos - 1) * 2
        row = idx // self.size
        col = idx % self.size
        if (row + col) % 2 == 0:
            col += 1
        return row, col

    def sync_to_board(self):
        # Overschrijft self.my_board.matrix met de toestand uit pydraughts
        self.my_board.matrix = [[0 for _ in range(self.size)] for _ in range(self.size)]
        fen = self.rules_engine.fen
        parts = fen.split(":")
        for part in parts[1:]:
            if not part:
                continue
            color_prefix = part[0]
            pieces = part[1:].split(",")
            for piece_str in pieces:
                if not piece_str:
                    continue
                is_king = piece_str.startswith("K")
                pos_str = piece_str[1:] if is_king else piece_str
                try:
                    pos = int(pos_str)
                    r, c = self.pos_to_row_col(pos)
                    val = 2 if is_king else 1
                    self.my_board.matrix[r][c] = val if color_prefix == "W" else -val
                except ValueError:
                    continue

    def execute_move(self, from_rc, to_rc):
        # controleer of de zet volgens de damregels geldig is, voer hem uit en update de bordmatrix
        from_pos = self.row_col_to_pos(*from_rc)
        to_pos = self.row_col_to_pos(*to_rc)
        if from_pos is None or to_pos is None:
            return False
        for move in self.rules_engine.legal_moves():
            if move.steps_move[0] == from_pos and move.steps_move[-1] == to_pos:
                self.rules_engine.push(move)
                self.sync_to_board()
                return True
        return False

    def zet_ongedaan(self):
        # laatste zet terugdraaien (als de arm hem niet kon uitvoeren)
        self.rules_engine.pop()
        self.sync_to_board()

    def is_game_over(self):
        return self.rules_engine.is_over()

    def get_winner(self):
        # 1 voor wit, -1 voor zwart, 0 voor gelijkspel
        winner = self.rules_engine.winner()
        if winner == WHITE:
            return 1
        elif winner == BLACK:
            return -1
        return 0

    def reset_game(self):
        self.rules_engine = DraughtsBoard(variant=self.variant)
        self.sync_to_board()


class Agent:
    def __init__(self, depth=3):
        # diepte van de zoekboom voor minimax: 3 = snel, 4 of 5 = langzamer maar sterker
        self.depth = depth

    def evaluate_board(self, board):
        # negatieve score = voordeel voor de speler (wit), positieve score = voordeel voor de AI (zwart)
        if board.is_over():
            winner = board.winner()
            if winner == BLACK:
                return 100_000
            elif winner == WHITE:
                return -100_000
            return 0
        score = 0
        fen = board.fen
        parts = fen.split(":")
        for part in parts[1:]:
            if not part:
                continue
            color = part[0]
            pieces = part[1:].split(",")
            for p in pieces:
                if not p:
                    continue
                is_king = p.startswith("K")
                pos_str = p[1:] if is_king else p
                try:
                    pos = int(pos_str)
                except ValueError:
                    continue
                piece_value = 300 if is_king else 100
                if not is_king:
                    if color == "B":
                        piece_value += (pos // 5) * 4
                    else:
                        piece_value += (50 - pos // 5) * 4
                if color == "B":
                    score += piece_value
                else:
                    score -= piece_value
        return score

    def minimax(self, board, depth, alpha, beta, maximizing_player):
        if depth == 0 or board.is_over():
            return self.evaluate_board(board), None
        legal_moves = list(board.legal_moves())
        if not legal_moves:
            return self.evaluate_board(board), None
        best_move = None
        if maximizing_player:
            max_eval = -math.inf
            for move in legal_moves:
                board.push(move)
                waarde, _ = self.minimax(board, depth - 1, alpha, beta, False)
                board.pop()
                if waarde > max_eval:
                    max_eval = waarde
                    best_move = move
                alpha = max(alpha, waarde)
                if beta <= alpha:
                    break
            return max_eval, best_move
        else:
            min_eval = math.inf
            for move in legal_moves:
                board.push(move)
                waarde, _ = self.minimax(board, depth - 1, alpha, beta, True)
                board.pop()
                if waarde < min_eval:
                    min_eval = waarde
                    best_move = move
                beta = min(beta, waarde)
                if beta <= alpha:
                    break
            return min_eval, best_move

    def get_best_move(self, checker_game, speelt_zwart=True):
        # beste zet voor de AI, als matrixcoördinaten ((rij, kol), (rij, kol))
        # zwart maximaliseert de score (positief = voordeel zwart), wit minimaliseert hem
        _, best_move = self.minimax(
            board=checker_game.rules_engine,
            depth=self.depth,
            alpha=-math.inf,
            beta=math.inf,
            maximizing_player=speelt_zwart,
        )
        if best_move is None:
            return None
        from_rc = checker_game.pos_to_row_col(best_move.steps_move[0])
        to_rc = checker_game.pos_to_row_col(best_move.steps_move[-1])
        return from_rc, to_rc


# =====================================================================================
# Scene (MoveIt planning scene)
# =====================================================================================

def rpy_naar_quaternion(roll, pitch, yaw):
    """Roll/pitch/yaw (rad, ROS-conventie) naar quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def maak_pose(positie, rotatie):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = positie
    (pose.orientation.x, pose.orientation.y,
     pose.orientation.z, pose.orientation.w) = rpy_naar_quaternion(*rotatie)
    return pose


def zoek_mesh(opgegeven):
    """Geef het pad naar de STL: het opgegeven pad, een vast pad, of het eerste gevonden bestand."""
    if opgegeven:
        return opgegeven
    for pad in MESH_PADEN:
        if os.path.isfile(pad):
            return pad
    for map_ in ZOEKMAPPEN:
        gevonden = glob.glob(os.path.join(map_, "**", MESH_NAAM), recursive=True)
        if gevonden:
            return gevonden[0]
    return None


def lees_stl(pad):
    """Lees een binaire of ascii STL zonder extra pakketten.
    Geeft een lijst driehoeken terug, elk een tuple van 3 hoekpunten (x, y, z)."""
    with open(pad, "rb") as bestand:
        data = bestand.read()

    driehoeken = []
    if len(data) >= 84:
        aantal = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * aantal:   # binaire STL: 50 bytes per driehoek
            for i in range(aantal):
                waarden = struct.unpack_from("<12f", data, 84 + 50 * i)
                driehoeken.append((waarden[3:6], waarden[6:9], waarden[9:12]))
            return driehoeken

    # ascii STL
    punten = []
    for regel in data.decode("utf-8", errors="ignore").splitlines():
        delen = regel.split()
        if len(delen) == 4 and delen[0].lower() == "vertex":
            punten.append(tuple(float(w) for w in delen[1:]))
    for i in range(0, len(punten) - 2, 3):
        driehoeken.append((punten[i], punten[i + 1], punten[i + 2]))
    return driehoeken


def laad_mesh(pad, schaal):
    """Lees een STL-bestand en geef een shape_msgs/Mesh terug (gedeelde hoekpunten samengevoegd)."""
    mesh = Mesh()
    index_van_punt = {}
    for driehoek in lees_stl(pad):
        indices = []
        for punt in driehoek:
            sleutel = tuple(round(w, 6) for w in punt)
            if sleutel not in index_van_punt:
                index_van_punt[sleutel] = len(mesh.vertices)
                mesh.vertices.append(Point(x=float(punt[0]) * schaal,
                                           y=float(punt[1]) * schaal,
                                           z=float(punt[2]) * schaal))
            indices.append(index_van_punt[sleutel])
        if len(set(indices)) == 3:   # degenerate driehoeken overslaan
            mesh.triangles.append(MeshTriangle(vertex_indices=indices))
    return mesh



def bord_object(mesh):
    voorwerp = CollisionObject()
    voorwerp.id = BORD_ID
    voorwerp.header.frame_id = WORLD_FRAME
    voorwerp.pose = maak_pose(BORD_POSITIE, BORD_ROTATIE)
    voorwerp.meshes = [mesh]
    voorwerp.mesh_poses = [Pose()]   # mesh zit op de oorsprong van het object
    voorwerp.mesh_poses[0].orientation.w = 1.0
    voorwerp.operation = CollisionObject.ADD
    return voorwerp


def bord_vast_object(mesh):
    """Het bord als vastgemaakt object aan BORD_LINK (zoals Attach in RViz met link 'world')."""
    vast = AttachedCollisionObject()
    vast.link_name = BORD_LINK
    vast.touch_links = [BORD_LINK]
    vast.object = bord_object(mesh)
    return vast


def maak_kleur(object_id, rgb):
    """Kleur (ObjectColor) voor een object in de planning scene."""
    kleur = ObjectColor()
    kleur.id = object_id
    kleur.color = ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=1.0)
    return kleur


def schijf_kleur(naam):
    """Kleur van schijf 'naam': de eerste 20 dammen de ene kleur, de rest de andere."""
    nummer = SCHIJF_IDS.index(naam) if naam in SCHIJF_IDS else 0
    return maak_kleur(naam, EERSTE_20_KLEUR if nummer < len(EERSTE_20) else TWEEDE_20_KLEUR)


def cilinder_object(naam, positie):
    vorm = SolidPrimitive()
    vorm.type = SolidPrimitive.CYLINDER
    vorm.dimensions = [CILINDER_HOOGTE, CILINDER_STRAAL]   # [hoogte, straal]

    voorwerp = CollisionObject()
    voorwerp.id = naam
    voorwerp.header.frame_id = WORLD_FRAME
    voorwerp.pose = maak_pose(positie, CILINDER_ROTATIE)
    voorwerp.primitives = [vorm]
    voorwerp.primitive_poses = [Pose()]
    voorwerp.primitive_poses[0].orientation.w = 1.0
    voorwerp.operation = CollisionObject.ADD
    return voorwerp



def namen_in_scene(node):
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    verzoek = GetPlanningScene.Request()
    verzoek.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    return [o.id for o in toekomst.result().scene.world.collision_objects]


def pas_scene_toe(node, scene):
    """Stuur een scene-wijziging naar MoveIt. De 'success' van de service is niet altijd
    betrouwbaar, dus de aanroeper controleert zelf het resultaat."""
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    client.wait_for_service()
    verzoek = ApplyPlanningScene.Request()
    verzoek.scene = scene
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    return toekomst.result() is not None and toekomst.result().success



def bord_losmaken_van_robot(node, log):
    """Is het bord al eerder vastgemaakt (bv. met de hand via Attach in RViz), dan wordt die
    oude versie eerst losgemaakt; daarna wordt het bord opnieuw vastgemaakt aan BORD_LINK."""
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    verzoek = GetPlanningScene.Request()
    verzoek.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)

    vastgemaakt = [a for a in toekomst.result().scene.robot_state.attached_collision_objects
                   if a.object.id == BORD_ID]
    if not vastgemaakt:
        return

    losmaken = []
    for a in vastgemaakt:
        log.info(f"'{BORD_ID}' was al vastgemaakt aan '{a.link_name}': wordt opnieuw vastgemaakt.")
        item = AttachedCollisionObject()
        item.link_name = a.link_name
        item.object.id = BORD_ID
        item.object.operation = CollisionObject.REMOVE
        losmaken.append(item)

    scene = PlanningScene()
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = losmaken
    pas_scene_toe(node, scene)


def toon_bord(node, log):
    """Lees het bord terug uit de planning scene en toon frame en positie (controle)."""
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    verzoek = GetPlanningScene.Request()
    verzoek.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                                     | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    scene = toekomst.result().scene

    for a in scene.robot_state.attached_collision_objects:
        if a.object.id == BORD_ID:
            p = a.object.pose.position
            log.info(f"Bord vastgemaakt aan link '{a.link_name}' "
                     f"(frame '{a.object.header.frame_id}'), "
                     f"positie ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")
            return
    log.error("Bord is niet vastgemaakt aan een link.")



def bouw_scene(node, log, mesh_opgegeven):
    """Zet het bord (vast aan BORD_LINK) en alle 40 dammen in de scene. True bij succes."""
    mesh_pad = zoek_mesh(mesh_opgegeven)
    if mesh_pad is None:
        log.error(f"'{MESH_NAAM}' niet gevonden in de container. Kopieer het bestand erheen "
                  f"(docker cp) of geef het pad mee met --mesh.")
        return False
    log.info(f"Mesh gevonden: {mesh_pad}")
    try:
        mesh = laad_mesh(mesh_pad, MESH_SCHAAL)
    except Exception as fout:
        log.error(f"Mesh inlezen mislukt ({mesh_pad}): {fout}")
        return False
    log.info(f"Mesh ingelezen: {len(mesh.vertices)} hoekpunten, {len(mesh.triangles)} driehoeken.")

    bord_losmaken_van_robot(node, log)   # eerdere (handmatige) attach opruimen

    weghalen = CollisionObject()
    weghalen.id = BORD_ID
    weghalen.operation = CollisionObject.REMOVE
    voorwerpen = [weghalen]
    POS.clear()
    LAAG.clear()
    OP_VAK.clear()
    for naam, vak in SCHIJVEN.items():
        col, rij = vak_naar_col_row(vak)
        x, y = col_row_naar_xy(col, rij)
        voorwerpen.append(cilinder_object(naam, (x, y, SCHIJF_Z)))
        POS[naam] = (x, y)
        LAAG[naam] = 0
        OP_VAK[(col, rij)] = naam
    log.info(f"{len(SCHIJVEN)} dammen worden geplaatst.")

    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = voorwerpen
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [bord_vast_object(mesh)]
    scene.object_colors = [maak_kleur(BORD_ID, BORD_KLEUR)] + [schijf_kleur(n) for n in SCHIJVEN]
    pas_scene_toe(node, scene)

    time.sleep(0.5)
    namen = namen_in_scene(node)
    ontbreekt = [n for n in SCHIJVEN if n not in namen]
    if ontbreekt:
        log.error(f"Ontbreekt in de planning scene: {ontbreekt}")
        return False
    toon_bord(node, log)
    log.info("Bord en dammen staan in de planning scene.")
    return True


def ruim_alles_op(node, log):
    """Verwijder het bord en alle dammen uit de scene (ook als ze aan een link vastzitten)."""
    ids = [BORD_ID] + SCHIJF_IDS

    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    verzoek = GetPlanningScene.Request()
    verzoek.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    vastgemaakt = [a for a in toekomst.result().scene.robot_state.attached_collision_objects
                   if a.object.id in ids]

    # 1. Vastgemaakte objecten eerst losmaken (ze komen dan terug in de wereld)
    if vastgemaakt:
        losmaken = []
        for a in vastgemaakt:
            log.info(f"'{a.object.id}' hangt aan '{a.link_name}': wordt losgemaakt.")
            item = AttachedCollisionObject()
            item.link_name = a.link_name
            item.object.id = a.object.id
            item.object.operation = CollisionObject.REMOVE
            losmaken.append(item)
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = losmaken
        pas_scene_toe(node, scene)

    # 2. Alles uit de wereld verwijderen
    verwijderen = []
    for naam in ids:
        oud = CollisionObject()
        oud.id = naam
        oud.operation = CollisionObject.REMOVE
        verwijderen.append(oud)
    scene2 = PlanningScene()
    scene2.is_diff = True
    scene2.world.collision_objects = verwijderen
    pas_scene_toe(node, scene2)

    # 3. Controle
    time.sleep(0.5)
    resterend = [naam for naam in namen_in_scene(node) if naam in ids]
    if resterend:
        log.error(f"Nog in de scene: {resterend}")
    else:
        log.info("Opgeruimd: het bord en alle dammen zijn verwijderd.")



# =====================================================================================
# Bewegen met MoveIt (uit dammen_totaal.py)
# =====================================================================================

def prim_height(prim):
    """Hoogte (z) van een box of rechtopstaande cilinder, of None voor andere vormen."""
    if prim.type == SolidPrimitive.BOX:
        return prim.dimensions[SolidPrimitive.BOX_Z]
    if prim.type == SolidPrimitive.CYLINDER:
        return prim.dimensions[SolidPrimitive.CYLINDER_HEIGHT]
    return None


def get_box(node):
    """Geeft (primitive, x, y, top_z) van het voorwerp uit de planning scene, of None."""
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)

    for obj in future.result().scene.world.collision_objects:
        if obj.id != BOX_ID:
            continue
        for prim, prim_pose in zip(obj.primitives, obj.primitive_poses):
            if prim_height(prim) is None:   # alleen box of cilinder
                continue
            x = obj.pose.position.x + prim_pose.position.x
            y = obj.pose.position.y + prim_pose.position.y
            z = obj.pose.position.z + prim_pose.position.z
            height = prim_height(prim)
            return prim, x, y, z + height / 2.0
    return None


def make_pose(x, y, z):
    """Doelpose voor de planner; z is in modelhoogte, Z_CORRECTIE tilt hem naar de echte hoogte."""
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z + Z_CORRECTIE
    pose.orientation.x = 1.0   # tool naar beneden
    pose.orientation.w = 0.0
    return pose


def plan_and_execute(node, plan_client, request, execute_client):
    """Plant en voert uit. Meldt apart of het PLANNEN of het UITVOEREN mislukte."""
    log = node.get_logger()
    future = plan_client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    if future.result() is None or not future.result().success:
        log.warn("PLANNEN mislukt (geen pad gevonden: buiten bereik, botsing of ongeldige startstand).")
        return False
    exec_req = PlanExec.Request()
    exec_req.wait = True
    future = execute_client.call_async(exec_req)
    rclpy.spin_until_future_complete(node, future)
    if future.result() is None or not getattr(future.result(), "success", True):
        log.warn("UITVOEREN mislukt (plan is gelukt, maar de arm voerde het niet uit: controleer "
                 "/xarm/robot_states op mode 1, state 0 of 2 en err 0, en de controller).")
        return False
    return True


def zet_snelheid(node, log, schaal):
    """Stelt de snelheidsfactor van de rechte lijnen in via de planner-parameter 'velocity_scale'
    (zoals simple_move_velocity.py). True bij succes. Zonder gepatchte planner (parameter ontbreekt)
    geeft dit een waarschuwing en blijft de standaardsnelheid van de planner gelden."""
    if not 0.0 < schaal <= 1.0:
        raise ValueError("De snelheidsfactor moet in (0, 1] liggen.")
    client = node.create_client(SetParameters, "/xarm_planner_node/set_parameters")
    if not client.wait_for_service(timeout_sec=5.0):
        log.warn("Parameterservice van /xarm_planner_node niet gevonden: snelheid niet ingesteld.")
        return False
    verzoek = SetParameters.Request(parameters=[
        Parameter("velocity_scale", value=float(schaal)).to_parameter_msg()])
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst, timeout_sec=5.0)
    resultaat = toekomst.result()
    if resultaat is None or not resultaat.results[0].successful:
        reden = resultaat.results[0].reason if resultaat is not None else "geen antwoord"
        log.warn(f"Snelheid niet ingesteld ({reden}). Bouw het image opnieuw met de velocity-patch.")
        return False
    log.info(f"Snelheid van de rechte lijnen ingesteld op velocity_scale = {schaal:.2f}.")
    return True


def straight_to(node, straight, execute, pose):
    req = PlanSingleStraight.Request()
    req.target = pose
    return plan_and_execute(node, straight, req, execute)


def go_to(node, log, straight, pose_plan, execute, x, y, tool_z):
    """Ga met de tool (naar beneden) naar x, y, tool_z: eerst rechte lijn, anders via tussenpunt."""
    target = make_pose(x, y, tool_z)
    if straight_to(node, straight, execute, target):
        return True

    log.warn("Rechte lijn mislukt, via tussenpunt hoger boven het doel...")
    preq = PlanPose.Request()
    preq.target = make_pose(x, y, tool_z + APPROACH_EXTRA)
    if not plan_and_execute(node, pose_plan, preq, execute):
        log.error("Planning naar het tussenpunt mislukt (buiten bereik of botsing).")
        return False
    if not straight_to(node, straight, execute, target):
        log.error("Rechte lijn naar beneden mislukt.")
        return False
    return True


def apply_scene(node, scene):
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    client.wait_for_service()
    req = ApplyPlanningScene.Request()
    req.scene = scene
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    return future.result() is not None and future.result().success


def get_other_object_ids(node):
    """Namen van alle andere objecten in de scene (bv. het damboard), zonder het voorwerp."""
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    req = GetPlanningScene.Request()
    req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES
                                 | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    scene = future.result().scene
    namen = [o.id for o in scene.world.collision_objects]
    # ook objecten die aan een link vastzitten (bv. het bord, vastgemaakt aan 'world')
    namen += [a.object.id for a in scene.robot_state.attached_collision_objects]
    return [naam for naam in namen if naam != BOX_ID]


def is_attached(node):
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    attached = future.result().scene.robot_state.attached_collision_objects
    return any(a.object.id == BOX_ID for a in attached)


def attach_box(node, prim, height):
    """Verwijder het voorwerp uit de wereld en hang het aan de end-effector."""
    # De schijf hangt aan link_tcp (de vingertoppen). De vingertoppen staan CLEARANCE boven
    # de schijf min GRIJP_DIEPTE, dus het middelpunt ligt op tcp-z = CLEARANCE - GRIJP_DIEPTE
    # + halve hoogte. (TCP_OFFSET hoort hier niet: dat verschuift alleen het doel van de planner.)
    rel = Pose()
    rel.position.z = CLEARANCE - GRIJP_DIEPTE + height / 2.0
    rel.orientation.x = 1.0
    rel.orientation.w = 0.0

    attached = AttachedCollisionObject()
    attached.link_name = EEF_LINK
    # Het voorwerp mag de robotlinks én de andere objecten (het damboard) raken, anders
    # ziet MoveIt een botsing zodra het eraan hangt en mislukt de planning.
    attached.touch_links = TOUCH_LINKS + get_other_object_ids(node)
    attached.object.id = BOX_ID
    attached.object.header.frame_id = EEF_LINK
    attached.object.primitives = [prim]
    attached.object.primitive_poses = [rel]
    attached.object.operation = CollisionObject.ADD

    remove = CollisionObject()
    remove.id = BOX_ID
    remove.operation = CollisionObject.REMOVE

    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = [remove]
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [attached]
    scene.object_colors = [schijf_kleur(BOX_ID)]   # kleur behouden terwijl hij aan de gripper hangt

    # De 'success' van de service is hier niet betrouwbaar (geeft soms False terwijl
    # het attachen wel lukt), dus controleer zelf of het voorwerp echt geattacht is.
    apply_scene(node, scene)
    return is_attached(node)


def sta_botsing_toe(node, naam, links):
    """Sta in de botsingsmatrix (ACM) aanraking toe tussen object 'naam' en de gegeven links."""
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    verzoek = GetPlanningScene.Request()
    verzoek.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    acm = toekomst.result().scene.allowed_collision_matrix

    bestaand = list(acm.entry_names)
    alle = bestaand + [n for n in [naam] + list(links) if n not in bestaand]
    tabel = {a: {b: False for b in alle} for a in alle}
    for i, a in enumerate(bestaand):
        for j, b in enumerate(bestaand):
            tabel[a][b] = bool(acm.entry_values[i].enabled[j])
    for link in links:
        tabel[naam][link] = True
        tabel[link][naam] = True

    nieuw = AllowedCollisionMatrix()
    nieuw.entry_names = alle
    nieuw.entry_values = [AllowedCollisionEntry(enabled=[tabel[a][b] for b in alle]) for a in alle]
    scene = PlanningScene()
    scene.is_diff = True
    scene.allowed_collision_matrix = nieuw
    apply_scene(node, scene)


def detach_and_place(node, prim, x, y, z):
    """Detach het voorwerp en zet het in de wereld met het middelpunt op x, y, z (recht, geen rotatie)."""
    attached = AttachedCollisionObject()
    attached.link_name = EEF_LINK
    attached.object.id = BOX_ID
    attached.object.operation = CollisionObject.REMOVE

    scene = PlanningScene()
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [attached]
    apply_scene(node, scene)
    if is_attached(node):
        return False

    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z
    pose.orientation.w = 1.0

    placed = CollisionObject()
    placed.id = BOX_ID
    placed.header.frame_id = WORLD_FRAME
    placed.primitives = [prim]
    placed.primitive_poses = [pose]
    placed.operation = CollisionObject.ADD

    scene2 = PlanningScene()
    scene2.is_diff = True
    scene2.world.collision_objects = [placed]
    scene2.object_colors = [schijf_kleur(BOX_ID)]   # kleur behouden na het neerzetten
    apply_scene(node, scene2)
    # De losse schijf staat tussen de vingers: sta die aanraking toe, anders staat de arm "in botsing"
    # en weigert MoveIt de volgende beweging (bv. naar home).
    sta_botsing_toe(node, BOX_ID, TOUCH_LINKS)
    return True



def reis_hoogte():
    """z van de vingertoppen tijdens het verplaatsen (en in home), boven alle dammen op het bord."""
    return (SCHIJF_Z + CILINDER_HOOGTE / 2.0 + CLEARANCE + TCP_OFFSET - GRIJP_DIEPTE + OPTILLEN)



_TF_BUFFER = None
_TF_LUISTERAAR = None


def huidige_tcp(node, timeout=2.0):
    """Huidige positie (x, y, z in m) van link_tcp in BASIS_FRAME, of None als TF niet te lezen is."""
    global _TF_BUFFER, _TF_LUISTERAAR
    if _TF_BUFFER is None:
        _TF_BUFFER = Buffer()
        _TF_LUISTERAAR = TransformListener(_TF_BUFFER, node)   # referentie bewaren
    einde = time.time() + timeout
    while time.time() < einde:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = _TF_BUFFER.lookup_transform(BASIS_FRAME, "link_tcp", Time()).transform.translation
            return t.x, t.y, t.z - Z_CORRECTIE   # terug naar modelhoogte (zoals make_pose ze gebruikt)
        except Exception:
            pass
    return None


def ga_naar_home(node, log, execute, alleen_als_nodig=True):
    """Arm naar de home-positie, tenzij hij daar al staat (alleen_als_nodig=True).
    Standaard: boven het midden van het bord; of naar HOME_JOINTS als die is ingesteld."""
    if HOME_JOINTS is None:
        # Met de gripper (172 mm) zou alle gewrichten 0 de vingertoppen onder het bord brengen,
        # dus ga naar een veilig punt boven het bord (tool naar beneden).
        # zelfde hoogte als tijdens het verplaatsen van een schijf (reis_z in verplaats())
        home_z = reis_hoogte()
        home_pose = make_pose(HOME_XY[0], HOME_XY[1], home_z)
        huidig = huidige_tcp(node)
        if (alleen_als_nodig and huidig is not None
                and math.dist(huidig, (HOME_XY[0], HOME_XY[1], home_z)) < HOME_TOLERANTIE):
            log.info("Arm staat al in de home-positie.")
            return True
        straight = node.create_client(PlanSingleStraight, "/xarm_straight_plan")
        straight.wait_for_service()
        # Eerst recht omhoog tot de home-hoogte (gripper uit de schijven), dan pas zijwaarts
        if huidig is not None and huidig[2] < home_z - HOME_TOLERANTIE:
            log.info(f"Eerst recht omhoog naar z={home_z * 1000:.0f} mm...")
            if not straight_to(node, straight, execute, make_pose(huidig[0], huidig[1], home_z)):
                log.warn("Recht omhoog mislukt: toch verder naar home.")
        log.info(f"Terug naar de home-positie (midden bord, z={home_z * 1000:.0f} mm, rechte lijn)...")
        if straight_to(node, straight, execute, home_pose):
            log.info("Arm staat in de home-positie.")
            return True
        # Lukt een rechte lijn niet (bv. door de stand van de arm), dan gewoon via een gewrichtsplan
        log.warn("Rechte lijn naar home mislukt, nu via een gewrichtsplan...")
        pose_plan = node.create_client(PlanPose, "/xarm_pose_plan")
        pose_plan.wait_for_service()
        verzoek = PlanPose.Request()
        verzoek.target = home_pose
        if plan_and_execute(node, pose_plan, verzoek, execute):
            log.info("Arm staat in de home-positie.")
            return True
        log.error("Planning naar de home-positie mislukt.")
        return False
    thuis = HOME_JOINTS

    joint = node.create_client(PlanJoint, "/xarm_joint_plan")
    joint.wait_for_service()
    jreq = PlanJoint.Request()
    jreq.target = [float(j) for j in thuis]
    log.info("Terug naar de home-positie...")
    if plan_and_execute(node, joint, jreq, execute):
        log.info("Arm staat in de home-positie.")
        return True
    log.error("Planning naar de home-positie mislukt.")
    return False


def bepaal_tip(node, log, pose_plan, execute):
    """Controleer welke link de planner als doel gebruikt (link_eef of link_tcp) en stel
    TCP_OFFSET in. Beweegt de arm eenmalig naar een hoog testpunt boven het bord."""
    global TCP_OFFSET
    test_z = 0.30
    verzoek = PlanPose.Request()
    verzoek.target = make_pose(0.40, 0.0, test_z)
    log.info("Controle: welke link volgt de planner (flens of vingertoppen)?")
    if not plan_and_execute(node, pose_plan, verzoek, execute):
        log.warn(f"Testpunt niet bereikt: TCP_OFFSET blijft {TCP_OFFSET:.3f} m.")
        return False

    buffer = Buffer()
    luisteraar = TransformListener(buffer, node)   # vult de buffer zolang we spinnen
    einde = time.time() + 3.0
    z_tcp = z_eef = None
    while time.time() < einde and (z_tcp is None or z_eef is None):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            z_tcp = buffer.lookup_transform(BASIS_FRAME, "link_tcp", Time()).transform.translation.z
            z_eef = buffer.lookup_transform(BASIS_FRAME, "link_eef", Time()).transform.translation.z
        except Exception:
            pass
    if z_tcp is None or z_eef is None:
        log.warn(f"TF niet gelezen: TCP_OFFSET blijft {TCP_OFFSET:.3f} m.")
        return False

    test_z += Z_CORRECTIE   # make_pose heeft de correctie al toegevoegd aan het doel
    log.info(f"Testpunt z={test_z:.3f}: link_tcp z={z_tcp:.3f}, link_eef z={z_eef:.3f}")
    if abs(z_tcp - test_z) < 0.01:
        TCP_OFFSET = 0.0
        log.info("De planner volgt link_tcp (vingertoppen): TCP_OFFSET = 0.")
    elif abs(z_eef - test_z) < 0.01:
        TCP_OFFSET = abs(z_eef - z_tcp)
        log.info(f"De planner volgt link_eef (flens): TCP_OFFSET = {TCP_OFFSET:.3f} m.")
    else:
        log.warn(f"Geen van beide links op het testpunt: TCP_OFFSET blijft {TCP_OFFSET:.3f} m.")
        return False
    return True





# =====================================================================================
# Gripper (G2) via een ROS-service van de xArm-driver
# =====================================================================================

GRIPPER = {"client": None, "velden": None, "naam": None, "actie": None, "planner": None}


def _vul_verzoek(verzoek, waarden):
    """Vult de velden van een service-verzoek in (op naam), met het juiste type per veld."""
    for veld, soort in verzoek.get_fields_and_field_types().items():
        if veld not in waarden:
            continue
        waarde = waarden[veld]
        if soort.startswith("float") or soort.startswith("double"):
            waarde = float(waarde)
        elif soort.startswith("int") or soort.startswith("uint"):
            waarde = int(waarde)
        elif soort.startswith("bool"):
            waarde = bool(waarde)
        setattr(verzoek, veld, waarde)


def _roep_service_aan(node, naam, type_naam, waarden, timeout=15.0):
    """Roept een willekeurige service aan en geeft het antwoord terug (of None)."""
    from rosidl_runtime_py.utilities import get_service
    soort = get_service(type_naam)
    client = node.create_client(soort, naam)
    if not client.wait_for_service(timeout_sec=3.0):
        return None
    verzoek = soort.Request()
    _vul_verzoek(verzoek, waarden)
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst, timeout_sec=timeout)
    return toekomst.result()


def _zoek_service(node, eindigt_op):
    for naam, soorten in node.get_service_names_and_types():
        if naam.lower().endswith(eindigt_op) and soorten:
            return naam, soorten[0]
    return None


def ros_actienamen(node):
    """Lijst van (actienaam, types) die op dit moment in ROS bestaan."""
    try:
        from rclpy.action import get_action_names_and_types
        return get_action_names_and_types(node)
    except Exception:
        return []


def gripper_voorbereiden(node, log):
    """Zoekt de gripper: eerst de GripperCommand-actie van de controller, anders een service van de xArm-driver.
    True als er een gripper gevonden is."""
    if GRIPPER_VIA == "planner":
        plan_client = node.create_client(PlanJoint, GRIPPER_PLAN_SERVICE)
        exec_client = node.create_client(PlanExec, GRIPPER_EXEC_SERVICE)
        if plan_client.wait_for_service(timeout_sec=3.0) and exec_client.wait_for_service(timeout_sec=3.0):
            GRIPPER["planner"] = (plan_client, exec_client)
            log.info(f"Gripper via MoveIt: {GRIPPER_PLAN_SERVICE} + {GRIPPER_EXEC_SERVICE}")
            gripper_naar(node, log, GRIPPER_OPEN)
            return True
        log.warn(f"{GRIPPER_PLAN_SERVICE} / {GRIPPER_EXEC_SERVICE} niet gevonden: ik probeer de gripper-actie.")
    client = ActionClient(node, GripperCommand, GRIPPER_ACTIE)
    if client.wait_for_server(timeout_sec=3.0):
        GRIPPER["actie"] = client
        log.info(f"Gripper-actie: {GRIPPER_ACTIE}")
        gripper_naar(node, log, GRIPPER_OPEN)
        return True
    gripper_acties = [n for n, _ in ros_actienamen(node) if "grip" in n.lower()]
    log.warn(f"Gripper-actie {GRIPPER_ACTIE} niet gevonden (acties met 'grip': {gripper_acties or 'geen'}); "
             "ik probeer een gripper-service.")
    gevonden = _zoek_service(node, "gripper_move") or _zoek_service(node, "set_gripper_position")
    if gevonden is None:
        gripper_namen = [n for n, _ in node.get_service_names_and_types() if "grip" in n.lower()]
        log.warn("Geen gripper-service gevonden: alleen attach in de scene (simulatie). "
                 f"Services met 'grip' in de naam: {gripper_namen or 'geen'}")
        return False
    GRIPPER["naam"], GRIPPER["type"] = gevonden
    log.info(f"Gripper-service: {gevonden[0]} ({gevonden[1]})")
    for achtervoegsel, waarden in (("set_gripper_enable", {"data": 1}),
                                   ("set_gripper_mode", {"data": 0}),
                                   ("set_gripper_speed", {"data": GRIPPER_SNELHEID})):
        dienst = _zoek_service(node, achtervoegsel)
        if dienst is not None:
            try:
                _roep_service_aan(node, dienst[0], dienst[1], waarden)
            except Exception as fout:
                log.warn(f"{dienst[0]} mislukt: {fout}")
    gripper_naar(node, log, GRIPPER_OPEN)
    return True


def gripper_via_planner(node, log, positie):
    """Beweegt de gripper puur met MoveIt: een gewrichtsplan voor drive_joint en dan uitvoeren.
    Een gripper die om een schijf sluit blijft stilstaan voor hij zijn doel bereikt; MoveIt meldt dan
    dat de uitvoering niet geheel gelukt is. Bij DICHT is dat normaal en telt het als gelukt."""
    plan_client, exec_client = GRIPPER["planner"]
    rad = GRIPPER_JOINT_MAX * (1.0 - float(positie) / GRIPPER_SDK_MAX)
    rad = min(max(rad, 0.0), GRIPPER_JOINT_MAX)
    sluiten = float(positie) < GRIPPER_SDK_MAX / 2.0
    verzoek = PlanJoint.Request()
    verzoek.target = [float(rad)]
    toekomst = plan_client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst, timeout_sec=GRIPPER_PLAN_TIMEOUT_SEC)
    if toekomst.result() is None or not toekomst.result().success:
        log.warn(f"Gripper PLANNEN mislukt (drive_joint -> {rad:.2f} rad). Staat de schijf tegen de vingers "
                 "zonder dat hij geattacht is, of staat de gripper al in botsing?")
        return False
    uitvoer = PlanExec.Request()
    uitvoer.wait = True
    toekomst = exec_client.call_async(uitvoer)
    rclpy.spin_until_future_complete(node, toekomst, timeout_sec=GRIPPER_PLAN_TIMEOUT_SEC)
    time.sleep(GRIPPER_WACHT_SEC)
    gelukt = toekomst.result() is not None and getattr(toekomst.result(), "success", True)
    if not gelukt:
        if sluiten:
            log.info("Gripper sloot niet tot het doel (er zit waarschijnlijk een schijf tussen): dat is goed.")
            return True
        log.warn("Gripper UITVOEREN mislukt (controller actief? arm op mode 1, err 0?).")
        return False
    return True


def gripper_via_actie(node, log, positie):
    """Stuurt de gripper met de GripperCommand-actie. Een gripper die om een schijf dicht gaat blijft stilstaan
    voordat hij zijn doel bereikt: dat telt als gelukt zolang het doel is geaccepteerd."""
    rad = GRIPPER_JOINT_MAX * (1.0 - float(positie) / GRIPPER_SDK_MAX)
    rad = min(max(rad, 0.0), GRIPPER_JOINT_MAX)
    doel = GripperCommand.Goal()
    doel.command.position = float(rad)
    doel.command.max_effort = float(GRIPPER_MAX_KRACHT)
    toekomst = GRIPPER["actie"].send_goal_async(doel)
    rclpy.spin_until_future_complete(node, toekomst, timeout_sec=GRIPPER_ACTIE_TIMEOUT_SEC)
    greep = toekomst.result()
    if greep is None or not greep.accepted:
        log.error("Gripper-actie niet geaccepteerd (controller niet actief?).")
        return False
    uitkomst = greep.get_result_async()
    rclpy.spin_until_future_complete(node, uitkomst, timeout_sec=GRIPPER_ACTIE_TIMEOUT_SEC)
    time.sleep(GRIPPER_WACHT_SEC)
    return True


def gripper_naar(node, log, positie):
    """Gripper naar 'positie' (SDK-waarde: GRIPPER_DICHT of GRIPPER_OPEN). Doet niets zonder gripper."""
    if GRIPPER.get("planner") is not None:
        return gripper_via_planner(node, log, positie)
    if GRIPPER.get("actie") is not None:
        return gripper_via_actie(node, log, positie)
    if GRIPPER.get("naam") is None:
        return True
    antwoord = _roep_service_aan(node, GRIPPER["naam"], GRIPPER["type"],
                                 {"pos": positie, "pulse_pos": positie, "target_pulse": positie,
                                  "position": positie, "wait": True, "timeout": 10.0})
    time.sleep(GRIPPER_WACHT_SEC)
    if antwoord is None:
        log.error("Gripper-service gaf geen antwoord.")
        return False
    ret = getattr(antwoord, "ret", 0)
    if ret not in (0, None):
        log.warn(f"Gripper gaf code {ret}.")
        return False
    return True


# =====================================================================================
# Een schijf verplaatsen met MoveIt
# =====================================================================================

POS = {}      # naam -> (x, y) in meter: waar elke schijf staat
LAAG = {}     # naam -> laag in een stapel naast het bord (0 = onderaan / op het bord)
OP_VAK = {}   # (kolom, rij) -> naam van de schijf die op dat bordvak staat


def verplaats_schijf(node, log, naam, doel_x, doel_y, doel_laag=0, extra_pak_diepte=0.0):
    """Schijf 'naam' oppakken, optillen, naar (doel_x, doel_y) brengen, zakken en loslaten.

    True  = gelukt.
    None  = niet uitgevoerd, er is niets vastgemaakt (je kunt doorgaan).
    False = echte fout (de schijf kan nog aan de arm vastzitten)."""
    global BOX_ID
    straight = PLAN_CLIENTS["straight"]
    pose_plan = PLAN_CLIENTS["pose"]
    execute = PLAN_CLIENTS["execute"]
    BOX_ID = naam
    log.info(f"Schijf '{naam}' naar x={doel_x * 1000:.1f} mm, y={doel_y * 1000:.1f} mm (laag {doel_laag + 1}).")

    voorwerp = get_box(node)
    if voorwerp is None:
        log.warn(f"'{naam}' niet gevonden in de planning scene.")
        return None
    prim, x, y, top_z = voorwerp
    hoogte = prim_height(prim)
    pak_z = top_z + CLEARANCE + TCP_OFFSET - GRIJP_DIEPTE - extra_pak_diepte
    midden_z = top_z - hoogte / 2.0
    eind_midden_z = midden_z_op(doel_x, doel_y, hoogte, doel_laag)
    loslaat_hoger = LOSLAAT_HOGER_BORD if op_bord(doel_x, doel_y) else LOSLAAT_HOGER_KANT
    pak_z_eind = pak_z + extra_pak_diepte + (eind_midden_z - midden_z) + loslaat_hoger

    reis_z_van = max(reis_hoogte(), pak_z + 0.03)
    reis_z_naar = max(reis_hoogte(), pak_z_eind + 0.03)

    # Naar boven de schijf (op reishoogte), dan recht naar beneden
    huidig = huidige_tcp(node)
    if huidig is not None and huidig[2] < reis_z_van - HOME_TOLERANTIE:
        log.info("Eerst recht omhoog naar reishoogte...")
        if not straight_to(node, straight, execute, make_pose(huidig[0], huidig[1], reis_z_van)):
            log.warn("Recht omhoog mislukt: toch verder.")
    if not go_to(node, log, straight, pose_plan, execute, x, y, reis_z_van):
        huidig = huidige_tcp(node)
        log.warn("Kan niet boven de schijf komen; niets vastgemaakt. "
                 f"Doel: x={x * 1000:.0f}, y={y * 1000:.0f}, z={reis_z_van * 1000:.0f} mm. "
                 + (f"Arm staat op x={huidig[0] * 1000:.0f}, y={huidig[1] * 1000:.0f}, z={huidig[2] * 1000:.0f} mm."
                    if huidig else "Positie van de arm onbekend (TF)."))
        return None
    if not straight_to(node, straight, execute, make_pose(x, y, pak_z)):
        log.warn("Recht omlaag naar de schijf mislukt (te diep? verlaag GRIJP_DIEPTE); niets vastgemaakt.")
        return None

    # Eerst de schijf in de scene aan de gripper hangen (dan botst hij niet met de vingers), dan de gripper dicht
    if not attach_box(node, prim, hoogte):
        log.error("Attach mislukt: voorwerp niet als geattacht gevonden in de planning scene.")
        return False
    if not gripper_naar(node, log, GRIPPER_DICHT):
        log.error("Gripper dicht mislukt: schijf weer losmaken in de scene en doorgaan zonder zet.")
        gripper_naar(node, log, GRIPPER_OPEN)
        detach_and_place(node, prim, x, y, midden_z)
        return False

    # Optillen, rechte lijn naar het doel, zakken
    if not straight_to(node, straight, execute, make_pose(x, y, reis_z_naar)):
        log.error("Recht omhoog optillen mislukt. Voorwerp blijft geattacht.")
        return False
    if TRAVEL_Y is not None:
        if not go_to(node, log, straight, pose_plan, execute, doel_x, TRAVEL_Y, reis_z_naar):
            log.error("Tussenpunt niet bereikt. Voorwerp blijft geattacht.")
            return False
    if not go_to(node, log, straight, pose_plan, execute, doel_x, doel_y, reis_z_naar):
        log.error("Eindpositie niet bereikt. Voorwerp blijft geattacht.")
        return False
    if not straight_to(node, straight, execute, make_pose(doel_x, doel_y, pak_z_eind)):
        log.error("Recht omlaag zakken mislukt. Voorwerp blijft geattacht.")
        return False

    # Eerst de gripper open, dan pas detachen en in de wereld zetten
    gripper_naar(node, log, GRIPPER_OPEN)
    if not detach_and_place(node, prim, doel_x, doel_y, eind_midden_z):
        log.error("Detachen mislukt.")
        return False
    POS[naam] = (doel_x, doel_y)
    LAAG[naam] = doel_laag
    return True


# =====================================================================================
# Zetten uitvoeren
# =====================================================================================

afgelegd = {True: 0, False: 0}   # aantal geslagen witte (True) en zwarte (False) stukken naast het bord


def afleg_rij_y():
    """Y (m) van de rij geslagen stukken naast het bord: voorbij de buitenste kolom."""
    ys = [col_row_naar_xy(0, 0)[1], col_row_naar_xy(9, 9)[1]]
    if AFLEG_NEGATIEVE_Y:
        return min(ys) - AFLEG_AFSTAND_MM / 1000.0
    return max(ys) + AFLEG_AFSTAND_MM / 1000.0


def afleg_rij_x(n):
    xs = [col_row_naar_xy(0, 0)[0], col_row_naar_xy(9, 9)[0]]
    return min(xs) + AFLEG_START_X_MM / 1000.0 + (n % 10) * AFLEG_STAP_X_MM / 1000.0


def afleg_positie():
    """Plek (x, y in m) en laag naast het bord voor het volgende geslagen stuk: alle stukken aan dezelfde
    kant, 10 op een rij; stuk 11-20 komt bovenop stuk 1-10 (laag 1), enz."""
    n = afgelegd[True] + afgelegd[False]
    return afleg_rij_x(n), afleg_rij_y(), n // 10


def execute_board_move(node, log, van_cr, naar_cr, geslagen_cr):
    """Verplaatst eerst het aanvallende stuk en haalt daarna de geslagen stukken van het bord.
    True = gelukt, None = zet niet uitgevoerd (er is niets veranderd). Bij een echte fout: RuntimeError."""
    naam = OP_VAK.get(van_cr)
    if naam is None:
        log.warn(f"Geen schijf gevonden op {format_sq(*van_cr)}.")
        return None
    doel_x, doel_y = col_row_naar_xy(*naar_cr)
    print(f"  Damstuk verplaatsen van {format_sq(*van_cr)} naar {format_sq(*naar_cr)}...")
    resultaat = verplaats_schijf(node, log, naam, doel_x, doel_y)
    if resultaat is False:
        raise RuntimeError("Fout bij het verplaatsen: de schijf kan nog aan de arm vastzitten.")
    if resultaat is None:
        return None
    del OP_VAK[van_cr]
    OP_VAK[naar_cr] = naam

    for cap_col, cap_row, wit in geslagen_cr:
        cap_naam = OP_VAK.get((cap_col, cap_row))
        if cap_naam is None:
            continue
        drop_x, drop_y, laag = afleg_positie()
        print(f"  Geslagen stuk op {format_sq(cap_col, cap_row)} weghalen "
              f"-> naast bord (X={drop_x * 1000:.0f} mm, Y={drop_y * 1000:.0f} mm, laag {laag + 1})...")
        res = verplaats_schijf(node, log, cap_naam, drop_x, drop_y, laag)
        if res is False:
            raise RuntimeError("Fout bij het weghalen van een geslagen stuk.")
        if res is None:
            print("  WAARSCHUWING: geslagen stuk niet weggehaald. Haal het handmatig van het bord.")
            continue
        afgelegd[wit] += 1
        del OP_VAK[(cap_col, cap_row)]
    return True


# =====================================================================================
# Terugzetten (s)
# =====================================================================================

def schijf_op_plek(xy, behalve=None):
    """Naam van de schijf die op (x, y) m staat, of None als de plek vrij is."""
    for naam, pos in POS.items():
        if naam != behalve and math.dist(pos, xy) < BEZET_TOLERANTIE:
            return naam
    return None


def vrije_parkeerplek():
    """Eerste vrije plek aan de kant tegenover de geslagen stukken, om een schijf tijdelijk neer te zetten."""
    ys = [col_row_naar_xy(0, 0)[1], col_row_naar_xy(9, 9)[1]]
    n = 0
    while True:
        x = afleg_rij_x(n)
        extra = (n // 10) * AFLEG_RIJ_STAP_Y_MM / 1000.0
        if AFLEG_NEGATIEVE_Y:
            y = max(ys) + AFLEG_AFSTAND_MM / 1000.0 + extra
        else:
            y = min(ys) - AFLEG_AFSTAND_MM / 1000.0 - extra
        if schijf_op_plek((x, y)) is None:
            return x, y
        n += 1


def ligt_iets_bovenop(naam):
    """True als er een schijf bovenop 'naam' ligt (zelfde plek, hogere laag): die moet eerst weg."""
    pos = POS[naam]
    laag = LAAG.get(naam, 0)
    return any(a != naam and math.dist(POS[a], pos) < 0.001 and LAAG.get(a, 0) > laag for a in POS)


def schijf_groep(naam):
    """0 = schijven van de eerste 20 (rijen 1-4), 1 = schijven van de tweede 20 (rijen 7-10): gelijke kleur."""
    return 0 if SCHIJF_IDS.index(naam) < len(EERSTE_20) else 1


def startplekken_van_groep(groep):
    """Alle beginplekken (x, y in m) van één kleur."""
    return [col_row_naar_xy(*vak_naar_col_row(vak)) for naam, vak in SCHIJVEN.items()
            if schijf_groep(naam) == groep]


def staat_op_plek_van_eigen_kleur(naam):
    """True als de schijf op een beginplek van zijn eigen kleur staat (ook als het niet zijn eigen vak is)."""
    pos = POS.get(naam)
    return pos is not None and any(math.dist(pos, p) <= 0.001 for p in startplekken_van_groep(schijf_groep(naam)))


def vrije_startplekken(groep, vanaf_xy):
    """Vrije beginplekken van een kleur, de dichtstbijzijnde bij vanaf_xy eerst."""
    vrij = [p for p in startplekken_van_groep(groep) if schijf_op_plek(p) is None]
    return sorted(vrij, key=lambda p: math.dist(p, vanaf_xy))


def reset_schijven_naar_start(node, log, bord, game):
    """Brengt alle schijven terug naar een beginplek van hun eigen kleur.
    Een schijf die al op een beginplek van dezelfde kleur staat blijft staan (gelijke kleuren zijn verwisselbaar);
    staat er een schijf van de andere kleur op een beginplek, dan wordt die eerst weggehaald.
    Van een stapel wordt altijd de bovenste schijf eerst gepakt."""
    print("Bezig met alle schijven terugzetten naar de startpositie...")
    mislukt = set()

    def verplaats(naam, doel):
        res = verplaats_schijf(node, log, naam, doel[0], doel[1], 0, RESET_EXTRA_PAK_DIEPTE)
        if res is False:
            raise RuntimeError("Fout bij het terugzetten: de schijf kan nog aan de arm vastzitten.")
        return res is True

    for _ in range(300):   # veiligheidsgrens
        loos = [n for n in SCHIJVEN if not staat_op_plek_van_eigen_kleur(n) and n not in mislukt
                and not ligt_iets_bovenop(n)]
        if not loos:
            break

        # 1. een losse schijf waarvoor een vrije beginplek van zijn kleur bestaat
        gekozen = None
        for naam in loos:
            eigen_vak = col_row_naar_xy(*vak_naar_col_row(SCHIJVEN[naam]))
            vrij = vrije_startplekken(schijf_groep(naam), POS[naam])
            if eigen_vak in vrij:
                vrij.remove(eigen_vak)
                vrij.insert(0, eigen_vak)   # eigen vak heeft de voorkeur
            if vrij:
                gekozen = (naam, vrij[0])
                break
        if gekozen is not None:
            naam, doel = gekozen
            print(f"  {naam} terug naar een beginplek (X={doel[0] * 1000:.0f} mm, Y={doel[1] * 1000:.0f} mm)...")
            if not verplaats(naam, doel):
                print(f"  WAARSCHUWING: {naam} kon niet worden teruggezet.")
                mislukt.add(naam)
            continue

        # 2. alle plekken van die kleur zijn bezet: haal een schijf van de andere kleur weg
        naam = loos[0]
        blokkeerders = [b for b in (schijf_op_plek(p) for p in startplekken_van_groep(schijf_groep(naam)))
                        if b is not None and schijf_groep(b) != schijf_groep(naam)]
        if not blokkeerders:
            print(f"  WAARSCHUWING: geen plek gevonden voor {naam}.")
            mislukt.add(naam)
            continue
        b = blokkeerders[0]
        vrij = vrije_startplekken(schijf_groep(b), POS[b])
        if vrij:
            doel = vrij[0]
            print(f"  {b} staat in de weg: naar een vrije beginplek van zijn eigen kleur...")
        else:
            doel = vrije_parkeerplek()
            print(f"  {b} staat in de weg: tijdelijk opzij...")
        if not verplaats(b, doel):
            print(f"  WAARSCHUWING: {b} kon niet worden weggehaald.")
            mislukt.add(b)

    # administratie opnieuw opbouwen: welke schijf staat op welk vak
    OP_VAK.clear()
    for vak in SCHIJVEN.values():
        col, rij = vak_naar_col_row(vak)
        naam = schijf_op_plek(col_row_naar_xy(col, rij))
        if naam is not None:
            OP_VAK[(col, rij)] = naam

    afgelegd[True] = 0
    afgelegd[False] = 0
    bord.board_reset()
    game.reset_game()
    if GA_NAAR_HOME_NA_ZET:
        ga_naar_home(node, log, PLAN_CLIENTS["execute"])
    log.info("Alle schijven zijn teruggezet naar de startpositie.")


def get_captured_squares(old_matrix, new_matrix, from_grc, to_grc):
    """Alle geslagen vakken tussen oude en nieuwe bordtoestand (ook meerslag): lijst (kol, rij, is_wit)."""
    captured = []
    for r in range(10):
        for c in range(10):
            if (r, c) == from_grc or (r, c) == to_grc:
                continue
            if old_matrix[r][c] != 0 and new_matrix[r][c] == 0:
                col, rij = game_to_ros_col_row(r, c)
                captured.append((col, rij, old_matrix[r][c] > 0))
    return captured


# =====================================================================================
# Spel
# =====================================================================================

def vraag_spelmodus():
    """1 = mens (wit) tegen AI (zwart), 2 = twee personen, 3 = AI tegen AI."""
    print("\nHoeveel spelers?")
    print("  1 = jij (wit) tegen de AI (zwart)")
    print("  2 = twee personen: jullie kiezen alle zetten zelf (wit begint)")
    print("  3 = AI tegen AI")
    while True:
        try:
            keuze = input("Keuze (1/2/3): ").strip()
        except (KeyboardInterrupt, EOFError):
            return None
        if keuze in {"1", "2", "3"}:
            return int(keuze)
        print("Kies 1, 2 of 3.")


def luister_naar_stop(stopverzoek):
    """Draait op de achtergrond bij AI tegen AI: s = stoppen en alles terugzetten, q = alleen stoppen."""
    while True:
        try:
            tekst = input().strip().lower()
        except (EOFError, KeyboardInterrupt):
            return
        if tekst in {"s", "q"}:
            stopverzoek.append(tekst)
            print("Stopverzoek ontvangen: het spel stopt na de zet die nu bezig is...")
            return
        print("Typ s (stoppen en terugzetten) of q (alleen stoppen), gevolgd door Enter.")


def speel_mens(node, log, bord, game, wit_aan_zet):
    """Vraagt een zet aan een persoon en voert hem uit. Geeft 'klaar', 'reset' (s ingedrukt) of 'stop' terug."""
    kleur = "wit" if wit_aan_zet else "zwart"
    while True:
        try:
            invoer = input(
                f"\n{kleur.capitalize()} is aan zet (van naar, bijv. b4 a5; s voor startpositie, "
                f"z voor midden bord, q om te stoppen): "
            ).strip().lower()
        except (KeyboardInterrupt, EOFError):
            return "stop"

        if invoer in {"q", "quit"}:
            return "stop"

        if invoer == "z":
            print("Arm naar het midden van het bord (om het bord te plaatsen)...")
            ga_naar_home(node, log, PLAN_CLIENTS["execute"])
            continue

        if invoer == "s":
            reset_schijven_naar_start(node, log, bord, game)
            print_board(bord.matrix)
            return "reset"

        delen = re.findall(r"[a-z]\s*\d{1,2}", invoer)
        if len(delen) != 2:
            print("Geef twee speelbare vakken op (van en naar), bijvoorbeeld: b4 a5")
            continue

        try:
            van_col, van_rij = parse_square(delen[0])
            naar_col, naar_rij = parse_square(delen[1])
            for col, rij in [(van_col, van_rij), (naar_col, naar_rij)]:
                if ONLY_DARK_SQUARES and not is_playable(col, rij):
                    speelbaar = ", ".join(
                        f"{FILES[c]}{rij + 1}" for c in range(len(FILES)) if is_playable(c, rij))
                    raise ValueError(
                        f"{FILES[col]}{rij + 1} is een licht veld en niet speelbaar. "
                        f"Speelbaar in rij {rij + 1}: {speelbaar}.")
        except ValueError as fout:
            print(fout)
            continue

        van_grc = ros_to_game_rc(van_col, van_rij)
        naar_grc = ros_to_game_rc(naar_col, naar_rij)

        waarde = bord.matrix[van_grc[0]][van_grc[1]]
        if (waarde <= 0) if wit_aan_zet else (waarde >= 0):
            print(f"Op {FILES[van_col]}{van_rij + 1} staat geen {kleur} stuk van jou.")
            continue

        oude_matrix = [rij[:] for rij in bord.matrix]
        if not game.execute_move(van_grc, naar_grc):
            print("Ongeldige zet volgens de damregels (let op: slaan is verplicht!). Probeer opnieuw.")
            continue

        geslagen = get_captured_squares(oude_matrix, bord.matrix, van_grc, naar_grc)
        print(f"Geldige zet: {format_sq(van_col, van_rij)} -> {format_sq(naar_col, naar_rij)}")
        if execute_board_move(node, log, (van_col, van_rij), (naar_col, naar_rij), geslagen) is None:
            game.zet_ongedaan()   # de arm kon de zet niet uitvoeren: bord blijft zoals het was
            print("De arm kon deze zet niet uitvoeren (planning mislukt). Kies een andere zet.")
            continue
        if GA_NAAR_HOME_NA_ZET:
            ga_naar_home(node, log, PLAN_CLIENTS["execute"])
        print("De zet is uitgevoerd op de arm.")
        return "klaar"


def speel_ai(node, log, bord, game, ai_agent, wit_aan_zet):
    """Laat de AI een zet kiezen en voert hem uit. True bij succes, False als de AI geen zet meer heeft
    of de arm de zet niet kon uitvoeren."""
    kleur = "wit" if wit_aan_zet else "zwart"
    print(f"\nAI ({kleur}) berekent zijn zet...")
    ai_zet = ai_agent.get_best_move(game, speelt_zwart=not wit_aan_zet)
    if ai_zet is None:
        print("De AI heeft geen geldige zetten meer.")
        return False

    van_grc, naar_grc = ai_zet
    oude_matrix = [rij[:] for rij in bord.matrix]
    game.execute_move(van_grc, naar_grc)
    geslagen = get_captured_squares(oude_matrix, bord.matrix, van_grc, naar_grc)

    van_cr = game_to_ros_col_row(*van_grc)
    naar_cr = game_to_ros_col_row(*naar_grc)
    print(f"AI ({kleur}) speelt: {format_sq(*van_cr)} -> {format_sq(*naar_cr)}")
    if execute_board_move(node, log, van_cr, naar_cr, geslagen) is None:
        game.zet_ongedaan()
        print("De arm kon de zet van de AI niet uitvoeren (planning mislukt): spel gestopt.")
        return False
    if GA_NAAR_HOME_NA_ZET:
        ga_naar_home(node, log, PLAN_CLIENTS["execute"])
    print("De zet van de AI is uitgevoerd op de arm.")
    return True


# =====================================================================================
# Hoofdprogramma
# =====================================================================================

def main():
    global GRIPPER_VIA
    parser = argparse.ArgumentParser()
    parser.add_argument("--mesh", default=None, help="pad naar dambord_volledig.stl (optioneel)")
    parser.add_argument("--diepte", type=int, default=3, help="zoekdiepte van de AI (standaard 3)")
    parser.add_argument("--spelers", type=int, choices=[1, 2, 3], default=None,
                        help="1 = jij tegen de AI, 2 = twee personen, 3 = AI tegen AI (anders wordt het gevraagd)")
    parser.add_argument("--snelheid", type=float, default=SNELHEID_SCHAAL,
                        help="snelheidsfactor van de rechte lijnen, tussen 0 en 1 (standaard 0.05)")
    parser.add_argument("--gripper-via", choices=["planner", "actie"], default=GRIPPER_VIA,
                        help="planner = puur MoveIt (gripper-planner-services), actie = GripperCommand-actie")
    parser.add_argument("--zonder-gripper", action="store_true",
                        help="de gripper-service niet gebruiken (alleen attach in de scene)")
    parser.add_argument("--tip", action="store_true",
                        help="eerst controleren of de planner de flens of de vingertoppen volgt "
                             "(beweegt de arm naar een testpunt)")
    parser.add_argument("--reset", action="store_true",
                        help="alleen het bord en alle dammen uit de scene verwijderen en stoppen")
    args, _ = parser.parse_known_args()

    spelmodus = None
    if not args.reset:
        spelmodus = args.spelers if args.spelers is not None else vraag_spelmodus()
        if spelmodus is None:
            return

    GRIPPER_VIA = args.gripper_via
    if not 0.0 < args.snelheid <= 1.0:
        print("--snelheid moet groter zijn dan 0 en hoogstens 1 zijn (bijvoorbeeld 0.05).")
        return

    rclpy.init()
    node = rclpy.create_node("volledig_bord_4")
    log = node.get_logger()

    if args.reset:
        ruim_alles_op(node, log)
        rclpy.shutdown()
        return

    # --- Planner-services ---
    straight = node.create_client(PlanSingleStraight, "/xarm_straight_plan")
    pose_plan = node.create_client(PlanPose, "/xarm_pose_plan")
    execute = node.create_client(PlanExec, "/xarm_exec_plan")
    straight.wait_for_service()
    pose_plan.wait_for_service()
    execute.wait_for_service()
    PLAN_CLIENTS.update(straight=straight, pose=pose_plan, execute=execute)

    # --- Snelheid instellen (voor de eerste beweging) ---
    zet_snelheid(node, log, args.snelheid)

    # --- Eerst naar home met een LEGE scene ---
    # Na het opstarten staat de arm in de nulstand met de vingertoppen onder het bord (z < 0). Met het bord
    # en de dammen in de scene staat hij dan in botsing en weigert MoveIt elke planning.
    # Daarom: eerst bord en dammen weghalen, naar home gaan, en pas daarna de scene opbouwen.
    ruim_alles_op(node, log)
    if not ga_naar_home(node, log, execute):
        huidig = huidige_tcp(node)
        print("WAARSCHUWING: de arm kon niet naar home, ook zonder bord. "
              + (f"Arm staat op x={huidig[0] * 1000:.0f}, y={huidig[1] * 1000:.0f}, z={huidig[2] * 1000:.0f} mm."
                 if huidig else ""))

    # --- Scene opbouwen ---
    if not bouw_scene(node, log, args.mesh):
        log.error("Scene opbouwen mislukt: gestopt.")
        rclpy.shutdown()
        return

    if not args.zonder_gripper:
        gripper_voorbereiden(node, log)
    if args.tip:
        bepaal_tip(node, log, pose_plan, execute)

    bord = Board(size=10)
    game = CheckerGame(bord)
    ai_agent = Agent(depth=args.diepte)

    try:
        if not ga_naar_home(node, log, execute):   # alleen als de arm er nog niet staat
            huidig = huidige_tcp(node)
            print("WAARSCHUWING: de arm kon niet naar home. Staat hij laag of tegen het bord/een schijf aan "
                  "(start in botsing), zet hem dan eerst met de hand of in RViz hoger. "
                  + (f"Arm staat op x={huidig[0] * 1000:.0f}, y={huidig[1] * 1000:.0f}, z={huidig[2] * 1000:.0f} mm."
                     if huidig else ""))
        wit_aan_zet = True
        aantal_zetten = 0
        stopverzoek = []
        if spelmodus == 3:
            print("\nAI tegen AI. Typ s + Enter om te stoppen en alle schijven terug te zetten, "
                  "of q + Enter om alleen te stoppen.")
            threading.Thread(target=luister_naar_stop, args=(stopverzoek,), daemon=True).start()
        while not game.is_game_over() and not stopverzoek:
            print_board(bord.matrix)
            mens_aan_zet = spelmodus == 2 or (spelmodus == 1 and wit_aan_zet)

            if mens_aan_zet:
                resultaat = speel_mens(node, log, bord, game, wit_aan_zet)
                if resultaat == "stop":
                    return
                if resultaat == "reset":
                    wit_aan_zet = True
                    aantal_zetten = 0
                    continue
                if spelmodus == 1:
                    time.sleep(PAUSE_AFTER_PLAYER_MOVE_SEC)
            else:
                if spelmodus == 3 and aantal_zetten >= MAX_ZETTEN_AI_TEGEN_AI:
                    print(f"{MAX_ZETTEN_AI_TEGEN_AI} zetten gespeeld zonder winnaar: gelijkspel.")
                    break
                if not speel_ai(node, log, bord, game, ai_agent, wit_aan_zet):
                    break
                if spelmodus == 3:
                    time.sleep(PAUSE_AFTER_PLAYER_MOVE_SEC)

            wit_aan_zet = not wit_aan_zet
            aantal_zetten += 1

        print_board(bord.matrix)
        winnaar = game.get_winner()
        if stopverzoek:
            print("Spel gestopt.")
            if stopverzoek[0] == "s":
                reset_schijven_naar_start(node, log, bord, game)
                print_board(bord.matrix)
        elif not game.is_game_over():
            print("Spel gestopt.")
        elif winnaar == 0:
            print("Gelijkspel!")
        elif spelmodus == 1:
            print("Gefeliciteerd, je hebt gewonnen!" if winnaar == 1 else "De AI heeft gewonnen!")
        elif spelmodus == 2:
            print("Wit heeft gewonnen!" if winnaar == 1 else "Zwart heeft gewonnen!")
        else:
            print("Wit (AI) heeft gewonnen!" if winnaar == 1 else "Zwart (AI) heeft gewonnen!")

    except KeyboardInterrupt:
        print("\nGestopt met Ctrl+C.")
    except RuntimeError as fout:
        print(f"\nFOUT: {fout} Controleer de scene en de gripper.")

    finally:
        # Eerst de arm naar home, daarna bord en dammen uit de scene halen
        print("Stoppen: arm naar home, scene opruimen...")
        try:
            gripper_naar(node, log, GRIPPER_OPEN)
            ga_naar_home(node, log, execute)
        except Exception as fout:
            print(f"Home niet bereikt: {fout}")
        try:
            ruim_alles_op(node, log)
        except Exception as fout:
            print(f"Opruimen mislukt: {fout}")
        rclpy.shutdown()


if __name__ == "__main__":
    main()