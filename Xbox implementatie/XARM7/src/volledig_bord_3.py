#!/usr/bin/env python3
"""Volledig dambord 3: 10x10 dammen op de ECHTE xArm (SDK, IP-adres) + live weergave in RViz.

Samengesteld uit:
  - dammen_totaal.py : bord (STL) + 40 gekleurde dammen in de MoveIt planning scene,
                       geslagen dammen naast het bord,
                       bij stoppen gaat de arm naar home en worden bord en dammen verwijderd
  - game.py / board.py / agent.py : officiële 10x10 damregels (pydraughts) + AI (minimax)
  - ros_draught.py   : bordcoördinaten + kalibratie, hoogtes en gripper, verbinding met de echte
                       arm via de xArm-SDK en het publiceren van de jointhoeken naar RViz

Verloop:
  1. Kiezen hoeveel spelers: 1 = jij (wit) tegen de AI (zwart), 2 = twee personen, 3 = AI tegen AI.
  2. Verbinden met de arm, bord en 40 dammen in de scene zetten (wit = rijen 1-4, zwart = rijen 7-10).
  3. Een persoon typt een zet als 'c3 d4'. De arm voert hem uit; een geslagen schijf (ook bij meerslag)
     wordt daarna naast het bord gelegd (gestapeld na 10). Bij AI tegen AI stop je met Ctrl+C.
  4. Typ s om alle schijven terug naar de startpositie te brengen, z om naar het midden van het bord te gaan,
     of q om te stoppen: de arm gaat naar home en bord en dammen worden uit de scene gehaald.

Gebruik:  python3 volledig_bord_3.py
Opties:   --spelers N      1 = jij tegen de AI, 2 = twee personen, 3 = AI tegen AI (anders vraagt het programma het)
          --mesh PAD       eigen pad naar dambord_volledig.stl
          --diepte N       zoekdiepte van de AI (standaard 3)
          --zonder-arm     alleen regels + scene, de echte arm wordt niet aangestuurd
          --reset          alleen het bord en alle dammen uit de scene verwijderen en stoppen
Nodig: pip install pydraughts (module 'draughts') en xarm-python-sdk.
"""

import argparse
import copy
from contextlib import nullcontext
from functools import wraps
import glob
import math
import os
import re
import struct
import sys
import threading
import time

import rclpy
from draughts import Board as DraughtsBoard, WHITE, BLACK
from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    ObjectColor,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from sensor_msgs.msg import JointState
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
from std_msgs.msg import ColorRGBA
from xarm.wrapper import XArmAPI

from motion_arbiter import MotionLeaseBusy, MotionLeaseClient

# =====================================================================================
# Instellingen: arm en bordcoördinaten (uit ros_draught.py)
# =====================================================================================
ROBOT_IP = "192.168.1.237"

BOARD_DIM_MM = 430.0                  # bord is 43 x 43 cm (gemeten)
BOARD_SQUARES_PER_SIDE = 10
SQUARE_SIZE_MM = BOARD_DIM_MM / BOARD_SQUARES_PER_SIDE   # 43 mm per vak

# De 61,5 cm (gemeten vanaf de arm) komt niet overeen met de X-waarden van de SDK: met X = 400 mm stond de arm
# boven rij 1. Daarom blijft het midden van het bord op de eerder werkende plek (X = 202.5 mm, Y = -202.5 mm,
# het midden van het oude bord met 45 mm vakken) en worden de vakken van 43 mm daaromheen gelegd.
BOARD_BASE_X_MM = 202.5 - 4.5 * SQUARE_SIZE_MM    # X van het vakmidden van de eerste rij (nu 9.0 mm)
BOARD_BASE_Y_MM = -202.5 + 4.5 * SQUARE_SIZE_MM   # Y van het vakmidden van de eerste kolom (nu -9.0 mm)
RANK_DIR_X = 1       # +1: rij 10 ligt verder van de robot dan rij 1
FILE_DIR_Y = -1      # -1: kolom j ligt op -Y ten opzichte van kolom a
BORD_180_GEDRAAID = True   # True: bord 180 graden gedraaid -> a1 ligt waar j10 lag, j10 waar a1 lag, enz.

# --- Kalibratie: afwijking van het midden van het vak (mm) ---
GLOBAL_OFFSET_X_MM = -15.0
GLOBAL_OFFSET_Y_MM = 0.0
# Extra correctie per hoek (dx, dy) in mm, vloeiend geïnterpoleerd voor de vakken ertussen.
CORNER_OFFSETS_MM = {
    "a1":  (0.0, 0.0),
    "j1":  (0.0, 0.0),
    "a10": (0.0, 0.0),
    "j10": (0.0, 0.0),
}

# Hoogtes (mm) en gripper
Z_TRAVEL_HEIGHT_MM = 125.0            # vaste verplaatsingshoogte
Z_PICK_HEIGHT_MM = 98.0               # zakt hiernaartoe om te grijpen
Z_PLACE_HEIGHT_MM = 100.0             # zakt hiernaartoe om los te laten (was 110, nu 1 cm lager)
RESET_EXTRA_PAK_DIEPTE_MM = 5.0       # bij het terugzetten (s) 0,5 cm dieper grijpen
GRIPPER_CLOSE_POS = 28.5
GRIPPER_OPEN_POS = 800
GRIPPER_SPEED = 3000

# Gereedschapsoriëntatie (Roll, Pitch, Yaw): loodrecht naar beneden
ROLL_DEG = 180.0
PITCH_DEG = 0.0
YAW_DEG = 0.0
SPEED_VAL = 40.0
ACC_VAL = 300.0

# Geslagen stukken (wit en zwart samen) liggen aan één kant naast het bord
AFLEG_RECHTS = True                   # True: aan de -Y-kant (rechts), False: aan de +Y-kant (links)
DISCARD_BASE_X_MM = BOARD_BASE_X_MM + 45.0   # eerste plek ter hoogte van het tweede vak
DISCARD_STEP_X_MM = 35.0              # volgend stuk schuift 35 mm op langs X
DISCARD_RECHTS_Y_MM = BOARD_BASE_Y_MM + FILE_DIR_Y * 9 * SQUARE_SIZE_MM - 75.0   # 75 mm voorbij de laatste kolom
DISCARD_LINKS_Y_MM = BOARD_BASE_Y_MM + 75.0      # 75 mm voorbij de eerste kolom, spiegel van rechts
DISCARD_ROW_STEP_Y_MM = 35.0          # alleen voor tijdelijk opzij zetten bij het terugzetten (rij 2 ligt zoveel verder)
SCHIJF_DIKTE_MM = 10.0                # dikte van een schijf: geslagen stukken van rij 2, 3, ... worden hierop gestapeld

# Home: boven het midden van het bord op reishoogte; na elke zet gaat de arm hierheen
GA_NAAR_HOME_NA_ZET = True
HOME_TOLERANTIE_MM = 5.0

PAUSE_AFTER_PLAYER_MOVE_SEC = 1.5     # rusttijd voordat de AI begint
MAX_ZETTEN_AI_TEGEN_AI = 200          # bij AI tegen AI: na zoveel zetten stoppen als gelijkspel
ONLY_DARK_SQUARES = True

ROS_GEWRICHTEN_PUBLICEREN = True      # jointhoeken van de echte arm naar RViz sturen
JOINT_STATE_TOPIC = "/joint_states"
JOINT_STATE_RATE_HZ = 30.0
JOINT_NAME_PREFIX = ""

FILES = "abcdefghijklmnopqrstuvwxyz"[:BOARD_SQUARES_PER_SIDE]

# =====================================================================================
# Instellingen: scene (uit dammen_totaal.py)
# =====================================================================================
WORLD_FRAME = "world"

# --- Dambord (waarden uit RViz: Change object pose/scale) ---
BORD_ID = "dambord_volledig.stl_0"
BORD_LINK = "world"                     # link waar het bord aan vastgemaakt wordt (zoals "Attach" in RViz)
BORD_POSITIE = (0.18, 0.22, 0.00)       # x, y, z in meter  (pas aan als het bord niet onder de dammen ligt)
BORD_ROTATIE = (0.0, 0.0, -1.57)        # roll, pitch, yaw in radialen
MESH_SCHAAL = 0.001                     # STL is in millimeter getekend -> naar meter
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
SCHIJVEN = {f"Cylinder_{i}": vak for i, vak in enumerate(EERSTE_20 + TWEEDE_20)}
SCHIJF_IDS = list(SCHIJVEN)
SCHIJF_Z = 0.02                         # z van het middelpunt van elke dam in meter
CILINDER_ROTATIE = (0.0, 0.0, 0.0)
CILINDER_HOOGTE = 0.01
CILINDER_DIAMETER = 0.03
CILINDER_STRAAL = CILINDER_DIAMETER / 2.0

# --- Kleuren (r, g, b): rijen 1-4 zijn zwart (AI), rijen 7-10 wit (speler), zoals in board.py ---
BORD_KLEUR = (0.55, 0.35, 0.17)         # houtbruin (het bord is één mesh, dus één kleur)
WIT = (0.95, 0.95, 0.90)
ZWART = (0.08, 0.08, 0.08)
EERSTE_20_KLEUR = WIT      # rijen 1-4: wit = speler
TWEEDE_20_KLEUR = ZWART    # rijen 7-10: zwart = AI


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
# Vakken en coördinaten (uit ros_draught.py)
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
    """Bordvak (kolom, rij) -> matrixpositie (rij, kolom) van game.py."""
    return (BOARD_SQUARES_PER_SIDE - 1) - row, col


def game_to_ros_col_row(r, c):
    """Matrixpositie (rij, kolom) van game.py -> bordvak (kolom, rij)."""
    return c, (BOARD_SQUARES_PER_SIDE - 1) - r


def draughts_number(col, row):
    gr, gc = ros_to_game_rc(col, row)
    return ((gr * BOARD_SQUARES_PER_SIDE + gc) // 2) + 1


def square_to_board_coords(col, row):
    """Vakcoördinaten (mm) + globale offset + bilineair geïnterpoleerde hoekcorrectie."""
    if BORD_180_GEDRAAID:
        col = (BOARD_SQUARES_PER_SIDE - 1) - col
        row = (BOARD_SQUARES_PER_SIDE - 1) - row
    target_x = BOARD_BASE_X_MM + RANK_DIR_X * row * SQUARE_SIZE_MM
    target_y = BOARD_BASE_Y_MM + FILE_DIR_Y * col * SQUARE_SIZE_MM

    n = BOARD_SQUARES_PER_SIDE - 1
    u = col / n
    v = row / n
    c = CORNER_OFFSETS_MM
    dx = ((1 - u) * (1 - v) * c["a1"][0] + u * (1 - v) * c["j1"][0]
          + (1 - u) * v * c["a10"][0] + u * v * c["j10"][0])
    dy = ((1 - u) * (1 - v) * c["a1"][1] + u * (1 - v) * c["j1"][1]
          + (1 - u) * v * c["a10"][1] + u * v * c["j10"][1])
    return (target_x + GLOBAL_OFFSET_X_MM + dx,
            target_y + GLOBAL_OFFSET_Y_MM + dy)


def format_sq(col, row):
    return f"{FILES[col]}{row + 1} (nr {draughts_number(col, row)})"


def vak_naar_col_row(vak):
    """Beginvak als 'C3' (hoofdletter) -> (kolom, rij)."""
    return parse_square(vak)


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


# Home: midden van het bord, op reishoogte
HOME_X_MM = (square_to_board_coords(0, 0)[0] + square_to_board_coords(9, 9)[0]) / 2.0
HOME_Y_MM = (square_to_board_coords(0, 0)[1] + square_to_board_coords(9, 9)[1]) / 2.0


# =====================================================================================
# Scene (MoveIt planning scene, alleen voor de weergave in RViz)
# =====================================================================================

def rpy_naar_quaternion(roll, pitch, yaw):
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
    """Het opgegeven pad, een vast pad, of het eerste gevonden bestand."""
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
    """Lees een binaire of ascii STL zonder extra pakketten."""
    with open(pad, "rb") as bestand:
        data = bestand.read()
    driehoeken = []
    if len(data) >= 84:
        aantal = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * aantal:
            for i in range(aantal):
                waarden = struct.unpack_from("<12f", data, 84 + 50 * i)
                driehoeken.append((waarden[3:6], waarden[6:9], waarden[9:12]))
            return driehoeken
    punten = []
    for regel in data.decode("utf-8", errors="ignore").splitlines():
        delen = regel.split()
        if len(delen) == 4 and delen[0].lower() == "vertex":
            punten.append(tuple(float(w) for w in delen[1:]))
    for i in range(0, len(punten) - 2, 3):
        driehoeken.append((punten[i], punten[i + 1], punten[i + 2]))
    return driehoeken


def laad_mesh(pad, schaal):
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
        if len(set(indices)) == 3:
            mesh.triangles.append(MeshTriangle(vertex_indices=indices))
    return mesh


def bord_object(mesh):
    voorwerp = CollisionObject()
    voorwerp.id = BORD_ID
    voorwerp.header.frame_id = WORLD_FRAME
    voorwerp.pose = maak_pose(BORD_POSITIE, BORD_ROTATIE)
    voorwerp.meshes = [mesh]
    voorwerp.mesh_poses = [Pose()]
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


def maak_kleur(object_id, rgb):
    kleur = ObjectColor()
    kleur.id = object_id
    kleur.color = ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=1.0)
    return kleur


def schijf_kleur(naam):
    nummer = SCHIJF_IDS.index(naam)
    return maak_kleur(naam, EERSTE_20_KLEUR if nummer < len(EERSTE_20) else TWEEDE_20_KLEUR)


def pas_scene_toe(node, scene):
    """Stuur een scene-wijziging naar MoveIt (de 'success' van de service is niet altijd betrouwbaar)."""
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    client.wait_for_service()
    verzoek = ApplyPlanningScene.Request()
    verzoek.scene = scene
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    return toekomst.result() is not None and toekomst.result().success


def namen_in_scene(node):
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    verzoek = GetPlanningScene.Request()
    verzoek.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    return [o.id for o in toekomst.result().scene.world.collision_objects]


def vastgemaakte_objecten(node):
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    client.wait_for_service()
    verzoek = GetPlanningScene.Request()
    verzoek.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
    toekomst = client.call_async(verzoek)
    rclpy.spin_until_future_complete(node, toekomst)
    return list(toekomst.result().scene.robot_state.attached_collision_objects)


def losmaken(node, objecten):
    """Maak de gegeven vastgemaakte objecten los van hun link."""
    if not objecten:
        return
    items = []
    for a in objecten:
        item = AttachedCollisionObject()
        item.link_name = a.link_name
        item.object.id = a.object.id
        item.object.operation = CollisionObject.REMOVE
        items.append(item)
    scene = PlanningScene()
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = items
    pas_scene_toe(node, scene)


# Welke schijf (naam in de scene) staat op welk vak (kolom, rij) of naast het bord ((x_mm, y_mm))
SCHIJF_OP_VAK = {}
SCHIJF_POSITIE_MM = {}
SCHIJF_LAAG = {}   # naam -> laag in een stapel naast het bord (0 = onderaan / op de tafel)


def bouw_scene(node, log, mesh_opgegeven):
    """Zet het bord (vast aan BORD_LINK) en de 40 dammen in de scene. True bij succes."""
    mesh_pad = zoek_mesh(mesh_opgegeven)
    if mesh_pad is None:
        log.error(f"'{MESH_NAAM}' niet gevonden. Kopieer het bestand erheen of geef --mesh PAD mee.")
        return False
    log.info(f"Mesh gevonden: {mesh_pad}")
    try:
        mesh = laad_mesh(mesh_pad, MESH_SCHAAL)
    except Exception as fout:
        log.error(f"Mesh inlezen mislukt ({mesh_pad}): {fout}")
        return False
    log.info(f"Mesh ingelezen: {len(mesh.vertices)} hoekpunten, {len(mesh.triangles)} driehoeken.")

    # eerdere (handmatige) attach van het bord opruimen
    losmaken(node, [a for a in vastgemaakte_objecten(node) if a.object.id == BORD_ID])

    weghalen = CollisionObject()
    weghalen.id = BORD_ID
    weghalen.operation = CollisionObject.REMOVE
    voorwerpen = [weghalen]
    SCHIJF_OP_VAK.clear()
    SCHIJF_POSITIE_MM.clear()
    SCHIJF_LAAG.clear()
    for naam, vak in SCHIJVEN.items():
        col, rij = vak_naar_col_row(vak)
        x_mm, y_mm = square_to_board_coords(col, rij)
        voorwerpen.append(cilinder_object(naam, (x_mm / 1000.0, y_mm / 1000.0, SCHIJF_Z)))
        SCHIJF_OP_VAK[(col, rij)] = naam
        SCHIJF_POSITIE_MM[naam] = (x_mm, y_mm)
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
    log.info("Bord en dammen staan in de planning scene.")
    return True


def zet_schijf_in_scene(node, naam, x_mm, y_mm, laag=0):
    """Zet schijf 'naam' op (x, y) mm in de scene (alleen weergave; de arm heeft hem al verplaatst).
    laag 0 = op de tafel, laag 1 = bovenop een schijf, enz."""
    SCHIJF_POSITIE_MM[naam] = (x_mm, y_mm)
    SCHIJF_LAAG[naam] = laag
    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = [
        cilinder_object(naam, (x_mm / 1000.0, y_mm / 1000.0, SCHIJF_Z + laag * CILINDER_HOOGTE))]
    scene.object_colors = [schijf_kleur(naam)]
    pas_scene_toe(node, scene)


def ruim_alles_op(node, log):
    """Verwijder het bord en alle dammen uit de scene (ook als ze aan een link vastzitten)."""
    ids = [BORD_ID] + SCHIJF_IDS
    losmaken(node, [a for a in vastgemaakte_objecten(node) if a.object.id in ids])

    verwijderen = []
    for naam in ids:
        oud = CollisionObject()
        oud.id = naam
        oud.operation = CollisionObject.REMOVE
        verwijderen.append(oud)
    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = verwijderen
    pas_scene_toe(node, scene)

    time.sleep(0.5)
    resterend = [naam for naam in namen_in_scene(node) if naam in ids]
    if resterend:
        log.error(f"Nog in de scene: {resterend}")
    else:
        log.info("Opgeruimd: het bord en alle dammen zijn verwijderd.")


# =====================================================================================
# Echte arm (xArm-SDK) en RViz-weergave (uit ros_draught.py)
# =====================================================================================

arm = None   # XArmAPI, of None bij --zonder-arm
motion_lease = None


def motion_context():
    if arm is None:
        return nullcontext()
    if motion_lease is None:
        raise RuntimeError("motion arbiter is not initialized")
    return motion_lease.hold()


def arm_motion(function):
    @wraps(function)
    def wrapped(*args, **kwargs):
        if arm is None:
            return function(*args, **kwargs)
        if motion_lease is None:
            raise RuntimeError("motion arbiter is not initialized")
        with motion_lease.hold():
            return function(*args, **kwargs)

    return wrapped


class RosJointPublisher:
    """Publiceert de echte jointhoeken (arm.angles, graden) als sensor_msgs/JointState op de bestaande node."""

    def __init__(self, node, xarm):
        self.node = node
        self.xarm = xarm
        self.n_joints = int(xarm.axis)
        self.names = [f"{JOINT_NAME_PREFIX}joint{i}" for i in range(1, self.n_joints + 1)]
        self._stop = threading.Event()
        self._thread = None
        self._pub = None

    def start(self):
        self._pub = self.node.create_publisher(JointState, JOINT_STATE_TOPIC, 10)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        print(f"ROS 2: jointhoeken worden gepubliceerd op {JOINT_STATE_TOPIC}")

    def _loop(self):
        periode = 1.0 / JOINT_STATE_RATE_HZ
        while not self._stop.is_set():
            try:
                hoeken = self.xarm.angles
                if hoeken and len(hoeken) >= self.n_joints:
                    msg = JointState()
                    msg.header.stamp = self.node.get_clock().now().to_msg()
                    msg.name = self.names
                    msg.position = [math.radians(a) for a in hoeken[:self.n_joints]]
                    self._pub.publish(msg)
            except Exception:
                pass
            time.sleep(periode)

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)


def check(naam, code):
    if code != 0:
        print(f"{naam} mislukt (code {code}). Fout: {arm.error_code}, waarschuwing: {arm.warn_code}")
        arm.disconnect()
        sys.exit(1)


def recover():
    arm.clean_warn()
    arm.clean_error()
    arm.motion_enable(enable=True)
    arm.set_mode(0)
    arm.set_state(0)
    time.sleep(0.5)


@arm_motion
def move_to_coords(target_x, target_y, target_z):
    """Rechte Cartesische verplaatsing naar (x, y, z) mm met de tool naar beneden."""
    print(f"Beweeg -> X: {target_x:.1f} mm, Y: {target_y:.1f} mm, Z: {target_z:.1f} mm")
    if arm is None:
        return True
    if arm.error_code != 0 or arm.state in (4, 5):
        print(f"Arm in foutstatus (fout={arm.error_code}), herstellen...")
        recover()
    code = arm.set_position(x=target_x, y=target_y, z=target_z,
                            roll=ROLL_DEG, pitch=PITCH_DEG, yaw=YAW_DEG,
                            speed=SPEED_VAL, mvacc=ACC_VAL, wait=True)
    if code == 0 and arm.error_code == 0:
        return True
    print(f"Beweging mislukt. Returncode: {code}, foutcode: {arm.error_code}, waarschuwing: {arm.warn_code}")
    recover()
    return False


@arm_motion
def gripper(positie):
    if arm is not None:
        if arm.error_code != 0 or arm.state in (4, 5):
            recover()
        code = arm.set_gripper_position(positie, wait=True)
        if code != 0 or arm.error_code != 0:
            print(f"Waarschuwing gripper (positie={positie}, code={code}, fout={arm.error_code})")
            recover()
        time.sleep(0.3)


@arm_motion
def pick_and_place(from_xy, to_xy, extra_pak_diepte_mm=0.0, pak_laag=0, plaats_laag=0):
    """True als alle bewegingen gelukt zijn. Stopt direct bij de eerste mislukte beweging.
    pak_laag / plaats_laag: laag in een stapel waar de schijf vandaan komt / op komt (0 = op de tafel)."""
    fx, fy = from_xy
    tx, ty = to_xy
    z_pak = Z_PICK_HEIGHT_MM - extra_pak_diepte_mm + pak_laag * SCHIJF_DIKTE_MM
    z_plaats = Z_PLACE_HEIGHT_MM + plaats_laag * SCHIJF_DIKTE_MM
    z_reis_van = max(Z_TRAVEL_HEIGHT_MM, z_pak + 25.0)      # boven een stapel blijft de arm hoog genoeg
    z_reis_naar = max(Z_TRAVEL_HEIGHT_MM, z_plaats + 25.0)
    for stap in [(fx, fy, z_reis_van), (fx, fy, z_pak)]:
        if not move_to_coords(*stap):
            print("  Zet afgebroken: beweging mislukt.")
            return False
    gripper(GRIPPER_CLOSE_POS)
    for stap in [(fx, fy, z_reis_van), (tx, ty, z_reis_naar), (tx, ty, z_plaats)]:
        if not move_to_coords(*stap):
            print("  Zet afgebroken: beweging mislukt (let op: stuk kan nog in de grijper zitten).")
            return False
    gripper(GRIPPER_OPEN_POS)
    return move_to_coords(tx, ty, z_reis_naar)


@arm_motion
def ga_naar_home():
    """Arm recht omhoog naar reishoogte en dan in een rechte lijn naar het midden van het bord;
    blijft staan als hij er al staat."""
    if arm is None:
        return True
    code, pos = arm.get_position()
    if code == 0:
        if math.dist(pos[:3], (HOME_X_MM, HOME_Y_MM, Z_TRAVEL_HEIGHT_MM)) < HOME_TOLERANTIE_MM:
            return True
        if pos[2] < Z_TRAVEL_HEIGHT_MM - HOME_TOLERANTIE_MM:
            move_to_coords(pos[0], pos[1], Z_TRAVEL_HEIGHT_MM)   # eerst recht omhoog
    print("Terug naar de home-positie (midden bord)...")
    return move_to_coords(HOME_X_MM, HOME_Y_MM, Z_TRAVEL_HEIGHT_MM)


# =====================================================================================
# Zetten uitvoeren
# =====================================================================================

afgelegd = {True: 0, False: 0}   # aantal geslagen witte (True) en zwarte (False) stukken naast het bord


def afleg_positie(wit=None):
    """Plek (x, y in mm) en laag naast het bord voor het volgende geslagen stuk: alle stukken aan dezelfde kant
    (AFLEG_RECHTS), 10 op een rij; stuk 11-20 komt bovenop stuk 1-10 (laag 1), enz."""
    n = afgelegd[True] + afgelegd[False]
    x = DISCARD_BASE_X_MM + (n % 10) * DISCARD_STEP_X_MM
    y = DISCARD_RECHTS_Y_MM if AFLEG_RECHTS else DISCARD_LINKS_Y_MM
    return x, y, n // 10


@arm_motion
def execute_board_move(node, from_col_row, to_col_row, captured_col_rows):
    """Verplaatst eerst het aanvallende stuk, haalt daarna de geslagen stukken van het bord."""
    from_xy = square_to_board_coords(*from_col_row)
    to_xy = square_to_board_coords(*to_col_row)
    print(f"  Damstuk verplaatsen van {format_sq(*from_col_row)} naar {format_sq(*to_col_row)}...")
    if not pick_and_place(from_xy, to_xy):
        print("  WAARSCHUWING: het stuk is niet verzet. Controleer het bord handmatig.")
        return False

    naam = SCHIJF_OP_VAK.pop(from_col_row, None)
    if naam is not None:
        SCHIJF_OP_VAK[to_col_row] = naam
        zet_schijf_in_scene(node, naam, *to_xy)

    # Daarna alle geslagen stukken naast het bord leggen, zonder tussendoor naar home te gaan
    for cap_col, cap_row, wit in captured_col_rows:
        drop_x, drop_y, laag = afleg_positie(wit)
        kant = "rechts" if AFLEG_RECHTS else "links"
        print(f"  Geslagen stuk op {format_sq(cap_col, cap_row)} weghalen "
              f"-> {kant} naast bord (X={drop_x:.1f} mm, Y={drop_y:.1f} mm, laag {laag + 1})...")
        cap_xy = square_to_board_coords(cap_col, cap_row)
        if pick_and_place(cap_xy, (drop_x, drop_y), plaats_laag=laag):
            afgelegd[wit] += 1
            cap_naam = SCHIJF_OP_VAK.pop((cap_col, cap_row), None)
            if cap_naam is not None:
                zet_schijf_in_scene(node, cap_naam, drop_x, drop_y, laag)
        else:
            print("  WAARSCHUWING: geslagen stuk niet weggehaald. Haal het handmatig van het bord.")
    return True


BEZET_TOLERANTIE_MM = 15.0   # een schijf binnen zoveel mm van een plek telt als "staat op die plek"


def schijf_op_plek(xy, behalve=None):
    """Naam van de schijf die op (x, y) mm staat, of None als de plek vrij is."""
    for naam, pos in SCHIJF_POSITIE_MM.items():
        if naam != behalve and math.dist(pos, xy) < BEZET_TOLERANTIE_MM:
            return naam
    return None


def vrije_parkeerplek():
    """Eerste vrije plek aan de kant tegenover de geslagen stukken, om een schijf tijdelijk neer te zetten."""
    n = 0
    while True:
        x = DISCARD_BASE_X_MM + (n % 10) * DISCARD_STEP_X_MM
        extra = (n // 10) * DISCARD_ROW_STEP_Y_MM
        y = (DISCARD_LINKS_Y_MM + extra) if AFLEG_RECHTS else (DISCARD_RECHTS_Y_MM - extra)
        if schijf_op_plek((x, y)) is None:
            return x, y
        n += 1


def verplaats_schijf(node, naam, doel_xy):
    """Pakt schijf 'naam' van zijn huidige plek en zet hem op doel_xy. True bij succes."""
    if pick_and_place(SCHIJF_POSITIE_MM[naam], doel_xy, RESET_EXTRA_PAK_DIEPTE_MM,
                      pak_laag=SCHIJF_LAAG.get(naam, 0)):
        zet_schijf_in_scene(node, naam, *doel_xy)
        return True
    return False


def ligt_iets_bovenop(naam):
    """True als er een schijf bovenop 'naam' ligt (zelfde plek, hogere laag): die moet eerst weg."""
    pos = SCHIJF_POSITIE_MM[naam]
    laag = SCHIJF_LAAG.get(naam, 0)
    return any(a != naam and math.dist(SCHIJF_POSITIE_MM[a], pos) < 1.0 and SCHIJF_LAAG.get(a, 0) > laag
               for a in SCHIJF_POSITIE_MM)


def schijf_groep(naam):
    """0 = schijven van de eerste 20 (rijen 1-4), 1 = schijven van de tweede 20 (rijen 7-10): gelijke kleur."""
    return 0 if SCHIJF_IDS.index(naam) < len(EERSTE_20) else 1


def startplekken_van_groep(groep):
    """Alle beginplekken (x, y in mm) van één kleur."""
    plekken = []
    for naam, vak in SCHIJVEN.items():
        if schijf_groep(naam) == groep:
            plekken.append(square_to_board_coords(*vak_naar_col_row(vak)))
    return plekken


def staat_op_plek_van_eigen_kleur(naam):
    """True als de schijf op een beginplek van zijn eigen kleur staat (ook als het niet zijn eigen vak is)."""
    pos = SCHIJF_POSITIE_MM.get(naam)
    return pos is not None and any(math.dist(pos, p) <= 0.5 for p in startplekken_van_groep(schijf_groep(naam)))


def vrije_startplekken(groep, vanaf_xy):
    """Vrije beginplekken van een kleur, de dichtstbijzijnde bij vanaf_xy eerst."""
    vrij = [p for p in startplekken_van_groep(groep) if schijf_op_plek(p) is None]
    return sorted(vrij, key=lambda p: math.dist(p, vanaf_xy))


@arm_motion
def reset_schijven_naar_start(node, log, bord, game):
    """Brengt alle schijven terug naar een beginplek van hun eigen kleur.
    Een schijf die al op een beginplek van dezelfde kleur staat blijft staan (gelijke kleuren zijn verwisselbaar);
    staat er een schijf van de andere kleur op een beginplek, dan wordt die eerst weggehaald."""
    print("Bezig met alle schijven terugzetten naar de startpositie...")
    mislukt = set()
    for _ in range(300):   # veiligheidsgrens
        loos = [n for n in SCHIJVEN if not staat_op_plek_van_eigen_kleur(n) and n not in mislukt
                and not ligt_iets_bovenop(n)]
        if not loos:
            break

        # 1. een losse schijf waarvoor een vrije beginplek van zijn kleur bestaat
        gekozen = None
        for naam in loos:
            eigen_vak = square_to_board_coords(*vak_naar_col_row(SCHIJVEN[naam]))
            vrij = vrije_startplekken(schijf_groep(naam), SCHIJF_POSITIE_MM[naam])
            if eigen_vak in vrij:
                vrij.remove(eigen_vak)
                vrij.insert(0, eigen_vak)   # eigen vak heeft de voorkeur
            if vrij:
                gekozen = (naam, vrij[0])
                break
        if gekozen is not None:
            naam, doel = gekozen
            print(f"  {naam} terug naar een beginplek (X={doel[0]:.1f} mm, Y={doel[1]:.1f} mm)...")
            if not verplaats_schijf(node, naam, doel):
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
        vrij = vrije_startplekken(schijf_groep(b), SCHIJF_POSITIE_MM[b])
        if vrij:
            doel = vrij[0]
            print(f"  {b} staat in de weg: naar een vrije beginplek van zijn eigen kleur...")
        else:
            doel = vrije_parkeerplek()
            print(f"  {b} staat in de weg: tijdelijk opzij (X={doel[0]:.1f} mm, Y={doel[1]:.1f} mm)...")
        if not verplaats_schijf(node, b, doel):
            print(f"  WAARSCHUWING: {b} kon niet worden weggehaald.")
            mislukt.add(b)

    # administratie opnieuw opbouwen: welke schijf staat op welk vak
    SCHIJF_OP_VAK.clear()
    for vak in SCHIJVEN.values():
        col, rij = vak_naar_col_row(vak)
        naam = schijf_op_plek(square_to_board_coords(col, rij))
        if naam is not None:
            SCHIJF_OP_VAK[(col, rij)] = naam

    afgelegd[True] = 0
    afgelegd[False] = 0
    bord.board_reset()
    game.reset_game()
    if GA_NAAR_HOME_NA_ZET:
        ga_naar_home()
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
# Hoofdprogramma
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


def speel_mens(node, log, bord, game, wit_aan_zet):
    """Vraagt een zet aan een persoon en voert hem uit. Geeft 'klaar', 'reset' (s ingedrukt) of 'stop' terug."""
    kleur = "wit" if wit_aan_zet else "zwart"
    while True:
        try:
            invoer = input(
                f"\n{kleur.capitalize()} is aan zet (van naar, bijv. a7 b6; s voor startpositie, "
                f"z voor midden bord, q om te stoppen): "
            ).strip().lower()
        except (KeyboardInterrupt, EOFError):
            return "stop"

        if invoer in {"q", "quit"}:
            return "stop"

        if invoer == "z":
            print("Arm naar het midden van het bord (om het bord te plaatsen)...")
            ga_naar_home()
            continue

        if invoer == "s":
            reset_schijven_naar_start(node, log, bord, game)
            print_board(bord.matrix)
            return "reset"

        delen = re.findall(r"[a-z]\s*\d{1,2}", invoer)
        if len(delen) != 2:
            print("Geef twee speelbare vakken op (van en naar), bijvoorbeeld: a7 b6")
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

        try:
            with motion_context():
                oude_matrix = [rij[:] for rij in bord.matrix]
                if not game.execute_move(van_grc, naar_grc):
                    print("Ongeldige zet volgens de damregels (let op: slaan is verplicht!). Probeer opnieuw.")
                    continue
                geslagen = get_captured_squares(oude_matrix, bord.matrix, van_grc, naar_grc)
                print(f"Geldige zet: {format_sq(van_col, van_rij)} -> {format_sq(naar_col, naar_rij)}")
                execute_board_move(node, (van_col, van_rij), (naar_col, naar_rij), geslagen)
                if GA_NAAR_HOME_NA_ZET:
                    ga_naar_home()
        except MotionLeaseBusy as error:
            print(error)
            continue
        print("De zet is uitgevoerd op de arm.")
        return "klaar"


def speel_ai(node, bord, game, ai_agent, wit_aan_zet):
    """Laat de AI een zet kiezen en voert hem uit. False als de AI geen zet meer heeft."""
    kleur = "wit" if wit_aan_zet else "zwart"
    print(f"\nAI ({kleur}) berekent zijn zet...")
    ai_zet = ai_agent.get_best_move(game, speelt_zwart=not wit_aan_zet)
    if ai_zet is None:
        return False

    van_grc, naar_grc = ai_zet
    van_cr = game_to_ros_col_row(*van_grc)
    naar_cr = game_to_ros_col_row(*naar_grc)
    print(f"AI ({kleur}) speelt: {format_sq(*van_cr)} -> {format_sq(*naar_cr)}")
    try:
        with motion_context():
            oude_matrix = [rij[:] for rij in bord.matrix]
            if not game.execute_move(van_grc, naar_grc):
                raise RuntimeError("AI returned a move rejected by the rules engine")
            geslagen = get_captured_squares(oude_matrix, bord.matrix, van_grc, naar_grc)
            execute_board_move(node, van_cr, naar_cr, geslagen)
            if GA_NAAR_HOME_NA_ZET:
                ga_naar_home()
    except MotionLeaseBusy as error:
        print(error)
        return False
    print("De zet van de AI is uitgevoerd op de arm.")
    return True


def main():
    global arm, motion_lease
    parser = argparse.ArgumentParser()
    parser.add_argument("--mesh", default=None, help="pad naar dambord_volledig.stl (optioneel)")
    parser.add_argument("--diepte", type=int, default=3, help="zoekdiepte van de AI (standaard 3)")
    parser.add_argument("--spelers", type=int, choices=[1, 2, 3], default=None,
                        help="1 = jij tegen de AI, 2 = twee personen, 3 = AI tegen AI (anders wordt het gevraagd)")
    parser.add_argument("--zonder-arm", action="store_true",
                        help="de echte arm niet aansturen (alleen regels en scene)")
    parser.add_argument("--reset", action="store_true",
                        help="alleen het bord en alle dammen uit de scene verwijderen en stoppen")
    args, _ = parser.parse_known_args()

    spelmodus = None
    if not args.reset:
        spelmodus = args.spelers if args.spelers is not None else vraag_spelmodus()
        if spelmodus is None:
            return

    rclpy.init()
    node = rclpy.create_node("volledig_bord_3")
    motion_lease = MotionLeaseClient(node, "sdk")
    log = node.get_logger()

    if args.reset:
        ruim_alles_op(node, log)
        rclpy.shutdown()
        return

    # --- Verbinding met de echte arm ---
    ros_pub = None
    if not args.zonder_arm:
        print(f"Verbinden met fysieke xArm op {ROBOT_IP}...")
        arm = XArmAPI(ROBOT_IP)
        time.sleep(1.0)
        if not arm.connected:
            print(f"Kan geen verbinding maken met {ROBOT_IP}. Controleer de kabel en het IP.")
            rclpy.shutdown()
            sys.exit(1)
        print(f"Firmware: {arm.version} | assen: {arm.axis}")
        with motion_lease.hold():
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
        if ROS_GEWRICHTEN_PUBLICEREN:
            ros_pub = RosJointPublisher(node, arm)
            ros_pub.start()
    else:
        print("Zonder arm: er wordt alleen gespeeld in de scene.")

    # --- Scene opbouwen ---
    if not bouw_scene(node, log, args.mesh):
        log.error("Scene opbouwen mislukt: gestopt.")
        if ros_pub is not None:
            ros_pub.stop()
        if arm is not None:
            arm.disconnect()
        rclpy.shutdown()
        return

    bord = Board(size=10)
    game = CheckerGame(bord)
    ai_agent = Agent(depth=args.diepte)

    try:
        ga_naar_home()   # alleen als de arm er nog niet staat
        wit_aan_zet = True
        aantal_zetten = 0
        while not game.is_game_over():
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
                if not speel_ai(node, bord, game, ai_agent, wit_aan_zet):
                    print("De AI heeft geen geldige zetten meer.")
                    break
                if spelmodus == 3:
                    time.sleep(PAUSE_AFTER_PLAYER_MOVE_SEC)

            wit_aan_zet = not wit_aan_zet
            aantal_zetten += 1

        print_board(bord.matrix)
        winnaar = game.get_winner()
        if winnaar == 0:
            print("Gelijkspel!")
        elif spelmodus == 1:
            print("Gefeliciteerd, je hebt gewonnen!" if winnaar == 1 else "De AI heeft gewonnen!")
        elif spelmodus == 2:
            print("Wit heeft gewonnen!" if winnaar == 1 else "Zwart heeft gewonnen!")
        else:
            print("Wit (AI) heeft gewonnen!" if winnaar == 1 else "Zwart (AI) heeft gewonnen!")

    except KeyboardInterrupt:
        print("\nGestopt met Ctrl+C.")

    finally:
        # Eerst de arm naar home, daarna bord en dammen uit de scene halen
        print("Stoppen: arm naar home, scene opruimen...")
        try:
            ga_naar_home()
        except Exception as fout:
            print(f"Home niet bereikt: {fout}")
        try:
            ruim_alles_op(node, log)
        except Exception as fout:
            print(f"Opruimen mislukt: {fout}")
        print("Verbinding verbreken...")
        if ros_pub is not None:
            ros_pub.stop()
        if arm is not None:
            arm.disconnect()
        rclpy.shutdown()


if __name__ == "__main__":
    main()