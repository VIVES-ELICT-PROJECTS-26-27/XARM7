# Dammen 10x10 op de xArm7 (ROS 2 & MoveIt)

Een 10x10 damapplicatie (internationale damregels) voor de **UFactory xArm7** robotarm via **ROS 2** en **MoveIt**, met een grafische interface (**PySide6**).

**Auteurs:** Senne Herman, Keano Ruelle, Brighten Delbaere, Jan-Lennert Sels  
**Copyright:** © 2026 Hogeschool VIVES — Alle rechten voorbehouden

---

## Bestanden in deze map

| Bestand | Beschrijving |
|---|---|
| `test_gui.py` | Hoofdbestand voor de grafische interface (PySide6) met MoveIt-aansturing (`PlanPose`, `PlanExec`, `PlanJoint`) voor zowel de echte robotarm als simulatie/fake-modus. |
| `gui.py` | PySide6-interface (`MainWindow`, `THEME`, `build_stylesheet`) voor het dambord en de bediening. |
| `game.py` | Spelregels en zetvalidatie (`CheckerGame`) op basis van `pydraughts`. |
| `board.py` | Interne representatie van het 10x10 dambord (`Board`) inclusief zetten, slaan en promotie tot dam/koning. |
| `agentgui.py` | Minimax-AI met alpha-beta pruning (`Agent`) voor de GUI. |
| `requirements.txt` | Lijst met Python-pakketten die via `pip` geïnstalleerd kunnen worden. |

---

## Vereisten

### 1. Systeem & ROS 2
- **ROS 2** (Humble of Jazzy)
- **MoveIt 2** (`moveit_msgs`)
- **xArm ROS 2-pakketten** (`xarm_msgs`, `xarm_planner`, `xarm_moveit_config`, `xarm_api`)
- Standaard ROS 2-pakketten: `rclpy`, `geometry_msgs`

### 2. Python-pakketten
Installeer de Python-afhankelijkheden met:

```bash
pip install -r requirements.txt
```

---

## Configuratie (`test_gui.py`)

Bovenaan `test_gui.py` staan de belangrijkste instellingen:

- `ROBOT_IP`: IP-adres van de xArm-controller (standaard `192.168.1.237`).
- `XARM_MODEL`: Robotmodel voor de launch-bestanden (standaard `"xarm7"`).
- `AUTO_START_LAUNCH`: Indien `True`, start en stopt de GUI zelf de juiste MoveIt-stack (echte driver of fake/simulatie).
- `BOARD_DIM_MM`: Afmeting van het dambord (`450.0` mm, oftewel `45.0` mm per veld).
- `Z_TRAVEL_HEIGHT_MM` / `Z_PICK_HEIGHT_MM` / `Z_PLACE_HEIGHT_MM`: Hoogtes voor verplaatsen (`125.0` mm), oppakken (`98.0` mm) en neerzetten (`110.0` mm).

---

## Gebruik

Source eerst je ROS 2-omgeving en workspace (bijv. `/opt/ros/humble/setup.bash` en `~/ros2_ws/install/setup.bash`), en start daarna de GUI:

```bash
python3 test_gui.py
```

Beschikbare spelmodi:
- **Speler vs AI**: Speel tegen de computer (keuze uit *Makkelijk* [diepte 2], *Gemiddeld* [diepte 3] of *Moeilijk* [diepte 4]).
- **Speler vs Speler**: Twee spelers spelen om beurt op het scherm; de robotarm verzet de stukken.
- **AI vs AI**: Demonstratiemodus waarin twee AI's tegen elkaar spelen.
