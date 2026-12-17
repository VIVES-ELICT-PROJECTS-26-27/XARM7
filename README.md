# xArm7 Dammen 10x10 (ROS 2 & MoveIt)

Een 10x10 damapplicatie (internationale damregels) aangestuurd door een **UFactory xArm7** robotarm via **ROS 2 Humble**, **MoveIt 2** en een **PySide6 GUI**.  
De speler (of AI) speelt op het scherm, waarna de robotarm — of de MoveIt-simulatie in RViz — de zetten en geslagen stukken fysiek op het dambord uitvoert.

**Auteurs:** Senne Herman, Keano Ruelle, Brighten Delbaere, Jan-Lennert Sels  
**Copyright:** © 2026 Hogeschool VIVES

---

## Hoe start je het project van scratch?

### Vereisten
- **Linux** of **Windows 10/11 met WSL2 + WSLg** (voor GUI- en RViz-weergave)
- **Docker** (op Windows: Docker Desktop met *WSL Integration* ingeschakeld)

> [!TIP]
> Clone en draai de repository op Windows **in het WSL2-bestandssysteem** (bijv. `~/XARM7`), niet onder `/mnt/c`, vanwege Linux-rechten, `LF`-regeleindes en WSLg-support.

### Stap 1: Container bouwen en starten
```bash
git clone <repo-url> ~/XARM7
cd ~/XARM7
docker compose build
docker compose up -d
```

### Stap 2: Container openen en ROS 2 sourcen
```bash
docker exec -it xarm7-ctl bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
[ -f /home/ubuntu/overlay_ws/install/setup.bash ] && source /home/ubuntu/overlay_ws/install/setup.bash
```

### Stap 3: Python-afhankelijkheden & GUI starten
Zorg dat de bestanden uit `UI/` in `/home/ubuntu/src` staan (of start vanuit `UI/`) en installeer eenmalig de Python-packages:

```bash
pip install -r UI/requirements.txt
python3 UI/test_gui.py
```

In de GUI kun je kiezen tussen **Simulatie** (geen fysieke arm nodig) en **Robotarm** (echte xArm7), en tussen *Speler vs AI*, *Speler vs Speler* of *AI vs AI*.

---

## Positiebepaling & Kalibratie

De omzetting van damvelden (`a1` t/m `j10`) naar robotcoördinaten in `UI/test_gui.py` (`square_to_board_coords`) werkt op basis van vaste bordafmetingen en kalibratie-offsets:

- **Bord & veldgrootte**: Het bord is `450.0` × `450.0` mm (`BOARD_DIM_MM`), verdeeld in 10×10 velden van `45.0` mm (`SQUARE_SIZE_MM`). De rand van het bord staat op `175.0` mm voor de robotbasis (`BASE_TO_BOARD_EDGE_X_MM`).
- **Assenstelsel**: Rijen (`1`–`10`) lopen langs de X-as (`RANK_DIR_X = 1`), kolommen (`a`–`j`) langs de negatieve Y-as (`FILE_DIR_Y = -1`). De grijper wijst altijd recht naar beneden (`ROLL_DEG = 180.0`, `PITCH_DEG = 0.0`, `YAW_DEG = 0.0`).
- **Hoek- & totaaloffsets**:
  - `GLOBAL_OFFSET_X_MM` / `GLOBAL_OFFSET_Y_MM`: verschuift het volledige bord.
  - `CORNER_OFFSETS_MM` (`a1`, `j1`, `a10`, `j10`): past een bilineaire interpolatie toe over de 4 hoeken als het fysieke bord licht gedraaid of verschoven ligt.
  - `SIM_OFFSET_X_MM` (`220.0` mm) / `SIM_OFFSET_Y_MM` (`0.0` mm): extra offset die alleen actief is in simulatiemodus.
- **Z-hoogtes & aflegzone**:
  - Verplaatsen: `125.0` mm (`Z_TRAVEL_HEIGHT_MM`)
  - Oppakken: `98.0` mm (`Z_PICK_HEIGHT_MM`)
  - Neerzetten: `110.0` mm (`Z_PLACE_HEIGHT_MM`)
  - Geslagen stukken worden naast het bord neergelegd vanaf `DISCARD_BASE_X_MM = 45.0`, `DISCARD_BASE_Y_MM = -480.0` (met tussenstappen van `35.0` mm).

---

## Wat vind je terug in deze repo?

| Map / Bestand | Inhoud |
|---|---|
| `UI/` | De volledige grafische applicatie (`test_gui.py`, `gui.py`, `game.py`, `board.py`, `agentgui.py`), `requirements.txt` en de [opstarthandleiding](UI/HANDLEIDING.md). |
| `src/` | Losse ROS 2 / MoveIt-scripts voor tests en ontwikkeling (o.a. `volledig_bord_4.py`, `volledig_bord_5.py`, `simple_move.py`, `simple_move_velocity.py`, `keypad_ctrl.py`, `spawn_cube.py`). |
| `doc/` | Aanvullende documentatie, waaronder de [MoveIt Pick & Place tutorials](doc/A01_pick_place_tutorials.md). |
| `patches/` | Patches voor de xArm MoveIt-planner (zoals `xarm-planner-velocity-scale.patch`). |
| `packages/` | Eigen ROS 2-packages (o.a. `keypad_ctrl`). |
| `scene_objects/` | 3D-modellen (`.stl`) voor de MoveIt planning scene (`dambord_volledig.stl`, `Test_box.stl`). |
| `Dockerfile`, `docker-compose.yml`, `entrypoint.sh` | Docker-configuratie voor ROS 2 Humble + xArm7 + MoveIt 2 + WSLg. |

---

## Belangrijke branches

| Branch | Inhoud |
|---|---|
| `main` | Hoofdbranch met de Docker-omgeving, documentatie, `UI/`-applicatie en de samengevoegde MoveIt-scripts (`keano2`). |
| `Senne` | Verdere ontwikkeling van de GUI en MoveIt-aansturing in simulatie. |
| `keano2` | Pick-and-place scripts (`volledig_bord_4.py`, `volledig_bord_5.py`), velocity-scaling patch en tutorial-updates *(reeds gemerged in `main`)*. |
| `brighten` | Handleiding en 3D-ontwerpbestanden (`.f3d` / `.stl` voor bord en schijven). |
| `Xbox-controller-integratie` | Experimentele besturing van de xArm7 met een Xbox-controller. |
| `keano` | Eerdere testen en code voor de gripper. |

---

## Bekende bugs & aandachtspunten

- **Verbinding met de fysieke xArm7**: De bewegingen werken in **simulatie**, maar het verbinden/bewegen op de fysieke arm is nog niet op alle omgevingen stabiel. Controleer altijd of `ROBOT_IP` in `UI/test_gui.py` (standaard `192.168.1.237`) klopt en of TCP-poorten `502` en `30001` bereikbaar zijn.
- **Container stopt bij moduswissel in de GUI**: `UI/test_gui.py` heeft standaard `AUTO_START_LAUNCH = True` en `KILL_EXTERNAL_STACK = True`. Als de container al met `entrypoint.sh` (`planner`) als hoofdproces draait, kan het wisselen tussen simulatie en robotarm de container stoppen. Zet in dat geval `KILL_EXTERNAL_STACK = False` of `AUTO_START_LAUNCH = False` in `UI/test_gui.py`.
- **Geen GUI / RViz zichtbaar**: Op Windows moet Docker vanuit **WSL2** met werkende **WSLg** gestart worden (`DISPLAY=:0` moet geldig zijn in de container).
- **Lijn-eindes (`CRLF` vs `LF`)**: Linux-scripts zoals `entrypoint.sh` vereisen `LF`-regeleindes (`.gitattributes` in `main` helpt dit af te dwingen).

---

## Documentatie

- **[UI/HANDLEIDING.md](UI/HANDLEIDING.md)** — Stap-voor-stap opstarthandleiding voor de Dammen-GUI.
- **[UI/README.md](UI/README.md)** — Overzicht van de GUI-bestanden, spelmodi en configuratie.
- **[doc/A01_pick_place_tutorials.md](doc/A01_pick_place_tutorials.md)** — Uitleg voor de MoveIt Pick & Place tutorials.
