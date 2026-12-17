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
> Clone en draai de repository op Windows **in het WSL2-bestandssysteem** (bijv. vanuit `~`), niet onder `/mnt/c`, vanwege Linux-rechten, `LF`-regeleindes en WSLg-support.

### Stap 1: Repository clonen, container bouwen en starten
```bash
git clone https://github.com/VIVES-ELICT-PROJECTS-26-27/XARM7.git
cd XARM7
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

### Stap 3: Dammen-GUI starten
Alle benodigde Python-afhankelijkheden (`PySide6`, `pydraughts`, `xarm-python-sdk`) worden tijdens `docker compose build` automatisch in de container geïnstalleerd, en de map `src/` is gemount op `/home/ubuntu/src`. Je kunt de applicatie dus rechtstreeks starten met:

```bash
python3 /home/ubuntu/src/test_gui.py
```

In de GUI kun je kiezen tussen **Simulatie** (geen fysieke arm nodig) en **Robotarm** (echte xArm7), en tussen *Speler vs AI*, *Speler vs Speler* of *AI vs AI*.

> Zie de **[UI README](UI/README.md)** voor een uitgebreide uitleg over de spelmodi, instellingen en probleemoplossing.

---

## Positiebepaling & Kalibratie

De omzetting van damvelden (`a1` t/m `j10`) naar robotcoördinaten in [`src/test_gui.py`](src/test_gui.py) (`square_to_board_coords`) werkt op basis van vaste bordafmetingen en kalibratie-offsets:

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
| `src/` | De volledige grafische Dammen-applicatie (`test_gui.py`, `gui.py`, `game.py`, `board.py`, `agentgui.py`), het dambord-model (`dambord_volledig.stl`) en losse ROS 2 / MoveIt-scripts (`dambord_setup.py`, `volledig_bord_4.py`, `volledig_bord_5.py`, `simple_move.py`, `simple_move_velocity.py`, `keypad_ctrl.py`, `spawn_cube.py`). |
| `UI/` | Documentatie ([UI/README.md](UI/README.md)) en `requirements.txt` (automatisch geïnstalleerd in de Docker-image). |
| `patches/` | Patches voor de xArm MoveIt-planner (zoals `xarm-planner-velocity-scale.patch`). |
| `packages/` | Eigen ROS 2-packages (o.a. `keypad_ctrl`). |
| `scene_objects/` | 3D-modellen (`.stl`) voor de MoveIt planning scene (`dambord_volledig.stl`, `Test_box.stl`). |
| `Dockerfile`, `docker-compose.yml`, `entrypoint.sh` | Docker-configuratie voor ROS 2 Humble + xArm7 + MoveIt 2 + WSLg. |
| `archive/` | Gearchiveerde documenten (`feedback.md`, `A01_pick_place_tutorials.md`). |

---

## Belangrijke branches

| Branch | Inhoud |
|---|---|
| `main` | Hoofdbranch met de Docker-omgeving, documentatie, de Dammen-GUI en de samengevoegde MoveIt-scripts (`keano2`). |
| `Senne` | Verdere ontwikkeling van de GUI en MoveIt-aansturing in simulatie. |
| `keano2` | Pick-and-place scripts (`volledig_bord_4.py`, `volledig_bord_5.py`), velocity-scaling patch en tutorial-updates *(reeds gemerged in `main`)*. |
| `brighten` | Handleiding en 3D-ontwerpbestanden (`.f3d` / `.stl` voor bord en schijven). |
| `Xbox-controller-integratie` | Experimentele besturing van de xArm7 met een Xbox-controller. |
| `keano` | Eerdere testen en code voor de gripper. |

---

## Bekende bugs & aandachtspunten

- **Bewegingen via de GUI zijn nog niet lineair**: De GUI stuurt bewegingen in de ROS-software momenteel aan via punt-tot-punt pose-planning (`PlanPose` in [`src/test_gui.py`](src/test_gui.py)) en nog niet via lineaire (cartesische) paden.
- **Dambord en damstukken nog niet in ROS-omgeving**: De GUI plaatst het dambord en de damstukken momenteel nog niet in de ROS/MoveIt-planningssituatie en verplaatst daarbinnen ook nog geen virtuele damstukken.
- **Verbinding met de fysieke xArm7**: De bewegingen werken in **simulatie**, maar het verbinden/bewegen op de fysieke arm is nog niet op alle omgevingen stabiel. Controleer altijd of `ROBOT_IP` in `src/test_gui.py` (standaard `192.168.1.237`) klopt en of TCP-poorten `502` en `30001` bereikbaar zijn.
- **Container stopt bij moduswissel in de GUI**: `src/test_gui.py` heeft standaard `AUTO_START_LAUNCH = True` en `KILL_EXTERNAL_STACK = True`. Als de container al met `entrypoint.sh` (`planner`) als hoofdproces draait, kan het wisselen tussen simulatie en robotarm de container stoppen. Zet in dat geval `KILL_EXTERNAL_STACK = False` of `AUTO_START_LAUNCH = False` in `src/test_gui.py`.
- **Geen GUI / RViz zichtbaar**: Op Windows moet Docker vanuit **WSL2** met werkende **WSLg** gestart worden (`DISPLAY=:0` moet geldig zijn in de container).
- **Lijn-eindes (`CRLF` vs `LF`)**: Linux-scripts zoals `entrypoint.sh` vereisen `LF`-regeleindes (`.gitattributes` in `main` helpt dit af te dwingen).

---

## Documentatie

- **[UI/README.md](UI/README.md)** — Handleiding, spelmodi, configuratie en probleemoplossing voor de Dammen-GUI.
- **[Docs/Handleiding xArm7 Damproject (2).pdf](Docs/Handleiding%20xArm7%20Damproject%20(2).pdf)** — Algemene projecthandleiding voor het xArm7 Damproject.
- **[Docs/Guide_GELLO_xArm7_verbeterd_met_problemen.docx](Docs/Guide_GELLO_xArm7_verbeterd_met_problemen.docx)** — Handleiding en bekende problemen voor de **GELLO Arm**-teleoperatie (code in [`GELLO Arm/`](GELLO%20Arm/)).
- **[Docs/Handleiding_Xbox-controllerbesturing_verbeterd.docx](Docs/Handleiding_Xbox-controllerbesturing_verbeterd.docx)** — Handleiding voor de **Xbox-controllerbesturing** (code in [`Xbox implementatie/`](Xbox%20implementatie/)).
- **[Docs/Flowchart met Gemini.jpeg](Docs/Flowchart%20met%20Gemini.jpeg)** & **[Docs/Originele flowchart.drawio](Docs/Originele%20flowchart.drawio)** — Flowcharts van het systeemontwerp.
- **[archive/A01_pick_place_tutorials.md](archive/A01_pick_place_tutorials.md)** & **[archive/feedback.md](archive/feedback.md)** — Gearchiveerde pick-and-place tutorials en feedbacknotities.
