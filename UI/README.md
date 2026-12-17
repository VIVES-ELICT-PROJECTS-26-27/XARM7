# Dammen 10x10 GUI op de xArm7 (ROS 2 & MoveIt)

Een 10x10 damapplicatie (internationale damregels) voor de **UFactory xArm7** robotarm via **ROS 2 Humble** en **MoveIt 2**, met een grafische interface (**PySide6**).

**Auteurs:** Senne Herman, Keano Ruelle, Brighten Delbaere, Jan-Lennert Sels  
**Copyright:** © 2026 Hogeschool VIVES — Alle rechten voorbehouden

---

## Bestanden

De Python-bronbestanden van de GUI staan rechtstreeks in [`src/`](../src/) (in de Docker-container gemount op `/home/ubuntu/src`):

| Bestand | Beschrijving |
|---|---|
| [`src/test_gui.py`](../src/test_gui.py) | Hoofdbestand voor de grafische interface (PySide6) met MoveIt-aansturing (`PlanPose`, `PlanExec`, `PlanJoint`) voor zowel de echte robotarm als simulatie/fake-modus. |
| [`src/gui.py`](../src/gui.py) | PySide6-interface (`MainWindow`, `THEME`, `build_stylesheet`) voor het dambord en de bediening. |
| [`src/game.py`](../src/game.py) | Spelregels en zetvalidatie (`CheckerGame`) op basis van `pydraughts`. |
| [`src/board.py`](../src/board.py) | Interne representatie van het 10x10 dambord (`Board`) inclusief zetten, slaan en promotie tot dam/koning. |
| [`src/agentgui.py`](../src/agentgui.py) | Minimax-AI met alpha-beta pruning (`Agent`) voor de GUI. |
| [`UI/requirements.txt`](requirements.txt) | Python-afhankelijkheden (`PySide6`, `pydraughts`) die automatisch tijdens `docker compose build` in de container worden geïnstalleerd. |

---

## Opstarten (in de Docker-container)

Alle Python- en ROS 2-afhankelijkheden worden bij het bouwen van de Docker-image (`docker compose build`) automatisch geïnstalleerd. Je hoeft niets op de host te installeren.

1. Start de container (indien nog niet actief) en open een bash-sessie:
   ```bash
   docker compose up -d
   docker exec -it xarm7-ctl bash
   ```
2. Source de ROS 2-omgeving in de container:
   ```bash
   source /opt/ros/humble/setup.bash
   source /home/ubuntu/ros2_ws/install/setup.bash
   [ -f /home/ubuntu/overlay_ws/install/setup.bash ] && source /home/ubuntu/overlay_ws/install/setup.bash
   ```
3. Start de GUI:
   ```bash
   python3 /home/ubuntu/src/test_gui.py
   ```

---

## Spelen in de GUI

Na het opstarten opent het venster van **Dammen 10x10**:

1. **Kies de modus**:
   - **Simulatie (fake-modus)**: De GUI start zelf MoveIt in fake-modus (`xarm7_planner_fake.launch.py`) en opent RViz (`SIM_SHOW_RVIZ = True`). Geen fysieke robotarm nodig.
   - **Robotarm (echte arm)**: De GUI controleert eerst of de xArm bereikbaar is via TCP-poorten `502` en `30001` op `ROBOT_IP` (standaard `192.168.1.237`) en start daarna `xarm7_planner_realmove.launch.py` met grijper (`G2`).
2. **Kies de spelmodus**:
   - **Speler vs AI**: Speel tegen de computer (*Makkelijk* [diepte 2], *Gemiddeld* [diepte 3] of *Moeilijk* [diepte 4]).
   - **Speler vs Speler**: Twee spelers spelen om beurt op het scherm; de robotarm verzet de stukken.
   - **AI vs AI**: Demonstratiemodus waarin twee AI's tegen elkaar spelen.
3. **Start het spel** en voer zetten uit door op het bord op het scherm te klikken; de robotarm (of simulatie) voert de zetten en eventuele geslagen stukken automatisch uit.

---

## Configuratie (`src/test_gui.py`)

Bovenaan [`src/test_gui.py`](../src/test_gui.py) staan de belangrijkste instellingen:

- `ROBOT_IP`: IP-adres van de xArm-controller (standaard `192.168.1.237`).
- `XARM_MODEL`: Robotmodel voor de launch-bestanden (standaard `"xarm7"`).
- `AUTO_START_LAUNCH`: Indien `True`, start en stopt de GUI zelf de juiste MoveIt-stack (echte driver of fake/simulatie).
- `KILL_EXTERNAL_STACK`: Indien `True`, stopt de GUI een reeds draaiende MoveIt-stack bij moduswissel. Let op: als de container met `entrypoint.sh` (`planner`) als hoofdproces draait, kan dit de container stoppen; zet dan `KILL_EXTERNAL_STACK = False` of `AUTO_START_LAUNCH = False`.
- `BOARD_DIM_MM`: Afmeting van het dambord (`450.0` mm, oftewel `45.0` mm per veld).
- `Z_TRAVEL_HEIGHT_MM` / `Z_PICK_HEIGHT_MM` / `Z_PLACE_HEIGHT_MM`: Hoogtes voor verplaatsen (`125.0` mm), oppakken (`98.0` mm) en neerzetten (`110.0` mm).

---

## Probleemoplossing

- **Bewegingen in de ROS-software zijn nog niet lineair**: Via de GUI worden de robotbewegingen momenteel aangestuurd met `PlanPose` (punt-tot-punt planning) en nog niet als lineaire (cartesische) bewegingen.
- **Dambord en damstukken nog niet in ROS**: De GUI plaatst het dambord en de damstukken nog niet in de ROS/MoveIt-omgeving en verplaatst in ROS ook nog geen damstukken.
- **Fysieke arm reageert niet / geen verbinding**: Controleer of je in hetzelfde netwerk zit als de xArm, of `ROBOT_IP` in `src/test_gui.py` klopt, en of de noodstop niet is ingeschakeld.
- **Container stopt bij moduswissel**: Zet `KILL_EXTERNAL_STACK = False` of `AUTO_START_LAUNCH = False` in `src/test_gui.py`.
- **Geen GUI-venster zichtbaar (X11/WSLg)**: Controleer in de container of `echo $DISPLAY` een waarde teruggeeft (zoals `:0`) en of `docker compose up -d` vanuit WSL2 (met WSLg) of Linux is gestart.
