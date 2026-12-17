# Handleiding: Dammen 10x10 GUI opstarten (xArm7)

Deze handleiding legt stap voor stap uit hoe je de grafische damapplicatie (`test_gui.py`) opstart, zowel in **simulatie** als met de **fysieke xArm7-robotarm**.

---

## 1. Voorbereiding (eenmalig)

### Bestanden op de juiste plek
Zorg dat alle bestanden uit de `UI`-map bij elkaar staan (op de host of in de Docker-volume-map `./src`, die in de container gemount is op `/home/ubuntu/src`):
- `test_gui.py`
- `gui.py`
- `game.py`
- `board.py`
- `agentgui.py`
- `requirements.txt`

### Python-pakketten installeren
Als `PySide6` of `pydraughts` nog niet in je omgeving geïnstalleerd zijn, installeer ze dan eenmalig met:

```bash
pip install -r requirements.txt
```

---

## 2. Opstarten via Docker (aanbevolen)

### Stap 1: Start de Docker-container
Open een terminal in de hoofdmap van het project (waar `docker-compose.yml` staat) en start de container:

```bash
docker compose up -d
```

### Stap 2: Open een shell in de container
```bash
docker exec -it xarm7-ctl bash
```

### Stap 3: Source de ROS 2-omgeving
Voer in de container de setup-scripts uit (indien nog niet automatisch geladen):

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
if [ -f /home/ubuntu/overlay_ws/install/setup.bash ]; then
    source /home/ubuntu/overlay_ws/install/setup.bash
fi
```

### Stap 4: Start de GUI
Ga naar de map met de UI-bestanden (bijv. `/home/ubuntu/src` of de `UI`-map) en start `test_gui.py`:

```bash
python3 test_gui.py
```

---

## 3. Spelen in de GUI

Na het opstarten opent het venster van **Dammen 10x10**:

1. **Kies de modus** bovenaan/in het menu:
   - **Simulatie (fake-modus)**: De GUI start zelf MoveIt in fake-modus (`xarm7_planner_fake.launch.py`) en opent eventueel RViz (`SIM_SHOW_RVIZ = True`). Hiervoor heb je geen echte robotarm nodig.
   - **Robotarm (echte arm)**: De GUI controleert eerst of de xArm bereikbaar is via TCP-poorten `502` en `30001` op `ROBOT_IP` (standaard `192.168.1.237`) en start daarna `xarm7_planner_realmove.launch.py` met grijper (`G2`).
2. **Kies de spelmodus**:
   - **Speler vs AI** (kies moeilijkheidsgraad: *Makkelijk*, *Gemiddeld* of *Moeilijk*)
   - **Speler vs Speler**
   - **AI vs AI**
3. **Start het spel** en voer zetten uit door op het bord op het scherm te klikken; de robotarm (of simulatie) voert de zetten en eventuele geslagen stukken automatisch uit.

---

## 4. Veelvoorkomende aandachtspunten

- **Fysieke arm reageert niet / geen verbinding**:
  - Controleer of je in hetzelfde netwerk zit als de xArm en of `ROBOT_IP` in `test_gui.py` (regel 45) overeenkomt met het IP-adres van de robotarm.
  - Controleer of de noodstop niet is ingedrukt en de arm is ingeschakeld.
- **Container stopt plots bij wisselen tussen simulatie en robotarm**:
  - In `test_gui.py` staat standaard `AUTO_START_LAUNCH = True` en `KILL_EXTERNAL_STACK = True`. Als de container met `entrypoint.sh` al een MoveIt-stack als hoofdproces draait, kan het killen van die stack de container stoppen. Zet in dat geval `KILL_EXTERNAL_STACK = False` of `AUTO_START_LAUNCH = False` in `test_gui.py`.
- **Geen GUI-venster zichtbaar (X11/WSLg)**:
  - Controleer in de container of `echo $DISPLAY` een waarde teruggeeft (zoals `:0`) en of `docker compose up -d` vanuit WSL/Linux met werkende WSLg/X11 is gestart.
