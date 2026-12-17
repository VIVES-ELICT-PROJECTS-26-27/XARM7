# Code review – Feedback
## Commentaar 1 – Herhaald aanmaken van ROS-serviceclients 
Verschillende functies maken bij elke aanroep een nieuwe ROS-serviceclient aan in plaats van een bestaande client te hergebruiken. Hoewel de lokale variabele buiten scope gaat wanneer de functie eindigt, behoudt de ROS-node een referentie naar de client. Hierdoor kunnen tijdens normaal gebruik honderden overbodige clientinstanties ontstaan, met een toenemend geheugengebruik en extra DDS-communicatieoverhead als gevolg.
Dit is vooral zichtbaar in de volgende functies:
- `schijf_posities()`
- `get_box()`
- `is_attached()`
- `get_other_object_ids()`
- `namen_in_scene()`
- `pas_scene_toe()`
- `apply_scene()`
- `ga_naar_home()`
**Aanbeveling:** Maak alle zes serviceclients één keer aan bij de initialisatie van de ROS-node en hergebruik ze gedurende de volledige uitvoering van het programma, zoals reeds correct gebeurt voor de clients `straight`, `pose_plan` en `execute` in `main()`.

## Commentaar 2 – Scheiding van verantwoordelijkheden (lagere prioriteit)
De huidige ROS-node combineert het beheer van het dambord en de spelstatus met gebruikersinteractie en robotaansturing. Splits deze verantwoordelijkheden op in twee afzonderlijke ROS-nodes om de modulariteit, testbaarheid en onderhoudbaarheid van de applicatie te verbeteren.

## Commentaar 3 – STEP-bestanden toevoegen
Voeg naast de STL-bestanden ook de STEP-bestanden toe aan de Git-repository, zodat de 3D-modellen achteraf eenvoudig aangepast en hergebruikt kunnen worden.

## Commentaar 4 – Consistente robotaansturing - (Brighten, Senne)
In de huidige implementatie wordt MoveIt gebruikt om een traject te plannen, maar bij de fysieke robot worden de gewenste gewrichtshoeken rechtstreeks via `/xarm/set_servo_angle` doorgestuurd. Hierdoor is er geen garantie dat de fysieke robot het door MoveIt gevalideerde, botsingsvrije traject volgt.

Gebruik bij voorkeur zowel voor de fysieke robot als voor de simulatie `/xarm_joint_plan` en `/xarm_exec_plan` voor respectievelijk planning en uitvoering. Laat het onderscheid tussen fysieke en virtuele hardware over aan de hardwareabstractielaag van `ros2_control`.

Dit vereenvoudigt de applicatie, verhoogt de consistentie tussen simulatie en werkelijkheid en zorgt ervoor dat het gevalideerde traject ook daadwerkelijk wordt uitgevoerd.

## Commentaar 5 – Gripperaansturing (Brighten) 
Bij het testen van de applicatie in simulatie werd vastgesteld dat de gripper niet beweegt, hoewel de MoveIt-interface correct geselecteerd wordt.

Bij afzonderlijke tests van de ROS-interfaces werd vastgesteld dat:

- De MoveIt-services `/xarm_gripper_joint_plan` en `/xarm_gripper_exec_plan` succes rapporteren, zonder dat de gripper beweegt of de positie van `drive_joint` wijzigt.
- Rechtstreekse aansturing via de action `/xarm_gripper_traj_controller/follow_joint_trajectory` wel correct functioneert.

Onderzoek waarom de gripperaansturing via MoveIt niet werkt en streef naar een uniforme aansturingsinterface voor fysieke en virtuele hardware.

## Commentaar 6 – Gemeenschappelijke Docker-container 
Binnen het team maken sommige applicaties gebruik van de MoveIt-planner, terwijl andere de robot rechtstreeks aansturen via de native xArm-services (servo). Streef naar één gemeenschappelijke Docker-container waarin beide aansturingsinterfaces beschikbaar zijn, zodat de verschillende applicaties vanuit dezelfde ROS 2-omgeving kunnen worden ontwikkeld en getest.

Dit voorkomt uiteenlopende Docker-configuraties, vermindert het onderhoudswerk en bevordert de herbruikbaarheid van de ontwikkelomgeving. Zorg er daarbij voor dat beide interfaces beschikbaar zijn zonder dat ze gelijktijdig conflicterende bewegingscommando's naar de robot sturen.
