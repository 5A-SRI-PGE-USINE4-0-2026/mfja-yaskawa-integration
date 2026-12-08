# MFJA 3rd Floor Gazebo Simulation

This repository contains the Gazebo Harmonic / ROS 2 Jazzy simulation assets for the MFJA 3rd floor. 

Pour le HC10 droit et la dépose d'un cube sur le Montrac, suivre [l'installation et le démarrage Yaskawa](#simulation-yaskawa-et-pick-and-place-en-salle-315).

##  General Overview

The simulation environment provides a comprehensive digital twin of the MFJA 3rd floor, featuring multiple work cells, industrial robotic arms (KUKA, Stäubli, Yaskawa), and mobile robots (TIAGo). 

A major focus of this repository is the **Room 315 flexible rail system**, which currently utilizes a highly reliable **kinematic shuttle simulation**. Instead of relying on complex physics interactions like wheel friction, shuttles move along arc-length paths generated from a calibrated explicit rail graph, ensuring smooth and predictable behavior for testing routing logic, multi-shuttle interactions, and switch controls.

Whether you are testing mobile robot navigation on the full floor, running pick-and-place tasks with a single robotic arm, or orchestrating a complex multi-shuttle logistics scenario in Room 315, this repository provides the necessary models and launch configurations.

---

##  Installation Guide

The project requires **Ubuntu 24.04** and **ROS 2 Jazzy**. The repository acts as a meta-repository and must be built inside a colcon workspace.

### 1. Install Prerequisites
Make sure ROS 2 Jazzy is installed, along with essential build tools:
```bash
sudo apt update
sudo apt install -y build-essential cmake git ninja-build pkg-config \
  python3-colcon-common-extensions python3-rosdep python3-yaml \
  ros-jazzy-desktop ros-jazzy-robot-state-publisher ros-jazzy-ros-gz

# Initialize rosdep if you haven't already
sudo rosdep init || true
rosdep update
```

### 2. Clone the Repository
Create a workspace and clone this meta-repository inside its `src/` folder:
```bash
export MFJA_WS=~/mfja_ws
mkdir -p "$MFJA_WS/src"
cd "$MFJA_WS/src"
git clone https://github.com/aip-primeca-occitanie/mfja_3rd_floor_gz.git
```

### 3. Build and Source
Install ROS dependencies, build the workspace, and source it:
```bash
cd "$MFJA_WS"
source /opt/ros/jazzy/setup.bash

# Install dependencies defined in package.xml files
rosdep install -y --ignore-src --rosdistro jazzy --from-paths \
  src/mfja_3rd_floor_gz/mfja_3rd_floor_bringup \
  src/mfja_3rd_floor_gz/mfja_3rd_floor_description \
  src/mfja_3rd_floor_gz/mfja_rail_interfaces \
  src/mfja_3rd_floor_gz/mfja_robot_control_config

# Build the workspace
colcon build --symlink-install --base-paths src/mfja_3rd_floor_gz

# Source the installed environment
source install/setup.bash
```
*(Note: You must run `source install/setup.bash` in every new terminal you open.)*

---

##  Basic Commands & Quick Start

The repository offers multiple run modes depending on what you want to test.

### 1. Launching the Full Floor
To run the complete 3rd-floor environment with all rooms, you can launch the `full_floor.launch.py`. You can choose to load all robots or none:
```bash
ros2 launch mfja_3rd_floor_bringup full_floor.launch.py \
  robots:=none \
  start_paused:=false \
  gui:=true
```
*(Change `robots:=none` to `robots:=all` to spawn TIAGo, KUKA, Stäubli, and Yaskawa robots).*

### 2. Launching Room 315 (Rail Simulation)
If you only want to focus on the flexible rail system and shuttles in Room 315:
```bash
ros2 launch mfja_3rd_floor_bringup room_315_only.launch.py \
  robots:=none \
  gui:=true \
  enable_room315_kinematic_shuttles:=true \
  room315_right_shuttle_count:=1 \
  room315_left_shuttle_count:=1 \
  room315_shuttles_start_enabled:=false
```

### 3. Launching a Single Industrial Robot
For isolated testing of a specific robotic arm (e.g., KUKA) without the rest of the floor:
```bash
ros2 launch mfja_3rd_floor_bringup single_industrial_robot.launch.py \
  robot:=kuka \
  gui:=true
```
*(Other options for `robot` include `staubli`, `hc10`, and `hc10dt`).*

### 4. Basic Shuttle Control (Room 315)
If you launched the Room 315 shuttles, you can control them via ROS topics:

**Turn ON a shuttle:**
```bash
ros2 topic pub --once /room_315/rails/right/shuttles/command \
  mfja_rail_interfaces/msg/ShuttleCommand \
  "{name: 'room315_right_shuttle_1', command: 'ON'}"
```

**Control rail switches (e.g., switch all to interior):**
```bash
ros2 topic pub --once /room_315/rails/right/switches/command \
  mfja_rail_interfaces/msg/SwitchCommand \
  "{switches: [{name: 'ALL', state: 'INTERIOR'}]}"
```

---

## Simulation Yaskawa et pick-and-place en salle 315

La démonstration utilise le HC10 droit pour prendre un cube de 50 mm sur sa table et le déposer sur la table ou au centre du plateau Montrac. Le mode Montrac représente une navette immobilisée au poste de chargement du slot 1. La circulation d'une navette chargée reste à valider.

### Installation depuis un checkout

Utiliser **Ubuntu 24.04, ROS 2 Jazzy et Gazebo Harmonic**. Une installation graphique est nécessaire pour ouvrir la fenêtre Gazebo. Les tests peuvent tourner sans interface. Configurer d'abord le dépôt APT de ROS 2 en suivant les instructions Jazzy. [Installation de ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [Compatibilité ROS et Gazebo](https://gazebosim.org/docs/harmonic/ros_installation/)

```bash
sudo apt update
sudo apt install -y build-essential cmake git ninja-build pkg-config util-linux \
  python3-colcon-common-extensions python3-rosdep python3-yaml python3-pytest \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
source /opt/ros/jazzy/setup.bash
```

Cloner le dépôt d'intégration et se placer à sa racine. Sur un workspace déjà installé, utiliser son checkout et la branche qui contient ce README.

```bash
git clone https://github.com/5A-SRI-PGE-USINE4-0-2026/mfja-yaskawa-integration.git
cd mfja-yaskawa-integration
rosdep install -y --ignore-src --rosdistro jazzy --from-paths \
  mfja_3rd_floor_bringup mfja_3rd_floor_description \
  mfja_rail_interfaces mfja_robot_control_config
colcon build --symlink-install --base-paths \
  mfja_3rd_floor_bringup mfja_3rd_floor_description \
  mfja_rail_interfaces mfja_robot_control_config

./yaskawa/install_deps.bash
./yaskawa/build.bash
```

Les quatre paquets MFJA natifs sont installés dans `install/`. `install_deps.bash` utilise les index APT de la machine et extrait les paquets supplémentaires de MoveIt et de `ros2_control` dans `.yaskawa/deps/`. `build.bash` prend PGE dans la copie complète de `wip/real-ros2-control`, épinglée à `2bb241f`. Il applique les adaptations de simulation à une copie de travail dans `.yaskawa/sources/` et compile dans `.yaskawa/install/`. Les autres sources proviennent du manifeste. Les lanceurs chargent les deux overlays à chaque exécution. Le lanceur du workspace `/home/estelle/mfja_ws` utilise les overlays construits à la racine du workspace. [Branche PGE d’origine](https://github.com/mbedeniel/PGE/tree/wip/real-ros2-control) · [Copie PGE](vendor/PGE) · [Manifeste](yaskawa/sources.tsv) · [Adaptations de simulation](yaskawa/patches/PGE.patch)

### Exécution

Pour la dépose sur le Montrac, démarrer la salle dans un premier terminal à la racine du dépôt.

```bash
./lancer_yaskawa_motoros2.sh salle315 deux shuttle_place:=true
```

Dans un second terminal, à la même racine, lancer le cycle.

```bash
./lancer_yaskawa_motoros2.sh pick-place --shuttle
```

Le cube démarre sur la table. Le bras le serre, le transfère jusqu'au centre du plateau, descend jusqu'à l'appui, ouvre la pince et revient au repos. Pour remettre le cube sur la table, arrêter la salle avec `Ctrl+C` et la relancer avant de rejouer le cycle.

| Usage | Premier terminal | Second terminal |
| --- | --- | --- |
| Aller-retour entre les deux stations de la table droite | `./lancer_yaskawa_motoros2.sh salle315 deux pick_place:=true` | `./lancer_yaskawa_motoros2.sh pick-place --cycles 2` |
| Vérifier uniquement les doigts | `./lancer_yaskawa_motoros2.sh salle315 deux pick_place:=true` | `./lancer_yaskawa_motoros2.sh pick-place --gripper-only` |
| Salle 315 avec les deux bras et les rails | `./lancer_yaskawa_motoros2.sh salle315 deux` | |
| HC10 dans un monde vide | `./lancer_yaskawa_motoros2.sh isole hc10` | |

Ajouter `--headless` juste après `deux` ou `hc10` pour exécuter sans fenêtre. Le lanceur utilise le domaine ROS 2 73 par défaut, une partition Gazebo associée et la découverte sur la boucle locale. En cas de changement de `ROS_DOMAIN_ID`, employer la même valeur dans les deux terminaux. Arrêter la simulation précédente avant d'en démarrer une nouvelle.

Le fichier `room315.yaml` règle le cube, les stations de table, la pose du poste Montrac, le décalage par rapport au centre du plateau, les hauteurs d'approche, les amorces de cinématique inverse, la pose de repos et les adresses d'E/S utilisées par l'interface historique. Avec un fichier personnalisé, passer `pick_config:=/chemin/config.yaml` au lancement et `--config /chemin/config.yaml` à la commande de cycle. [Configuration](yaskawa/pick_place/room315.yaml)

### Quel contrôleur fait bouger le bras ?

```text
Cycle Python
  → MoveIt 2 / move_group (cinématique, planification et contrôle des collisions)
  → /yaskawa_RIGHT/arm_controller/follow_joint_trajectory
  → JointTrajectoryController (ros2_control, commandes de position et de vitesse)
  → gz_ros2_control / mfja_yaskawa_gz_hardware/YaskawaGazeboSystem
  → six articulations du HC10 dans Gazebo Harmonic
```

- Le cycle appelle les services MoveIt de cinématique et de planification. Le groupe `DN2P1` reprend la configuration MFJA. KDL résout la cinématique inverse. OMPL planifie l'approche, le transfert vers la navette et le retour au repos. Les services cartésiens calculent les descentes, le levage, le transfert entre stations de table et le retrait. Le TCP `gripper_tcp` est à 118,2 mm de `tool0`. [Lancement MoveIt](yaskawa/moveit_motoros2.launch.py) · [Cycle](yaskawa/pick_place/cycle.py)
- Le client demande `start_point_queue_mode`, active `arm_controller` et appelle `/yaskawa_RIGHT/execute_trajectory`. MoveIt charge le fichier `moveit_controllers.yaml` de PGE et envoie les trajectoires directement à `/yaskawa_RIGHT/arm_controller/follow_joint_trajectory`. L'émulateur continue de fournir les services MotoROS2, les états et le chemin historique utilisé par les tests de compatibilité. Chaque mouvement de manipulation journalise les identifiants des deux buts, l'action observée et l'écart articulaire mesuré. [Architecture et validation](docs/yaskawa-ros2-control.md)
- `arm_controller` charge `joint_trajectory_controller/JointTrajectoryController`. PGE partage sa configuration à 50 Hz entre simulation, mock et matériel. Dans Gazebo, `gz_ros2_control` charge `YaskawaGazeboSystem`, qui expose les commandes de position et de vitesse ainsi que les GPIO de pince. Le HC10DT gauche charge ses contrôleurs homologues sous `/yaskawa_LEFT`. Les stations et le TCP de manipulation concernent le HC10 droit. [Configuration PGE](vendor/PGE/yaskawa/mfja_yaskawa_bringup/config/yaskawa_controllers.yaml) · [Contrôleur de trajectoire ROS 2](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)
- Le client de pince publie une impulsion `Float64MultiArray` dans l'ordre `[init, open, close]` sur `/yaskawa_RIGHT/gripper_controller/commands`. Le `MultiInterfaceForwardCommandController` PGE la transmet au GPIO `gripper`. Un adaptateur de simulation lit son retour d'état, puis commande les doigts prismatiques via le pont Gazebo. Le modèle limite l'effort à 15 N par doigt. Le service `write_single_io` et ses adresses simulées restent disponibles pour les clients historiques. [Client GPIO](yaskawa/pick_place/gripper.py) · [Pince Xacro](yaskawa/pick_place/hc10_gripper.xacro)

### Comment le cycle connaît-il la pose et le contact ?

**Les deux mécanismes sont utilisés.** Gazebo fournit directement les poses des objets simulés et calcule les contacts physiques. `ros_gz_bridge` transporte ces mesures vers ROS 2, où le client prend les décisions du cycle.

| Information | Source dans le simulateur | Usage dans ROS 2 |
| --- | --- | --- |
| Pose du cube dans le monde | `PosePublisher` de Gazebo | `/yaskawa_RIGHT/pick/cube_pose` pour viser le cube et mesurer son déplacement. |
| Pose réelle simulée de la navette | `PosePublisher` de Gazebo | `/yaskawa_RIGHT/pick/shuttle_pose` pour placer la collision dans MoveIt et viser le centre du plateau visible. |
| Position du bras et des doigts | États articulaires Gazebo et `JointStateBroadcaster` de ROS 2 | `/yaskawa_RIGHT/joint_state_broadcaster/joint_states` pour les six axes mesurés, `/yaskawa_RIGHT/pick/joint_states` pour les doigts et le modèle MoveIt. |
| Serrage des deux côtés | Deux capteurs virtuels de contact sur les patins | `left_contact` et `right_contact` sous `/yaskawa_RIGHT/pick/`. Le client exige les deux contacts avec le cube avant de le lever. |
| Appui sur la table ou le plateau Montrac | Capteur virtuel de contact sur la collision du cube | `/yaskawa_RIGHT/pick/support_contact`. Le client identifie le contact entre le cube et le support choisi avant ouverture et le confirme après retrait. |

Il s'agit d'une lecture directe de l'état simulé pour les poses. Une cellule réelle aurait besoin d'un repérage calibré ou d'un système de perception. Le cube reste un corps rigide dans Gazebo. Les contacts et la friction le maintiennent dans la pince, puis la table ou le plateau le supporte. L'objet attaché à l'outil dans la scène MoveIt représente la charge à prendre en compte lors du calcul des collisions. Durant les derniers millimètres de la dépose, seule la paire cube–support est autorisée à se toucher dans MoveIt. La pince s'ouvre après confirmation de l'appui Gazebo et contrôle de l'écart à la cible, avec une tolérance de 2 mm sur le Montrac. [Ponts ROS–Gazebo](yaskawa/room_315_motoros2.launch.py) · [Modèles et capteur de support](yaskawa/pick_place/scene.py)

### Vérifications et dépannage

Arrêter la salle avant de lancer ces tests autonomes. Chaque essai démarre sa propre simulation sans fenêtre et écrit ses journaux dans `.yaskawa/log/`.

```bash
./yaskawa/tests/check.bash salle315 deux
./yaskawa/tests/check.bash pick-gripper deux
./yaskawa/tests/check.bash pick-place deux
./yaskawa/tests/check.bash pick-shuttle deux
./lancer_yaskawa_motoros2.sh python -m pytest -q yaskawa/tests/test_*.py
```

Le rejeu via l’action directe de PGE a posé le cube à **0,52 mm du centre** du Montrac. À l’étape `supported_before_open`, le plateau et les deux doigts touchent le cube. Le cube reste en appui après l’ouverture et le retour au repos. Le déplacement vertical descendant maximal pendant l’ouverture est de 0,24 mm. [Trace du cycle actuel](docs/yaskawa-validation/pge-direct-shuttle.jsonl)

| Symptôme | Vérification |
| --- | --- |
| Le lanceur demande de construire les paquets natifs ou la pile Yaskawa | Reprendre les deux étapes de build depuis la même racine que celle du lanceur. |
| Le lanceur indique qu'une simulation est active | Arrêter l'instance précédente, puis attendre la fermeture de Gazebo. |
| Le cube est déjà sur la navette au démarrage du client | Relancer la salle pour repartir du cube sur la table. |
| La pince reste fermée pendant la dépose | Vérifier la position du cube et le contact du plateau dans les journaux. Le client garde la pince fermée quand l'appui centré est absent. |

### Préparer le passage au robot réel

La branche PGE fournit déjà le manifeste du PC de commande, l'adaptateur `motoros2_hw_interfaces`, le lancement `yaskawa_real.launch.py` et les scripts de mouvement et de pince. Cette chaîne active le mode file de points MotoROS2 pour alimenter le robot avec les consignes position et vitesse de `arm_controller`. Le cycle de démonstration partage les interfaces ROS 2 du bras et de la pince avec ce lancement. Ses mesures de pose et d'appui viennent de Gazebo. Sur la cellule, il faudra les remplacer par des mesures ou des repères calibrés, puis valider le TCP, les doigts, le serrage et les E/S. La configuration du HC10DT gauche reste indépendante de celle du HC10 droit. [Prérequis du PC de commande](vendor/PGE/pge_real_robots.repos) · [Procédure PGE](vendor/PGE/yaskawa/mfja_yaskawa/README.md) · [Vérifications PGE](vendor/PGE/docs/yaskawa/real_robot_checks.md)

### Fichiers à versionner

L'intégration se trouve dans le lanceur, `yaskawa/`, les adaptations natives de la salle 315 et la trace de validation. Le dossier `vendor/PGE/` contient les 94 fichiers de la branche PGE à la révision épinglée. Les overlays compilés, les checkouts téléchargés, les journaux et les verrous restent locaux. `git status --short` et `git diff --check` permettent de contrôler le contenu avant de préparer le commit. [Règles Git](.gitignore)

---

##  Repository Layout

*   `mfja_3rd_floor_description/`: Gazebo worlds, models, meshes, and URDF/SDF assets.
*   `mfja_rail_interfaces/`: Custom ROS 2 interfaces for commands, states, and sensors.
*   `mfja_robot_control_config/`: Shuttle/switch scripts, bridge configurations, and rail kinematic settings.
*   `mfja_3rd_floor_bringup/`: Centralized launch entry points for the full floor, Room 315, and single robot setups.

---

##  Detailed Documentation

For a deep dive into advanced features, please refer to our dedicated documentation files:

*   **[Detailed Feature & API Guide (DETAILED_GUIDE.md)](DETAILED_GUIDE.md)**: Includes step-by-step guides for adding shuttles dynamically, reading sensor feedback, testing industrial robots, and troubleshooting.
*   **[Room 315 Kinematic Rail Network Specs](mfja_robot_control_config/config/room_315_kinematics/README.md)**: Technical details about segment directions, device YAMLs, and sensor cookbook testing.
*   **[HTML Runbook](runbook.html)**: A focused visualization and operational guide.
