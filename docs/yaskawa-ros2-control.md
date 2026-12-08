# Contrôle ROS 2 du pick-and-place MFJA

## Audit avant modification

Branche de travail `feature/pge-direct-pick-place`, issue de `pge/main` à `952fa88`. Référence du contrôleur PGE `2bb241f`. Le code applicatif de la branche indépendante `pick-place-ros2-control` a été examiné à `45b131e`, avec son commit parent `058efa5`.

| Composant | Implémentation initiale MFJA | Implémentation PGE | Modification nécessaire |
| --- | --- | --- | --- |
| Contrôleur du bras | `arm_controller` PGE derrière l’action de l’émulateur | `JointTrajectoryController`, 50 Hz, six joints avec `position` et `velocity` | Réutiliser la configuration commune telle quelle |
| Exécution MoveIt | Action `/<robot>/follow_joint_trajectory` de l’émulateur | Action `/<robot>/arm_controller/follow_joint_trajectory` | Sélectionner la configuration PGE dans le lancement du pick-and-place |
| Modes de mouvement | Le client demande `start_traj_mode` et l’émulateur pilote le contrôleur | `start_point_queue_mode`, puis activation explicite de `arm_controller` | Reprendre la gestion du mode dans le client du pick-and-place et conserver le mode historique |
| Matériel du bras | `YaskawaGazeboSystem` de PGE adapté au lancement de la salle | Même plugin en simulation, `motoros2_hw_interfaces` sur le réel | Conserver les plugins et vérifier les revendications du contrôleur pendant l’exécution |
| Pince | Service `write_single_io` de l’émulateur vers deux doigts prismatiques Gazebo | `gripper_controller` sur GPIO `init`, `open`, `close`, avec état dynamique | Réutiliser le client GPIO du collègue et adapter l’état du matériel simulé aux doigts |
| Cycle et scène | Cube dynamique, contacts de doigts et de navette, géométrie de collision MoveIt | Séquence compatible ros2_control, scène MoveIt du démonstrateur | Conserver la physique, vérifier aussi l’appui sur table et remplacer la couche de commande |
| Robots | HC10 à droite et HC10DT à gauche, avec namespaces indépendants | Descriptions et contrôleurs déclinés par robot | Limiter la validation aux stations et au TCP calibrés du HC10 droit |

## Chaîne d’exécution

```text
Cycle MFJA → services IK, OMPL et cartésien de MoveIt 2
          → /yaskawa_RIGHT/execute_trajectory
          → /yaskawa_RIGHT/arm_controller/follow_joint_trajectory
          → JointTrajectoryController (PGE, 50 Hz, position + velocity)
             ├─ YaskawaGazeboSystem → Gazebo Harmonic
             └─ sur le réel : motoros2_hw_interfaces → MotoROS2 point queue → armoire Yaskawa
```

Le lancement du cycle utilise le `moveit_controllers.yaml` de PGE. Le client demande `start_point_queue_mode`, active `arm_controller`, contrôle ses douze interfaces revendiquées et utilise les états publiés par le `JointStateBroadcaster`. Il désactive le contrôleur avant de quitter la file de points avec `stop_traj_mode`. L’émulateur gère cette transition et expose `robot_status`. Le profil historique conserve l’action simulée `/<namespace>/follow_joint_trajectory`.

Le client réutilise la validation des trajectoires MFJA, avec les limites URDF et le contrôle de l’interpolation, avant l’envoi à MoveIt. Il sélectionne explicitement `arm_controller` dans le but MoveIt. Les traces d’exécution donnent la requête de planification, l’identifiant du but MoveIt, le nouvel identifiant observé sur le statut de l’action directe ainsi que les buts observés sur l’action historique pendant le même mouvement. Elles contiennent aussi la cible et la mesure des six axes, en radians. Les tests vérifient que l’action directe a reçu et terminé le but, que l’action historique est restée inactive et que l’écart articulaire final est inférieur ou égal à 0,02 rad.

Le client de pince reprend le protocole de `mfja_yaskawa_pick_place` à `45b131e`. Il envoie `[init, open, close]` sur `gripper_controller/commands`, vérifie l’état GPIO et retombe à zéro entre deux impulsions. Le matériel Gazebo existant expose les mêmes trois GPIO que PGE. Un adaptateur lit les fronts montants du diffuseur d’états et pilote les deux doigts via le pont Gazebo déjà en place. Les commandes historiques d’E/S de la pince restent disponibles dans l’émulateur pour les essais de compatibilité et ne font pas partie du cycle.

Le cube est un corps rigide libre sous gravité. Le cycle lit directement les poses simulées du cube et de la navette. Il vérifie le serrage grâce aux capteurs virtuels de contact sur les deux patins. Après la prise physique, l’objet attaché est la représentation de la charge dans la scène de collisions MoveIt. Lors de la dernière descente, seule la paire cube–support peut entrer en contact dans MoveIt. La matrice de collisions initiale est rétablie à la fin de la dépose. Le client exige un contact Gazebo daté de la descente finale, âgé d’au plus 250 ms de temps simulé, et un cube à moins de 0,2 mm de la hauteur d’appui. Après l’ouverture et le retour au repos, il vérifie de nouveau le contact. À la descente finale, il peut refaire une approche verticale d’un millimètre à vitesse réduite si aucun contact récent n’arrive. Il garde la pince fermée si cet appui reste incertain. La navette de dépose représente une navette immobilisée au poste de chargement.

## Différences avec le matériel

| Élément | Simulation MFJA | Passage sur la cellule physique |
| --- | --- | --- |
| Bras et mode de mouvement | `YaskawaGazeboSystem` applique les commandes des joints dans Gazebo. L’émulateur fournit le mode et l’état | `motoros2_hw_interfaces` fournit des points position/vitesse à l’armoire via MotoROS2. La file, le temps de communication et les états de sécurité doivent être validés en cellule |
| Pince | GPIO simulé, deux doigts de 40 mm de course, 15 N par doigt, modèle de friction | Mappage des E/S et acquittement à confirmer, géométrie des doigts, ouverture et effort à mesurer |
| Pose et appui | Poses exactes de Gazebo et capteurs virtuels de contact | Repérage et acquisition des poses à calibrer, stratégie d’appui et de confirmation de prise à valider avec les capteurs disponibles |
| Repères et collision | TCP simulé à 118,2 mm, stations A et B et navette centrée, maillages de la salle | Mesure du TCP et des repères robot/table/navette, contrôle de l’encombrement et des limites collaboratives |
| Robots | HC10 à droite et HC10DT B10 à gauche, avec URDF, contrôleurs et états séparés | Les interfaces se déclinent par namespace. Le HC10DT nécessite ses propres stations, repères, TCP et limites de cellule avant un essai de manipulation |

`vendor/PGE` est identique à l’arbre Git de `2bb241f` (arbre `3879252a6ddfec376541d4f352839615af4990c1`). Les deux fichiers YAML PGE de contrôle et d’exécution MoveIt installés sont identiques aux originaux. Les adaptations concernent le lancement et l’application simulée. Le patch Gazebo augmente uniquement le délai d’activation des contrôleurs au démarrage (de 5 s à 30 s). Le client attend que le contrôleur du bras soit configuré et inactif avant de demander la file de points.

## Rejouer les essais

Depuis la racine qui contient le lanceur et les overlays ROS 2 déjà construits, fermer l’instance graphique puis lancer chaque essai.

```bash
./yaskawa/tests/check.bash pick-gripper deux
./yaskawa/tests/check.bash pick-place deux 2
./yaskawa/tests/check.bash pick-shuttle deux
./yaskawa/tests/check.bash salle315 deux
./lancer_yaskawa_motoros2.sh python -m pytest -q yaskawa/tests/test_*.py
```

Le lanceur d’essai démarre Gazebo sans interface graphique, utilise les espaces de noms des deux bras et conserve `launch.log` et `result.jsonl` sous `.yaskawa/log/`. Les lignes `*_execution` relient la requête MoveIt au but reçu par `arm_controller`. Les lignes `supported_before_open`, `release` et `done` documentent l’appui du cube, son mouvement éventuel à l’ouverture et l’écart à la cible après retrait.

## Fichiers modifiés

| Fichier | Modification |
| --- | --- |
| `yaskawa/moveit_motoros2.launch.py` | Configuration d’exécution MoveIt de PGE dans le profil pick-and-place |
| `yaskawa/moveit_goal.py` | Client d’exécution partagé et sélection explicite du contrôleur pour le chemin direct |
| `yaskawa/pick_place/ros2_control.py` | Cycle de vie point queue, validation des interfaces et preuve d’exécution |
| `yaskawa/pick_place/gripper.py` | Client GPIO repris de la branche du collègue |
| `yaskawa/pick_place/gazebo_gripper.py` | Adaptation entre état GPIO simulé et articulation des doigts |
| `yaskawa/patches/PGE.patch` | Délai d’activation des contrôleurs adapté au chargement du monde Gazebo |
| `yaskawa/room_315_motoros2.launch.py` | Lancement de l’adaptateur et pont des contacts du cube dans les deux modes |
| `yaskawa/pick_place/cycle.py`, `scene.py` | Pince PGE, mesure des axes du contrôleur, dépose sur support vérifiée |
| `yaskawa/tests/check.bash`, `test_pick_place_model.py` | Vérification autonome de la pince et contrôle du capteur de support |
| `README.md`, `docs/yaskawa-ros2-control.md`, `docs/yaskawa-validation/` | Installation, architecture et preuves d’essai |

Les documents du workspace `AGENTS.md`, `docs/AI_STATE.md`, `docs/YASKAWA_INTEGRATION.md` et `docs/YASKAWA_PICK_PLACE.md` décrivent aussi le nouveau profil.

## Tests de non-régression

| Vérification | Résultat |
| --- | --- |
| Tests Python MFJA et PGE du mode de mouvement | PASS, 14 tests |
| Tests C++ PGE du système matériel Gazebo | PASS, 6 tests |
| Interface MotoROS2 des deux bras en salle 315 | PASS, 24 contrôles. Les trajectoires, rejets de commandes invalides et tests d’indépendance des namespaces passent. Écart maximal mesuré dans Gazebo de 0,000043 rad. [Trace](yaskawa-validation/pge-direct-motoros2.jsonl) |
| Deux voies Montrac en salle 315 | PASS, 13 contrôles. Aiguillages, capteurs, arrêt et reprise aux stoppers, retrait de navettes et anti-collision entre navettes. [Trace](yaskawa-validation/pge-direct-rails.jsonl) |

Les essais de régression des rails et du serveur MotoROS2 ont utilisé la salle avec les deux bras et la découverte locale sur le domaine ROS 2 74. L’audit des rails a gardé les mêmes scénarios et seuils. Son délai maximal d’attente d’un intervalle de temps simulé a été allongé après un premier dépassement pendant deux essais Gazebo simultanés.

## Validation de la manipulation

La pince seule passe de 40 mm à 2,5 mm par doigt puis franchit le seuil de réouverture à 37,5 mm. Le test vérifie les impulsions `init`, `close` et `open` et le mouvement des doigts. [Trace GPIO et positions Gazebo](yaskawa-validation/pge-direct-gripper.jsonl)

Sur le Montrac, le cube a été soulevé de 85,00 mm et déplacé de 1 066,40 mm dans le plan horizontal avant la descente. Le glissement maximal par rapport à la pince est de 1,26 mm. À la fin du cycle, le cube est à 0,52 mm du centre du plateau et repose dessus. Le capteur a confirmé l’appui avant l’ouverture. Le déplacement vertical descendant maximal pendant l’ouverture est de 0,24 mm. Les huit buts du contrôleur direct ont réussi et aucun but n’a été observé sur l’action historique. [Trace Montrac](yaskawa-validation/pge-direct-shuttle.jsonl)

| Cycle sur table | Levage | Déplacement horizontal | Glissement maximal dans la pince | Écart 3D après retour au repos | Mouvement descendant à l’ouverture |
| --- | ---: | ---: | ---: | ---: | ---: |
| A → B | 85,00 mm | 110,02 mm | 1,49 mm | 0,65 mm | 0,042 mm |
| B → A, dans la même instance | 85,00 mm | 109,99 mm | 1,49 mm | 0,44 mm | 0,000 mm |

L’aller-retour sur table a été exécuté dans une nouvelle instance, après l’arrêt de la salle en mode Montrac. Les deux déposes passent, avec appui confirmé avant l’ouverture et après le retour du bras au repos. Les 24 mouvements des trois cycles ont reçu un but réussi sur l’action directe, sans nouveau but sur l’action historique. L’écart maximal par rapport à la cible articulaire est de 0,000080 rad. [Trace des deux cycles sur table](yaskawa-validation/pge-direct-table.jsonl) · [Extraits des journaux MoveIt et du contrôleur](yaskawa-validation/pge-direct-actions.txt)

Les journaux intermédiaires du workspace se trouvent dans `audit/yaskawa-direct/`. Ils conservent le dépassement de délai sous charge, le démarrage où le contrôleur du bras n’était pas encore configuré et les essais où la fenêtre de contact précédente était trop courte.

## Suite et limites observées

La fermeture de la salle peut encore afficher des traces de pile dans MoveIt et dans le superviseur de convoyeur. Elles se produisent pendant l’arrêt, après la fermeture de la file de points dans les essais terminés. La nouvelle instance a rechargé les modèles et les contrôleurs.

La validation porte sur le HC10 droit dans Gazebo et la navette au poste d’arrêt. Pour une validation matérielle restent la calibration du TCP et des repères, la confirmation du mappage et des retours GPIO, le repérage du cube et de la navette ainsi que des essais supervisés de serrage et d’appui. La circulation de la navette avec sa charge reste une étape distincte.
