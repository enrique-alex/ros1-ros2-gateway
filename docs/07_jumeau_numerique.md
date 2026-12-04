# 07 — Jumeau Numérique « NedTwin » (Audit R2026b, Architecture & Budgets)

## 1. Finalité : les quatre verbes du jumeau numérique

Contrairement à une simple visionneuse 3D passive, **NedTwin** (`matlab_client/+nedtwin/`) couple en temps réel le bras **Niryo Ned / Ned 2** (ou tout robot ROS 1 générique) et la **passerelle embarquée Raspberry Pi 4 (`ros1_bridge` + Watchdog + Façade)** autour de quatre fonctions d'ingénierie :

1. **Refléter** : afficher à 30 FPS non bloquants la posture réelle maillée STL (`/joint_states`), la proximité des butées articulaires et l'état interne de chaque maillon de la passerelle (`Ned ROS 1 → ros1_bridge RPi 4 → Fast DDS Unicast → MATLAB`).
2. **Anticiper** : superposer dans la même scène 3D le robot **réel** (opaque), la dernière **consigne envoyée** (fantôme bleu) et la **prévisualisation** d'une trajectoire planifiée (fantôme orange animé), verrouillée en amont par une **porte de sécurité (`SafetyGate`)** à 5 critères.
3. **Diagnostiquer** : quantifier en continu l'écart consigne / réel (erreur RMS, erreur crête, temps d'établissement par axe, trace 3D du TCP prévu vs réel, histogramme de période/latence DDS).
4. **Rejouer** : enregistrer les sessions côté PC Windows (`.mat` + `.csv`, **0 octet sur la microSD de la RPi 4**) et les relire hors ligne (`×0,25` à `×4`) comme outil d'analyse post-essai et plan de secours de soutenance, avec export vidéo MP4/GIF.

---

## 2. Audit du code existant & Vérification empirique des API MATLAB R2026b

### 2.1 Confirmation et compléments au diagnostic initial

L'audit en lecture seule du dépôt (`monitor_joint_states.m`, `connect_robot.m`, `send_trajectory.m`, `mock_ned_local.m`, `niryo_ned.urdf`, `sync_urdf_from_refs.ps1`, `network_watchdog.py`) et du dépôt de référence `C:\Projets\_refs\ned_ros` confirme les 5 constats initiaux et révèle **4 écarts techniques supplémentaires** corrigés par cette conception :

| # | Constat initial | Vérification dans le code | Écart supplémentaire identifié lors de l'audit |
| --- | --- | --- | --- |
| 1 | `matlab_client/urdf/meshes` absent → rendu en primitives grossières | **Confirmé** (`Test-Path = False`) | `sync_urdf_from_refs.ps1` ne générait un URDF STL que pour `ned` (`$Model -eq "ned"`). Or **Ned 2 possède une cinématique articulaire ET des rotations STL (`rpy`) différentes de Ned 1** (`base_link.stl` tourné de $-\pi/2$ en X, `arm_link.stl` de $\pi$ en Y, etc. dans `niryo_ned2.urdf.xacro`). |
| 2 | `receive()` bloquant dans le thread UI (10 FPS max) | **Confirmé** (`monitor_joint_states.m` l. 119, `MaxGuiFps = 10`) | `send_trajectory.m` (l. 94) appelle également `receive(conn.jointSub, 1.0)` bloquant avant envoi, ce qui gèlerait l'UI d'une seconde à chaque commande si on ne lui fournit pas l'état courant issu du buffer non bloquant. |
| 3 | `figure` + `subplot` passifs sans modes ni interactions | **Confirmé** (`monitor_joint_states.m` l. 64–67) | Durée figée (`DurationSec`), aucune gestion de cycle de vie multi-modes (`LIVE` / `MOCK` / `REPLAY`), aucun bouton d'arrêt d'urgence `/gateway/ned/stop`. |
| 4 | Aucune anticipation, aucun diagnostic, aucun enregistrement | **Confirmé** | **Piège critique découvert :** `niryo_ned.urdf` contient **0 balise `<collision>`** (`Collisions = 0` vérifié sous MATLAB). Appeler `checkCollision` tel quel retournerait toujours `false` (fausse sécurité). À l'inverse, charger les STL bruts sans la matrice d'exclusion MoveIt (`niryo_ned.srdf`) déclenche un faux positif à `q = 0` entre `forearm_link` et `hand_link` (enveloppes convexes). |
| 5 | Passerelle invisible dans le jumeau | **Confirmé** (`getWatchdogState` et `/gateway/heartbeat` jamais lus dans `monitor_joint_states.m`) | **Critique honnête sur le RTT :** `network_watchdog.py` consomme `/gateway/matlab_heartbeat` sans ré-émettre son horodatage monotone, et publie `/gateway/heartbeat` avec l'horloge murale de la RPi (`clock.now()`). Sans PTP/NTP sub-milliseconde sur le LAN isolé `192.168.10.0/24`, soustraire deux horloges distinctes mesurerait un décalage d'horloge et non un RTT. Voir § 3.4 pour la solution exacte. |

### 2.2 Matrice de compatibilité des API MATLAB R2026b (`26.2.0.3433840 Update 1`)

Toutes les API envisagées ont été testées expérimentalement sur le poste cible (`ROS Toolbox 26.2`, `Robotics System Toolbox 26.2`, RAM libre mesurée entre **1,35 Go et 1,55 Go** au repos) :

| API / Fonctionnalité | Statut R2026b vérifié | Mesure d'audit (à chaud) | Décision d'architecture retenue |
| --- | --- | --- | --- |
| `uifigure` + `uiaxes` + `uigridlayout` | **Disponible & stable** | Export PNG `exportapp` OK (97 Ko), `getframe` OK | Socle de `nedtwin.App` (100 % `.m` versionnable, **0 `.mlapp` binaire**). |
| `interactiveRigidBodyTree` dans `uifigure` | **INCOMPATIBLE** | Erreur `UnmatchedParameter` sur `'Parent'` / `'VizAxes'` : l'objet crée obligatoirement sa propre `figure` classique | **Remplacement retenu :** panneau double dans `uifigure` (curseurs articulaires 6 axes **+** saisie cartésienne `X,Y,Z,R,P,Y` avec trièdre cible 3D dans `uiaxes` couplé à `inverseKinematics` pré-instancié). |
| `show(rbt, q, 'Parent', uiax, 'FastUpdate', true)` | **Compatible 1 robot**, mais rigide pour 3 robots transparents | `15,5 ms/image` (1 robot) | **Remplacement supérieur retenu :** graphe de scène direct à **3 arbres `hgtransform`** (`Réel` opaque, `Consigne` bleu $\alpha=0,25$, `Prévu` orange $\alpha=0,34$) mis à jour par cinématique directe analytique/matricielle sans surcoût OOP `getTransform`. |
| `checkCollision(rbt, q, worldObj, 'SkippedSelfCollisions','parent','Exhaustive','on')` | **Disponible** | `11,7 ms` / pose à chaud (`328 ms` au 1er appel JIT) | Exécuté uniquement à la validation de trajectoire (sur *K* poses clés échantillonnées, jamais dans le timer 30 FPS), filtré par la matrice officielle `niryo_ned.srdf` / `niryo_ned2.srdf`. |
| `geometricJacobian(rbt, q, endEffector)` | **Disponible** | `< 3 ms` à chaud (`26,5 ms` au 1er appel) | Calcul de l'indice de manipulabilité de Yoshikawa $\mu(q) = \sqrt{\max(0, \det(J J^\top))}$ et de $\sigma_{\min}(J)$. |
| `inverseKinematics('RigidBodyTree', rbt)` | **Disponible** | `12,5 ms` / résolution à chaud (`1,42 s` à l'instanciation) | Solveur instancié **une seule fois** au chargement du robot et mis en cache dans `TrajectoryPlanner`. |
| `quinticpolytraj` & `trapveltraj` | **Disponibles** | `< 5 ms` à chaud pour `6×50` points | Support des deux profils (quintique $C^2$ par défaut, trapézoïdal en option). |
| `ros2subscriber(..., @callback)` | **Disponible** | Zéro blocage UI | Tous les abonnés écrivent dans `StateBuffer` / `GatewayHealth` en $O(1)$ ; aucun `receive()` dans la boucle de rendu. |
| `ros2svcclient` / `ros2svcserver` (`std_srvs/Trigger`, `SetBool`) | **Disponibles** | Appel local mesuré à `87,4 ms` | Utilisés pour `/gateway/ned/stop`, `/gateway/ned/calibrate`, `/gateway/ned/learning_mode` (et simulés fidèlement en mode `MOCK`). |
| `loadrobot("universalUR5e", "DataFormat", "column")` | **Disponible hors-ligne** | 12 corps chargés nativement | Utilisé en P2 pour démontrer la généricité multi-robots de la passerelle (`TEST-08`). |
| `VideoWriter` (`MPEG-4`) + `imwrite` (`gif`) | **Disponibles** | Profil `MPEG-4` présent sous Windows 11 | Utilisés en P2 pour l'export MP4 et GIF de démonstration. |
| Empreinte RAM `ros2node` (`libmwros2server.exe`) | **Vigilance haute** | ~80–120 Mo par processus `ros2node` externe | **Règle stricte :** 1 seul `ros2node` client dans `NedTwin` (+ 1 nœud mock uniquement en mode `MOCK`), destruction immédiate (`delete`) lors des bascules vers `REPLAY` ou à la fermeture. |

---

## 3. Conception Architecturale & Flux de Données

### 3.1 Schéma d'architecture et flux temps réel (Mermaid)

```mermaid
flowchart LR
    subgraph Sources["Sources de données (bascule à chaud sans redémarrer)"]
        LIVE["Mode LIVE\nPasserelle RPi 4\n(ros1_bridge + Watchdog + Façade Ned)"]
        MOCK["Mode MOCK\nmock_ned_local.m\n(50 Hz + services simulés)"]
        REPLAY["Mode REPLAY\nSession .mat / .csv\n(×0.25 à ×4)"]
    end

    subgraph Callbacks["Couche Acquisition Non Bloquante (0 receive UI)"]
        SUB_JS["Callback /joint_states"]
        SUB_GW["Callbacks /gateway/watchdog_state\n/gateway/heartbeat(+_echo)\n/gateway/ned/status_json"]
    end

    subgraph Core["Noyau Métier +nedtwin/ (100 % testable sans écran)"]
        BUF["StateBuffer\nBuffer circulaire préalloué\n(6 min @ 50 Hz, erreurs suivi)"]
        GWH["GatewayHealth\nSynoptique 4 étages\nHz, âge, gigue, pertes, RTT"]
        PLAN["TrajectoryPlanner\nCible articulaire ou IK\nquinticpolytraj / trapveltraj"]
        SAFE["SafetyGate (5 verrous)\nBornes · Vitesse · Auto-collision SRDF\nTable Z=0 · Singularité Yoshikawa"]
        REC["Recorder\nExport .mat/.csv/.mp4/.gif\nLecteur temporel REPLAY"]
    end

    subgraph UI["Interface NedTwin (uifigure + Timer fixe 30 FPS BusyMode='drop')"]
        REND["SceneRenderer (uiaxes 3D)\n3 robots hgtransform :\nRéel (STL) + Consigne (Bleu) + Prévu (Orange)\nTraces TCP + Enveloppe travail"]
        GAUGES["Panneau Articulaire\n6 jauges seuillées + courbes 10 s"]
        DIAG["Panneau Passerelle & Diagnostic\nSynoptique vivant + RMS/Max/Ts + Histogramme"]
        ESTOP["ARRÊT D'URGENCE\n/gateway/ned/stop"]
    end

    LIVE --> SUB_JS & SUB_GW
    MOCK --> SUB_JS & SUB_GW
    SUB_JS --> BUF
    SUB_GW --> GWH
    BUF --> REC
    REPLAY --> REC --> BUF

    PLAN --> SAFE
    SAFE -- "5/5 VERT uniquement" --> CMD["send_trajectory / JointTrajectory"]
    SAFE -- "Prévisualisation" --> REND
    CMD --> LIVE & MOCK
    CMD --> BUF

    BUF -- "Timer 30 FPS (O(1))" --> REND & GAUGES & DIAG
    GWH -- "Cadence 5 Hz" --> DIAG
    ESTOP -- "Prioritaire" --> LIVE & MOCK
```

### 3.2 Maquette de l'interface `NedTwin` (`uifigure` 1440×860, responsive `uigridlayout`)

```text
+----------------------------------------------------------------------------------------------------------------------+
|  NEDTWIN — Jumeau Numérique ROS 1 <-> ROS 2   | Mode: [LIVE|MOCK|REPLAY] | Modèle: [Ned 1|Ned 2|UR5e|URDF...]        |
|  État: [● NOMINAL / DÉGRADÉ / SIMULATION]     | 30.0 FPS · 11 ms/img · Latence 18 ms · RAM +145 Mo | [ARRÊT URGENCE] |
+---------------------------------------------------------------+------------------------------------------------------+
|                                                               |  JUMEAU DE LA PASSERELLE (Temps réel)                |
|   SCÈNE 3D INDUSTRIELLE (uiaxes, éclairage Gouraud, sol Z=0)  |  +----------+   +------------+   +-------+   +-----+ |
|                                                               |  | Ned ROS1 |-->| RPi Bridge |-->|  DDS  |-->| UI  | |
|      [Robot Réel : STL couleurs Niryo opaques]                |  | STANDBY  |   | WD: OK     |   |49.9 Hz|   |30FPS| |
|      [Fantôme Consigne : STL bleu semi-transparent]           |  | âge 20ms |   | Hb 4.0 Hz  |   |σ=1.2ms|   |11 ms| |
|      [Fantôme Prévisualisation : STL orange animé]            |  +----------+   +------------+   +-------+   +-----+ |
|      [Trace TCP réelle (cyan) vs prévue (orange pointillé)]   |  RTT Heartbeat: 2.4 ms | Pertes: 0.0 % | [Calibrer]  |
|      [Option : Enveloppe de travail 3D translucide]           |  [Learning Mode] [x] DryRun (test sans mouvement)    |
|                                                               +------------------------------------------------------+
|   Caméra: [Iso][Face][Côté][Dessus] [x]Repères [ ]Enveloppe   |  ONGLETS D'INGÉNIERIE (uitabgroup)                   |
+---------------------------------------------------------------+  [ 1. Axes (6) | 2. Planifier & Sécurité | 3. Diag ] |
|  ENREGISTREUR DE VOL & REPLAY (PC Windows uniquement)         |  --------------------------------------------------  |
|  [● REC (120s)] [Exporter .mat/.csv] [Charger...] [MP4/GIF]   |  • Onglet 1 : 6 jauges (vert/orange/rouge) + courbes |
|  [▶/⏸] [=======●--------------------] 00:14.2 / 00:45.0 [×1▼] |  • Onglet 2 : Sliders q1..q6 / Pose IK (X,Y,Z,R,P,Y) |
+---------------------------------------------------------------+    Profil [Quintique▼] Durée [2.5s] [Prévisualiser]  |
                                                                |    Porte SafetyGate :                                |
                                                                |      [●] Limites articulaires (marge 2.0°)           |
                                                                |      [●] Vitesse max (0.62 / 1.00 rad/s)             |
                                                                |      [●] Auto-collision SRDF (aucun contact)         |
                                                                |      [●] Plan de table Z >= 5 mm (marge 42 mm)       |
                                                                |      [●] Singularité (μ = 0.0084 > seuil)            |
                                                                |    [        ENVOYER AU ROBOT (verrouillé si ≠ 5/5) ] |
                                                                |  • Onglet 3 : Tableau RMS / Max / Ts + Graphe erreur |
                                                                |    + Histogramme de période/latence DDS              |
                                                                +------------------------------------------------------+
```

### 3.3 Plan des classes du package `matlab_client/+nedtwin/`

| Fichier / Classe | Responsabilité unique | Dépendance UI | Testé par `matlab.unittest` |
| --- | --- | --- | --- |
| `+nedtwin/launch.m` | Point d'entrée public : `app = nedtwin.launch('Mode','mock','Model','ned')` | Oui (délègue à `App`) | Test intégration |
| `+nedtwin/RobotModelSpec.m` | Catalogue et chargeur paramétrable (`ned`, `ned2`, `ur5e`, `custom` URDF), synchronisation optionnelle des STL depuis `_refs`, couleurs Niryo par corps, matrice d'auto-collision SRDF, mappage bidirectionnel des noms d'axes, cache d'enveloppe de travail | **Aucune** | Oui (`TestRobotModelSpec`) |
| `+nedtwin/StateBuffer.m` | Buffer circulaire préalloué (`handle`) alimenté par callbacks : positions/vitesses réelles, consignes interpolées, cinématique directe TCP, métriques d'erreur de suivi (RMS, crête, temps d'établissement), statistiques de cadence/gigue/pertes | **Aucune** | Oui (`TestStateBuffer`) |
| `+nedtwin/GatewayHealth.m` | État de santé des 4 maillons de la passerelle (`/gateway/watchdog_state`, `/gateway/heartbeat`, `/gateway/heartbeat_echo`, `/gateway/ned/status_json`), calcul RTT monotone, détection de mode dégradé (< 1,5 s) | **Aucune** | Oui (`TestGatewayHealth`) |
| `+nedtwin/SafetyGate.m` | Porte de sécurité pré-envoi à 5 contrôles (bornes + marge, vitesse crête, auto-collision `checkCollision` filtrée SRDF, collision table `Z <= 0`, proximité de singularité via `geometricJacobian`), diagnostic explicite en français | **Aucune** | Oui (`TestSafetyGate`) |
| `+nedtwin/TrajectoryPlanner.m` | Saisie cible articulaire ou cartésienne (`inverseKinematics` mis en cache), génération `quinticpolytraj` / `trapveltraj`, orchestration `SafetyGate` → `send_trajectory` / publication multi-points (`DryRun` inclus) | **Aucune** | Oui (`TestTrajectoryPlanner`) |
| `+nedtwin/Recorder.m` | Enregistrement continu vers `.mat` et `.csv` horodatés (PC Windows), relecture déterministe (`REPLAY` ×0,25 à ×4), export vidéo `.mp4` et `.gif` | Minimale (`uifigure` pour MP4/GIF) | Oui (`TestRecorder`) |
| `+nedtwin/SceneRenderer.m` | Rendu 3D haute performance sur `uiaxes` : sol quadrillé, éclairage Gouraud double source, 3 arbres `hgtransform` STL (`Réel`, `Consigne`, `Prévisualisation`), traces 3D TCP, trièdre cible IK, nuage d'enveloppe de travail | `uiaxes` | Test intégration |
| `+nedtwin/App.m` | Application `uifigure` complète, bascule à chaud `LIVE` / `MOCK` / `REPLAY`, timer unique 30 FPS (`BusyMode='drop'`), arrêt d'urgence `/gateway/ned/stop`, fermeture propre (`onCleanup` / `delete`) | `uifigure` | Test intégration + captures |
| `src/monitor_joint_states.m` | Façade rétrocompatible (console/headless ou fenêtre légère, mêmes arguments et struct `summary` qu'auparavant) s'appuyant sur les briques `+nedtwin/` | Optionnelle | Oui (`TEST-03` / `TEST-10`) |

### 3.4 Justification critique sur la mesure du RTT Heartbeat (`rpi_bridge`)

Conformément à la règle 6 de la mission (*« Ne touche pas à `rpi_bridge/` sauf si une donnée indispensable au jumeau manque. Dans ce cas, propose la modification et justifie-la »*) :

- **Problème constaté :** `network_watchdog.py` reçoit `/gateway/matlab_heartbeat` (`std_msgs/Header`) contenant l'horodatage monotone émis par MATLAB (`toc(hbT0)`), mais ne le renvoie jamais. Calculer `t_windows - stamp_rpi` sur `/gateway/heartbeat` mélangerait la latence réseau avec la dérive d'horloge NTP entre Windows et la Raspberry Pi 4 (souvent plusieurs dizaines ou centaines de millisecondes hors Internet), produisant un **faux RTT** contraire à l'exigence d'honnêteté métrologique.
- **Proposition documentée pour le binôme (`rpi_bridge/` laissé 100 % intact sur cette branche) :** dans `rpi_bridge/facade_nodes/watchdog/network_watchdog.py`, ajouter un éditeur optionnel `/gateway/heartbeat_echo` (`std_msgs/Header`, `BestEffort`) dans `_on_matlab_hb` recopiant `msg.stamp` tel quel et plaçant l'état du watchdog dans `frame_id` (~8 lignes, 0 nouveau paquet). Côté MATLAB, `GatewayHealth` écoute déjà `/gateway/heartbeat_echo` et calcule alors `RTT = toc(hbT0) - echo.stamp` sur **sa propre horloge monotone unique** (précision < 0,1 ms, valide `REQ-PERF-03` et `TEST-05`).
- **Résilience immédiate sans toucher à `rpi_bridge/` :** en mode `MOCK`, `mock_ned_local.m` publie cet écho monotone (ainsi que `/gateway/watchdog_state`, `/gateway/heartbeat`, `/gateway/ned/status_json` et le service `/gateway/ned/stop`). En mode `LIVE` face au conteneur RPi actuel sans écho, `GatewayHealth` affiche honnêtement `RTT : N/A (écho RPi absent)` tout en mesurant la fréquence, l'âge et la gigue de `/gateway/heartbeat` (4 Hz).

---

## 4. Budgets de Performance & Sobriété Mémoire

Script de mesure automatisé fourni : `matlab_client/tests/benchmark_nedtwin_budgets.m`.

| Indicateur | Budget exigé | Valeur mesurée (`MOCK` sur ce poste) | Statut |
| --- | --- | --- | --- |
| Temps de rendu moyen par image (30 FPS) | **≤ 33,0 ms** | *À mesurer à l'étape 6* | En attente recette |
| Surcoût mémoire MATLAB (`NedTwin` actif) | **< 400 Mo** | *À mesurer à l'étape 6* | En attente recette |
| Latence d'affichage (`réception → pixel` en `MOCK`) | **< 100 ms** | *À mesurer à l'étape 6* | En attente recette |
| Blocage maximal du thread UI en régime établi | **≤ 200 ms** | *À mesurer à l'étape 6* | En attente recette |

### Choix d'optimisation garantissant ces budgets sur 1,35–2,8 Go de RAM libre

1. **Découplage des cadences d'affichage dans le timer 30 FPS** :
   - **30 Hz (chaque tick)** : lecture $O(1)$ du compteur `StateBuffer.WriteCount`, mise à jour des matrices $4\times 4$ des `hgtransform` 3D ayant réellement bougé, mise à jour de la trace 3D du TCP (`XData`/`YData`/`ZData` préalloués).
   - **10 Hz (1 tick sur 3)** : rafraîchissement des 6 jauges articulaires et de la fenêtre glissante des courbes temporelles (`YData` sur vecteur fixe de 250 points au lieu d'accumuler des milliers de points dans `animatedline`).
   - **4 Hz (1 tick sur 8)** : rafraîchissement des cartes textuelles du synoptique passerelle, du tableau RMS/Max et de l'histogramme de latence.
2. **Préallocation intégrale** : `StateBuffer` alloue une seule fois ses matrices `double` à l'initialisation (~3,2 Mo pour 18 000 échantillons à 50 Hz = 6 minutes). Aucune concaténation `[a, b]` dans les callbacks ROS 2 ni dans le timer.
3. **Unicité des nœuds DDS** : réutilisation d'un seul `ros2node` client par session `LIVE`/`MOCK`, et libération explicite (`delete`) dès le passage en `REPLAY` pour terminer immédiatement `libmwros2server.exe`.

---

## 5. Limites connues & Périmètre restant à valider sur matériel réel

1. **`interactiveRigidBodyTree` absent de `uifigure`** : remplacé par un éditeur cartésien `(X,Y,Z,R,P,Y)` + trièdre 3D + `inverseKinematics` en cache, plus prévisible et compatible `uifigure`.
2. **Modèle exact de Polytech Lille (`Ned 1` vs `Ned 2`)** : sélecteur instantané dans la barre supérieure (`Model = 'ned' | 'ned2'`) + mode d'intersection conservatrice des butées articulaires tant que l'inventaire physique n'est pas confirmé en salle de TP.
3. **Validation physique restant à effectuer à Polytech Lille** :
   - Mesure du RTT `/gateway/heartbeat_echo` sur lien Ethernet réel Windows ↔ RPi 4 ;
   - Vérification de l'arrêt physique `/gateway/ned/stop` en cours de trajectoire sur le bras Niryo ;
   - Alignement visuel fin entre la posture zéro physique du robot calibré et le jumeau STL.
