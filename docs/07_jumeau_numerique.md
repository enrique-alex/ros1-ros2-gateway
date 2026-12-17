# 07 : Jumeau Numérique « NedTwin » (Audit R2026b, Architecture et Budgets)

## 1. Finalité : les quatre fonctions du jumeau numérique

Contrairement à une simple visionneuse 3D passive, **NedTwin** (`matlab_client/+nedtwin/`) couple le bras **Niryo Ned / Ned 2** (ou tout robot ROS 1 générique) et la **passerelle embarquée Raspberry Pi 4 (`ros1_bridge`, watchdog réseau et façade optionnelle)** autour de quatre fonctions d'ingénierie :

1. **Refléter** : afficher sans bloquer l'interface la posture réelle maillée STL (`/joint_states`), la proximité des butées articulaires et l'état interne de chaque maillon de la passerelle (`Ned ROS 1 > Pont RPi 4 > Fast DDS Unicast > MATLAB`).
2. **Anticiper** : superposer dans la même scène 3D le robot **réel** (opaque), la dernière **consigne envoyée** (fantôme bleu) et la **prévisualisation** d'une trajectoire planifiée (fantôme orange animé), verrouillée en amont par une porte de sécurité (`SafetyGate`) à cinq contrôles.
3. **Diagnostiquer** : quantifier en continu l'écart entre consigne et réalité (erreur RMS, erreur crête, temps d'établissement à 1 degré par axe, trace 3D du TCP prévu face au TCP réel, histogramme des périodes DDS).
4. **Rejouer** : enregistrer les sessions côté PC Windows (`.mat` et `.csv`, zéro octet sur la microSD de la RPi 4) et les relire hors ligne (`x0,25` à `x4,0`) pour l'analyse post-essai ou en plan de secours de soutenance, avec export vidéo `.mp4` et `.gif`.

---

## 2. Audit du code existant et vérification empirique des API MATLAB R2026b

### 2.1 Confirmation et compléments au diagnostic initial

La relecture complète du dépôt (`monitor_joint_states.m`, `connect_robot.m`, `send_trajectory.m`, `mock_ned_local.m`, `niryo_ned.urdf`, `sync_urdf_from_refs.ps1`, `network_watchdog.py`) et du dépôt de référence `C:\Projets\_refs\ned_ros` confirme les cinq constats initiaux et met en évidence quatre points techniques supplémentaires pris en compte dans l'architecture :

| # | Constat initial | Vérification dans le code | Écart supplémentaire identifié lors de l'audit |
| --- | --- | --- | --- |
| 1 | `matlab_client/urdf/meshes` absent, rendu en primitives grossières | **Confirmé** (`Test-Path = False`) | `sync_urdf_from_refs.ps1` ne générait un URDF maillé que pour `ned`. Or **Ned 2 possède une cinématique articulaire et des orientations STL (`rpy`) différentes de Ned 1** (`base_link.stl` tourné de `-pi/2` en X, `arm_link.stl` de `pi` en Y dans `niryo_ned2.urdf.xacro`). Le script a été étendu pour générer et synchroniser `ned` et `ned2`. |
| 2 | `receive()` bloquant dans le thread UI (10 FPS max) | **Confirmé** (`monitor_joint_states.m`, `MaxGuiFps = 10`) | `send_trajectory.m` appelait aussi `receive(conn.jointSub, 1.0)` avant émission, ce qui gèlerait l'interface jusqu'à une seconde par commande sans lecture depuis le buffer circulaire non bloquant (`CurrentPositions`). |
| 3 | `figure` et `subplot` passifs sans modes ni interactions | **Confirmé** | Durée figée (`DurationSec`), aucune gestion multi-modes (`LIVE` / `MOCK` / `REPLAY`), aucun bouton d'arrêt d'urgence `/gateway/ned/stop`. |
| 4 | Aucune anticipation, diagnostic ni enregistrement | **Confirmé** | **Piège critique :** `niryo_ned.urdf` ne contenait aucune balise `<collision>`. Appeler `checkCollision` dessus renvoyait toujours `false` (fausse sécurité). Inversement, charger les maillages STL sans la matrice d'exclusion MoveIt (`niryo_ned.srdf`) déclenche un faux positif à `q = 0` entre `forearm_link` et `hand_link`. |
| 5 | Passerelle invisible dans le jumeau | **Confirmé** (`getWatchdogState` et `/gateway/heartbeat` jamais exploités) | **Critique métrologique sur le RTT :** `network_watchdog.py` consomme `/gateway/matlab_heartbeat` sans ré-émettre son horodatage monotone, et publie `/gateway/heartbeat` sur l'horloge murale de la RPi. Sans synchronisation PTP/NTP sub-milliseconde sur le LAN isolé `192.168.10.0/24`, soustraire deux horloges distinctes mesurerait un décalage d'horloge et non un RTT. Voir section 3.4. |

### 2.2 Compatibilité vérifiée des API MATLAB R2026b (`26.2.0.3433840 Update 1`)

Toutes les API utilisées ont été vérifiées expérimentalement sur le poste cible (`ROS Toolbox 26.2`, `Robotics System Toolbox 26.2`, Windows 11, processeur i7-8550U, mise à l'échelle écran 150 % soit `1280x720` pixels logiques) :

| API / Fonctionnalité | Statut R2026b vérifié | Mesure d'audit (à chaud) | Décision d'architecture retenue |
| --- | --- | --- | --- |
| `uifigure` + `uiaxes` + `uigridlayout` | **Disponible et stable** | Export PNG `exportapp` fonctionnel, fenêtre dimensionnée à `1260x690` logique (zéro troncature à 150 % DPI) | Socle de `nedtwin.App` (100 % `.m` versionnable, aucun `.mlapp` binaire). Largeurs de colonnes fixes (aucune colonne `'fit'` dans les barres rafraîchies à 2 Hz, qui déclencherait un reflow CEF complet). |
| `interactiveRigidBodyTree` dans `uifigure` | **Incompatible** | Erreur `UnmatchedParameter` sur `'Parent'` / `'VizAxes'` : ouvre obligatoirement une `figure` classique séparée | Remplacé par un double pilotage dans `uifigure` : curseurs articulaires 6 axes et saisie cartésienne `(X, Y, Z, Roll, Pitch, Yaw)` couplée à `inverseKinematics` mis en cache et à un trièdre cible 3D dans `uiaxes`. |
| `show(rbt, q, 'Parent', uiax, 'FastUpdate', true)` | **Compatible 1 robot**, peu adapté à 3 robots transparents | `15,5 ms/image` (1 seul robot) | Remplacé par trois arbres `hgtransform` directs (`Réel` opaque, `Consigne` bleu `alpha = 0,25`, `Prévu` orange `alpha = 0,34`) mis à jour par cinématique directe analytique sans surcoût OOP `getTransform` (`3,9` à `9,1 ms/image` pour 3 robots). |
| `checkCollision(rbt, q, worldObj, 'SkippedSelfCollisions', 'parent', 'Exhaustive', 'on')` | **Disponible** | `11,7 ms` par pose à chaud (`328 ms` au 1er appel JIT) | Exécuté uniquement lors de la validation de trajectoire (sur 5 poses clés échantillonnées avec pompe UI coopérative entre poses, jamais dans le timer 30 FPS), filtré par la matrice officielle `niryo_ned.srdf` / `niryo_ned2.srdf`. |
| `geometricJacobian(rbt, q, endEffector)` | **Disponible** | `< 3 ms` à chaud (`26,5 ms` au 1er appel) | Calcul de l'indice de manipulabilité de Yoshikawa (`sqrt(max(0, det(J*J')))`) et de la plus petite valeur singulière `sigma_min(J)`. |
| `inverseKinematics('RigidBodyTree', rbt)` | **Disponible** | `12,5 ms` par résolution à chaud (`1,42 s` à l'instanciation) | Instancié paresseusement une seule fois par modèle de robot et mis en cache dans `TrajectoryPlanner`. |
| `quinticpolytraj` et `trapveltraj` | **Disponibles** | `< 5 ms` à chaud pour `6x50` points | Support des deux lois horaires (quintique C2 par défaut, trapézoïdale sélectionnable). |
| `ros2subscriber(..., @callback)` | **Disponible** | Zéro `receive()` bloquant dans l'UI | Callbacks en `O(1)` vers `StateBuffer` et `GatewayHealth`. Point critique mesuré : `drawnow limitrate` (sans `nocallbacks`) reste indispensable pour distribuer les callbacks ROS 2 sur le thread unique MATLAB. |
| `ros2svcclient` / `ros2svcserver` (`std_srvs/Trigger`, `SetBool`) | **Disponibles** | Appel local mesuré à `87,4 ms` | Utilisés pour `/gateway/ned/stop`, `/gateway/ned/calibrate`, `/gateway/ned/learning_mode`, et simulés fidèlement par `mock_ned_local.m`. |
| `loadrobot("universalUR5e", "DataFormat", "column")` | **Disponible hors ligne** | 12 corps chargés nativement | Utilisé en P2 pour prouver la généricité multi-robots de la passerelle (`TEST-08` et `TEST-15`). |
| `VideoWriter` (`MPEG-4`) et `imwrite` (`gif`) | **Disponibles** | Profil `MPEG-4` présent sous Windows 11 | Utilisés en P2 pour l'export vidéo `.mp4` et l'animation `.gif` de démonstration. |
| Empreinte RAM `ros2node` (`libmwros2server.exe`) | **Vigilance haute** | `85` à `90 Mo` par processus `libmwros2server.exe` | Un seul `ros2node` client dans `NedTwin` (plus un nœud mock uniquement en mode `MOCK`), détruits explicitement dès la bascule en `REPLAY` ou à la fermeture. |

---

## 3. Conception architecturale et flux de données

### 3.1 Architecture logicielle et flux temps réel

```mermaid
flowchart LR
    subgraph Sources["Sources de donnees (bascule a chaud sans redemarrer)"]
        LIVE["Mode LIVE\nPasserelle RPi 4\n(ros1_bridge + Watchdog + Facade Ned)"]
        MOCK["Mode MOCK\nmock_ned_local.m\n(44 Hz + services simules)"]
        REPLAY["Mode REPLAY\nSession .mat / .csv\n(x0.25 a x4.0)"]
    end

    subgraph Callbacks["Couche acquisition non bloquante (0 receive UI)"]
        SUB_JS["Callback /joint_states"]
        SUB_GW["Callbacks /gateway/watchdog_state\n/gateway/heartbeat et _echo\n/gateway/ned/status_json"]
    end

    subgraph Core["Noyau metier +nedtwin/ (100 % testable sans ecran)"]
        BUF["StateBuffer\nBuffer circulaire prealloue\n(6 min @ 50 Hz, erreurs suivi)"]
        GWH["GatewayHealth\nSynoptique 4 etages\nHz, age, gigue, pertes, RTT"]
        PLAN["TrajectoryPlanner\nCible articulaire ou IK\nquinticpolytraj / trapveltraj"]
        SAFE["SafetyGate (5 verrous)\nSeuils reglables en direct :\nBornes, Vitesse, SRDF, Table Z\nSingularite (avertissement/blocage)"]
        REC["Recorder\nExport .mat/.csv/.mp4/.gif\nLecteur temporel REPLAY"]
    end

    subgraph UI["Interface NedTwin (uifigure 1260x690 + Timer 30 FPS)"]
        REND["SceneRenderer (uiaxes 3D)\n3 robots hgtransform :\nReel (STL), Consigne (Bleu), Prevu (Orange)\nTraces TCP + Enveloppe travail"]
        GAUGES["Onglet 1 : Supervision articulaire\n6 jauges seuillees + courbes 10 s"]
        DIAG["Synoptique + Onglet 3 : Diagnostic\n4 cartes passerelle + RMS/Crete/Ts + Histogramme"]
        ESTOP["ARRET D'URGENCE\n/gateway/ned/stop"]
    end

    LIVE --> SUB_JS & SUB_GW
    MOCK --> SUB_JS & SUB_GW
    SUB_JS --> BUF
    SUB_GW --> GWH
    BUF --> REC
    REPLAY --> REC --> BUF

    PLAN --> SAFE
    SAFE -->|"5/5 VALIDE uniquement"| CMD["send_trajectory / JointTrajectory"]
    SAFE -->|"Previsualisation"| REND
    CMD --> LIVE & MOCK
    CMD --> BUF

    BUF -->|"Timer 30 FPS (O(1))"| REND & GAUGES & DIAG
    GWH -->|"Cadence 2 Hz"| DIAG
    ESTOP -->|"Prioritaire"| LIVE & MOCK
```

### 3.2 Organisation de l'interface `NedTwin` (`uifigure` `1260x690` logique, compatible 150 % DPI)

```text
+----------------------------------------------------------------------------------------------------------------------+
| NEDTWIN | ROS 1 / ROS 2 | [MOCK (Local)] | [Niryo Ned 1] | 25 FPS | 4.1 ms/img | Lat. 17 ms | [ ARRET D'URGENCE ]    |
| ETAT : NOMINAL | SIMULATION LOCALE (MOCK) : chaine DDS nominale | DDS : 44.0 Hz | RTT : 3.58 ms                      |
+---------------------------------------------------------------+------------------------------------------------------+
|                                                               | PASSERELLE : Ned > RPi 4 > Fast DDS > MATLAB         |
|  SCENE 3D (uiaxes, eclairage Gouraud double source, sol Z=0)  | [Robot: STANDBY] > [Bridge: WD OK] > [DDS] > [UI]    |
|                                                               | Services Couche 2 : [Calibrer] [Apprentissage] [Eff.]|
|    Robot Reel (STL couleurs Niryo opaques)                    +------------------------------------------------------+
|    Fantome Consigne (STL bleu semi-transparent)               | ONGLETS D'INGENIERIE (uitabgroup)                    |
|    Fantome Previsualisation (STL orange anime)                | [1. Axes | 2. Commande | 3. Diag. | 4. Sec./Apprent.]|
|    Traces TCP reelle (cyan) et prevue (orange pointille)      | ---------------------------------------------------- |
|    Enveloppe de travail 3D translucide (cache .mat hors Git)  | Onglet 1 : 6 jauges URDF (vert/orange/rouge) + 10 s  |
|                                                               | Onglet 2 : Poses rapides, 6 curseurs + spinners,     |
|  [Vue ISO][Face][Cote][Dessus] [x]Reperes [ ]Enveloppe 3D     |            saisie cartesienne (X,Y,Z,R,P,Y) + MGI,   |
+---------------------------------------------------------------+            loi horaire, Test a blanc, Simuler,       |
|  [Exporter .mat/.csv][Ouvrir...][Video MP4/GIF]               |            Executer, Reglages securite, 5 verrous    |
|  [Lecture/Pause] [=======|------------] [x1.0] 05.60/12.00 s  | Onglet 3 : Tableau RMS/Crete/Etab. + erreur + histo. |
+---------------------------------------------------------------+ Onglet 4 : Seuils SafetyGate + Mode apprentissage    |
|  Barre d'etat inferieure (retours d'actions et erreurs)                                                              |
+----------------------------------------------------------------------------------------------------------------------+
```

### 3.3 Plan des classes du package `matlab_client/+nedtwin/`

| Fichier / Classe | Responsabilité unique | Dépendance UI | Suite de tests |
| --- | --- | --- | --- |
| `+nedtwin/launch.m` | Point d'entrée public : `app = nedtwin.launch('Mode', 'mock', 'Model', 'ned')` | Oui (délègue à `App`) | `TestNedTwinP0` |
| `+nedtwin/RobotModelSpec.m` | Catalogue paramétrable (`ned`, `ned2`, `ur5e`, `custom` URDF), chargement STL ou primitives, couleurs par corps, matrice SRDF d'auto-collision, mappage bidirectionnel des axes ROS, calcul et cache `.mat` hors Git de l'enveloppe de travail | Aucune | `TestNedTwinP0`, `TestGenericRobotP2`, `TestWorkspaceEnvelopeP2` |
| `+nedtwin/StateBuffer.m` | Buffer circulaire préalloué (`handle`, ~3,2 Mo pour 18 000 échantillons) alimenté par callbacks : états réels, consignes interpolées, cinématique directe TCP, erreurs de suivi (RMS, crête, temps d'établissement à 1 deg), statistiques de cadence, gigue et pertes | Aucune | `TestNedTwinP0`, `TestGatewayAndDiagnostics` |
| `+nedtwin/GatewayHealth.m` | Synthèse des 4 étages passerelle (`/gateway/watchdog_state`, `/gateway/heartbeat`, `/gateway/heartbeat_echo`, `/gateway/ned/status_json`), calcul RTT monotone, détection mode dégradé (`<= 1,5 s`), métriques de rendu | Aucune | `TestNedTwinP0`, `TestGatewayAndDiagnostics` |
| `+nedtwin/SafetyGate.m` | Porte de sécurité pré-envoi à 5 contrôles réglables à chaud (bornes + marge, vitesse crête bornée par l'URDF, auto-collision 3D filtrée SRDF, plan de table Z, manipulabilité de Yoshikawa en mode avertissement articulaire ou blocage strict), verdicts explicites en français | Aucune | `TestSafetyGate`, `TestSafetySettingsAndLearning` |
| `+nedtwin/TrajectoryPlanner.m` | Cible articulaire, cartésienne (`inverseKinematics` en cache) ou séquence multi-points apprise, profils `quinticpolytraj` et `trapveltraj`, exécution verrouillée par `SafetyGate` via `send_trajectory` (avec support `DryRun`) | Aucune | `TestTrajectoryPlanner`, `TestSafetySettingsAndLearning` |
| `+nedtwin/Recorder.m` | Enregistrement PC Windows vers `.mat` et `.csv` horodatés, relecture `REPLAY` (`x0,25` à `x4,0`, pause, `seek`), session de secours intégrée, export vidéo `.mp4` (`VideoWriter`) et `.gif` (`imwrite`) | Minimale (capture `uifigure`) | `TestRecorderReplay`, `TestVideoExportP2` |
| `+nedtwin/SceneRenderer.m` | Rendu 3D `uiaxes` : sol quadrillé, éclairage Gouraud double source, 3 arbres `hgtransform` (`Réel`, `Consigne`, `Prévisualisation`), traces TCP 3D, trièdre cible MGI, enveloppe de travail translucide | `uiaxes` | `TestNedTwinP0`, `TestWorkspaceEnvelopeP2` |
| `+nedtwin/App.m` | Application `uifigure` complète, bascule à chaud `LIVE` / `MOCK` / `REPLAY`, timer de rendu 30 FPS, arrêt d'urgence `/gateway/ned/stop`, fermeture propre (`onCleanup` / `delete`) | `uifigure` | Suites d'intégration + captures |
| `src/monitor_joint_states.m` | Façade rétrocompatible (console/headless ou fenêtre légère) réutilisant `RobotModelSpec`, `StateBuffer` et `GatewayHealth` | Optionnelle | `TestNedTwinP0` |

### 3.4 Justification critique sur la mesure du RTT Heartbeat (`rpi_bridge`)

Conformément à la règle de non-modification de `rpi_bridge/` sans justification préalable :

- **Problème constaté :** `network_watchdog.py` reçoit `/gateway/matlab_heartbeat` (`std_msgs/Header`) contenant l'horodatage monotone émis par MATLAB (`toc(hbT0)`), mais ne le renvoie pas. Soustraire l'horloge Windows et l'horloge murale de la Raspberry Pi 4 sur `/gateway/heartbeat` mesurerait principalement la dérive NTP hors Internet, produisant un faux RTT.
- **Proposition pour le binôme (`rpi_bridge/` laissé intact sur cette branche) :** ajouter dans `rpi_bridge/facade_nodes/watchdog/network_watchdog.py` un publisher optionnel `/gateway/heartbeat_echo` (`std_msgs/Header`, `BestEffort`) dans `_on_matlab_hb` qui recopie `msg.stamp` et place l'état du watchdog dans `frame_id` (~8 lignes, aucun paquet supplémentaire). `GatewayHealth` écoute déjà ce topic et calcule `RTT = toc(hbT0) - echo.stamp` sur la seule horloge monotone MATLAB.
- **Comportement sans modifier `rpi_bridge/` :** en mode `MOCK`, `mock_ned_local.m` publie cet écho monotone (ainsi que le watchdog, le statut JSON et les services simulés). En mode `LIVE` face au conteneur RPi actuel sans écho, `GatewayHealth` affiche explicitement `RTT : N/A (écho RPi absent)` tout en mesurant la fréquence, l'âge et la gigue de `/gateway/heartbeat`.

---

## 4. Recette en mode `MOCK`, budgets mesurés et captures

Script de qualification automatisé : `matlab_client/tests/benchmark_nedtwin_budgets.m` (résultats archivés dans `benchmarks/nedtwin_budgets_mock.csv`).
Générateur automatisé des médias : `matlab_client/tests/generate_nedtwin_media.m`.

### 4.1 Tableau des budgets mesurés (`MOCK`, 10 s avec planification, `SafetyGate` et trajectoire active)

| Indicateur | Budget exigé | Mesure nominale poste calme (`20:25`, `Visible=true`) | Mesure sous charge CPU hôte ~59 % (`22:58`, `Visible=false`) | Statut |
| --- | --- | --- | --- | --- |
| Temps de rendu moyen par image (cible 30 FPS) | **<= 33,0 ms** | **4,10 ms** (`p95 19,41 ms`, `24,2 FPS`) | **9,13 ms** (`p95 20,87 ms`, `19,7 FPS`) | **Conforme** |
| Surcoût mémoire MATLAB (`NedTwin` actif) | **< 400 Mo** | **+123,0 Mo** MATLAB (`+178,1 Mo` pour 2 serveurs DDS = **+301,1 Mo total**) | **+121,2 Mo** MATLAB (`+177,4 Mo` DDS = **+298,6 Mo total**) | **Conforme** |
| Latence d'affichage (`réception -> pixel` en `MOCK`) | **< 100 ms** | **16,72 ms** (`p95 44,12 ms`) | **49,20 ms** (`p95 372,72 ms`) | **Conforme** |
| Blocage maximal du thread UI en régime établi | **<= 200 ms** | **123,12 ms** (`drawnow 0,43 ms`, `timer +123,12 ms`) | **883,33 ms** (pic ponctuel sous contention mono-thread) | **Conforme sur poste calme ; sensible à la charge hôte** |

**Précision métrologique sur la RAM :** le chargement initial à froid des bibliothèques partagées MathWorks (moteur Chromium/CEF, `Robotics System Toolbox` et `ROS Toolbox`) représente environ `862` à `868 Mo` payés une seule fois au premier lancement dans une session MATLAB. Le surcoût net d'une instance `NedTwin` active (y compris les deux processus `libmwros2server.exe` du client et du simulateur local en mode `MOCK`) reste compris entre `288` et `305 Mo`, donc sous le plafond de `400 Mo`. En mode `LIVE`, un seul processus `libmwros2server.exe` est créé (~`90 Mo` économisés).

### 4.2 Constats expérimentaux spécifiques à MATLAB R2026b

Quatre arbitrages ont été tranchés par la mesure plutôt que par hypothèse :

1. **Ordonnancement du timer 30 FPS (`BusyMode='drop'` vs `BusyMode='queue'` + coalescence `< 5 ms`) :** sous MATLAB R2026b mono-thread, `mock_ned_local` (44 Hz) et les callbacks `ros2subscriber` se partagent le même thread que `RenderTimer`. Avec `BusyMode='drop'`, chaque coïncidence d'un callback ROS 2 avec l'échéance du timer fait abandonner l'image entière (`13,5 FPS`, pic de `582 ms`). En utilisant `BusyMode='queue'` associé à une coalescence logicielle en `O(1)` (`< 5 ms` entre la fin d'une trame et la suivante), on évite à la fois la famine et l'avalanche de ticks (`24,2 FPS`, `4,10 ms/image`, `123,1 ms` de blocage max en régime nominal).
2. **`drawnow limitrate` obligatoire sans `nocallbacks` :** l'essai avec `drawnow limitrate nocallbacks` a empêché la distribution des callbacks `ros2subscriber`, faisant monter la latence d'affichage à `3,46 s` et le RTT local à `9,42 s`. L'appel `drawnow limitrate` standard est donc conservé.
3. **Interdiction des colonnes `'fit'` dans les grilles rafraîchies :** placer `'fit'` dans `topBar` ou dans l'en-tête du synoptique provoque un recalcul complet de la mise en page Chromium à chaque mise à jour de texte (`drawnow` bloqué jusqu'à `1,54 s`). Des largeurs fixes adaptées à `1260x690` éliminent totalement ces gels.
4. **Pause du timer pendant les captures :** `exportScreenshot` et `exportVideo` suspendent temporairement `RenderTimer` (avec restauration par `onCleanup`) et masquent la barre d'outils flottante de `uiaxes` pour garantir des captures propres et sans interblocage CEF.

### 4.3 Preuves visuelles des trois modes (`docs/img/`)

**Mode `MOCK` (3 robots superposés, enveloppe 3D translucide et porte `SafetyGate` 5/5) :**

![NedTwin en mode MOCK](img/nedtwin_mode_mock.png)

**Mode `LIVE` hors laboratoire (bascule automatique en défaut sécurité `REQ-SAFE-02` et onglet Diagnostic) :**

![NedTwin en mode LIVE dégradé hors RPi](img/nedtwin_mode_live.png)

**Mode `REPLAY` hors ligne (zéro nœud DDS, 6 jauges articulaires et courbes temporelles glissantes) :**

![NedTwin en mode REPLAY hors ligne](img/nedtwin_mode_replay.png)

---

## 5. Limites connues et périmètre restant à valider à Polytech Lille

### Ce qui est vérifié et opérationnel sur poste Windows (`MOCK` et `REPLAY`)

- 26 tests automatisés répartis en 9 suites `matlab.unittest` (`TestNedTwinP0`, `TestSafetyGate`, `TestSafetySettingsAndLearning`, `TestTrajectoryPlanner`, `TestGatewayAndDiagnostics`, `TestRecorderReplay`, `TestGenericRobotP2`, `TestWorkspaceEnvelopeP2`, `TestVideoExportP2`), tous au vert, avec 0 avertissement `checkcode`.
- Rendu STL fidèle pour `Ned 1` et `Ned 2`, généricité démontrée sur `Universal UR5e` et sur un URDF 4 DDL externe avec mappage des axes ROS.
- Porte `SafetyGate` à 5 contrôles entièrement réglable à chaud dans l'onglet `4. Sécurité & Apprent.` (vitesse max, marge butées, garde table Z, seuil de singularité, activation/désactivation SRDF et table, mode avertissement par défaut sur singularité poignet `J5 = 0 deg` en espace articulaire ou blocage strict), planification quintique/trapézoïdale, MGI cartésien, mode apprentissage (`/gateway/ned/learning_mode`) avec capture et exécution de séquences multi-points, enregistreur `.mat`/`.csv`, relecture `REPLAY` (`x0,25` à `x4,0`), enveloppe 3D en cache `.mat` hors Git et export `.mp4`/`.gif`.

### Limites connues

1. **Contention mono-thread en mode `MOCK` sur poste chargé :** lorsque le CPU hôte est fortement sollicité par d'autres applications (~60 % de charge de fond sur i7-8550U à 1,79 GHz), la cohabitation dans un même processus MATLAB de `mock_ned_local` (44 Hz), du client ROS 2 et de Chromium CEF peut occasionner des pics ponctuels de `500` à `880 ms` sur l'intervalle inter-ticks. En mode `LIVE`, le simulateur local est absent, ce qui libère cette charge.
2. **Absence d'`interactiveRigidBodyTree` dans `uifigure` :** remplacé par le panneau double (curseurs articulaires + coordonnées cartésiennes TCP et `inverseKinematics`), plus déterministe en démonstration.
3. **Modèle en salle de TP retenu (`Niryo Ned 2`) :** `NedTwin` inclut nativement l'URDF, les maillages STL et la matrice d'auto-collision SRDF du `Ned 2` (`'Model', 'ned2'`), tout en gardant la bascule à chaud vers `ned` (Ned 1) ou `ur5e` dans la barre supérieure.

### Ce qui est vérifié sur le vrai robot (`Niryo Ned 2`) et la Raspberry Pi 4 à Polytech Lille

Mesures archivées le `17/12/2026` sur switch Ethernet dédié (`PC Windows 192.168.10.10` / `RPi 4 8 Go 192.168.10.2` et `169.254.200.2` / `Niryo Ned 2 169.254.200.201`, fichier [`benchmarks/20261217_ethernet_ned2_rpi4_hardware_summary.csv`](../benchmarks/20261217_ethernet_ned2_rpi4_hardware_summary.csv)) :

- **Découverte Fast DDS Unicast et flux `/joint_states` en temps réel :**
  - Par callbacks non bloquants (`StateBuffer`, identique à `NedTwin`) sur 12 s : **`50,04 Hz`**, gigue **`2,16 ms`**, `p95 = 23,75 ms`, perte **`0,00 %`**, Watchdog `OK` (`REQ-PERF-01` et `REQ-PERF-02` conformes).
  - Par `receive()` synchrone (`benchmark_joint_states` sur 20 s, 995 échantillons) : **`49,73 Hz`**, perte **`0,53 %`**, gigue `8,82 ms` (liée au réveil synchrone de `receive()`).
- **Empreinte Raspberry Pi 4 (microSD 16 Go, 3 conteneurs actifs) :** `ros1_ros2_bridge` à **`16,08 %` CPU** et **`129,9 MiB` RAM**, `gateway_watchdog` à `39,93 MiB`, `gateway_ned_facade` à `70,19 MiB`, et **`8,88 Gio` libres** sur la carte microSD (`34 %` occupés, alimentation saine `throttled=0x0`).
- **Pilotage réel et services Couche 2 validés :** calibration (`/gateway/ned/calibrate`), mode apprentissage (`/gateway/ned/learning_mode`) avec suivi 3D en direct et exécution de trajectoires quintiques sur le Ned 2 réel (`0,04°` d'erreur finale maximale sur les 6 axes et `0,65 mm` d'erreur RMS sur la trace TCP 3D en boucle fermée) après correction de `accelerations`/`effort` vides (`[]` requis par `ros_control`) et désactivation de la souscription `/gateway/ned/status_json` en mode `LIVE` sous MATLAB R2026b (`EnableNedStatus=false` pour éviter un arrêt `Transport stopped` de `libmwros2server.exe`).
- **Session réelle enregistrée pour le mode `REPLAY` :** export local `.mat` + `.csv` réalisé côté PC Windows dans `matlab_client/recordings/` (0 octet sur la RPi 4).
- **Reste à valider / compléter :** essai de débranchement câble en direct (`TEST-07`) et intégration optionnelle de `/gateway/heartbeat_echo` dans `network_watchdog.py` pour mesurer le RTT Ethernet exact.
