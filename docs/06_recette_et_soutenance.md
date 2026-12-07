# 06 : Plan de Recette, Critères de Validation et Soutenance

## 1. Grille de recette (Vérification des exigences)

| ID Test | Exigence couverte | Procédure opératoire | Critère PASS |
| --- | --- | --- | --- |
| `TEST-01` | `REQ-STOR-01/02` | Exécuter `audit_rpi.sh` et `healthcheck.sh` après déploiement complet + 30 min de fonctionnement | Espace libre SD >= **6 Go**, `zram` actif, swapfile SD = 0, logs Docker <= 30 Mo/service, `throttled=0x0` |
| `TEST-02` | `REQ-NET-01/02` | Sur PC Windows avec Wi-Fi Public + WSL/VirtualBox actifs, lancer `setup_ros2_env('Mode','rpi')` puis `connect_robot()` | Découverte des topics `/joint_states` et `/tf` en <= **3 s** sans désactiver le pare-feu global |
| `TEST-03` | `REQ-FUNC-01/02` | Lancer `monitor_joint_states('DurationSec', 30)` connecté à la RPi 4 et bouger le robot (learning mode ou mock) | Courbes 6 axes + jumeau 3D fluides, `/tf_static` reçu même après démarrage tardif de MATLAB |
| `TEST-04` | `REQ-PERF-01/02` | Exécuter `benchmark_joint_states('DurationSec', 60)` et archiver dans `benchmarks/` | Fréquence moyenne >= **45 Hz** (source 50 Hz), gigue std <= **5 ms**, taux de perte < 2 % |
| `TEST-05` | `REQ-PERF-03/04` | Mesurer RTT heartbeat + `docker stats --no-stream` pendant 60 s en charge | RTT p95 <= **20 ms**, CPU bridge < 50 % (1 cœur), RAM bridge < 300 Mo |
| `TEST-06` | `REQ-FUNC-03`, `REQ-SAFE-01` | Exécuter `send_trajectory()` avec : (a) cible valide douce ; (b) cible hors limites articulaires ; (c) vecteur contenant `NaN` | (a) Trajectoire exécutée sans à-coup ; (b) et (c) **rejetées avant émission** avec message explicite |
| `TEST-07` | `REQ-SAFE-02` | En supervision active, débrancher le câble Ethernet PC ↔ RPi (puis RPi ↔ Robot), rebrancher après 5 s | Passage en état `FAILSAFE` détecté en <= **1,5 s**, reprise automatique propre à la reconnexion sans redémarrer la Pi |
| `TEST-08` | `REQ-FUNC-04` | Démarrer `simulation_validation/docker-compose.sim.yml` (robot ROS 1 générique 4 axes / 6 axes hors Niryo) sans modifier MATLAB ni l'image bridge | Réception `/joint_states` + envoi trajectoire fonctionnels avec **0 ligne de code Niryo active** |
| `TEST-09` | `REQ-FUNC-05`, `REQ-PORT-01` | Activer `--profile ned` et appeler depuis MATLAB un service standard (`std_srvs/SetBool` learning mode) + lire `/gateway/ned/status_json` | Exécution confirmée sur Ned avec **0 `ros2genmsg`** et 0 compilateur C++ côté Windows |
| `TEST-10` | `REQ-FUNC-06` | Sur PC Windows isolé (hors labo), lancer `mock_ned_local()` + `monitor_joint_states()` + `send_trajectory()` + `benchmark_joint_states()` | Exécution complète sans erreur |
| `TEST-11` | `REQ-TWIN-01/02` | Exécuter `runtests('matlab_client/tests/TestNedTwinP0.m')` : cinématique FK Ned/Ned 2, mappage d'axes permutés, buffer circulaire, mode dégradé, bascule `MOCK`/`LIVE`/`REPLAY`, arrêt d'urgence et façade `monitor_joint_states` | 5/5 tests unitaires et d'intégration PASS |
| `TEST-12` | `REQ-TWIN-03` | Exécuter `TestSafetyGate.m`, `TestSafetySettingsAndLearning.m` et `TestTrajectoryPlanner.m` : pose nominale, rejets NaN/bornes/vitesse/table/auto-collision SRDF/singularité, réglage à chaud des seuils de sécurité, mode apprentissage + séquence multi-points, IK cartésienne, lois quintique et trapézoïdale, verrouillage du bouton `Exécuter` | 11/11 tests PASS ; bouton `Exécuter` désactivé dès qu'un critère bloquant échoue et réglages sécurité/apprentissage vérifiés |
| `TEST-13` | `REQ-TWIN-04` | Exécuter `TestGatewayAndDiagnostics.m` : diagnostic RMS/crête/établissement, synoptique 4 étages, services Couche 2 (`calibrate`, `learning_mode`, `stop`), coupure flux simulée et reprise automatique | 2/2 tests PASS ; détection perte lien confirmée et reprise propre |
| `TEST-14` | `REQ-TWIN-05` | Exécuter `TestRecorderReplay.m` et `TestVideoExportP2.m` : export `.mat` + `.csv` hors RPi, relecture `x0,25` à `x4,0`, pause, `seek`, export `.mp4` (`VideoWriter`) et `.gif` (`imwrite`) | 4/4 tests PASS ; fichiers `.mat`, `.csv`, `.mp4` et `.gif` relus sans erreur |
| `TEST-15` | `REQ-FUNC-04`, `REQ-TWIN-01/02` | Exécuter `TestGenericRobotP2.m` et `TestWorkspaceEnvelopeP2.m` : suivi mock par `loadrobot("universalUR5e")`, chargement URDF 4 DDL externe avec mappage d'axes, calcul et cache `.mat` de l'enveloppe 3D | 4/4 tests PASS ; second robot piloté sans code Niryo et cache hit < 150 ms |
| `TEST-16` | `REQ-TWIN-06` | Exécuter `benchmark_nedtwin_budgets.m` et `generate_nedtwin_media.m` en mode `MOCK` | Rendu moyen <= 33 ms, RAM active < 400 Mo, latence affichage < 100 ms, blocage UI <= 200 ms sur poste calme, 3 PNG (`MOCK`/`LIVE`/`REPLAY`) + GIF générés dans `docs/img/` |

---

## 2. Scénario de démonstration pour la soutenance (10 min)

1. **Preuve d'architecture (2 min) :** schéma 3 nœuds, justification parité ROS 2 Jazzy (Fast-DDS 2.14.5), budget microSD 16 Go vérifié en direct (`healthcheck.sh`).
2. **Démonstration Live #1 : Supervision et pilotage Niryo Ned depuis `NedTwin` (3 min) :**
   - `nedtwin.launch('Mode', 'live')` : découverte Unicast, synoptique passerelle à 4 étages au vert et rendu STL 3D ;
   - programmation dans l'onglet `Consigne et sécurité` : prévisualisation sur le fantôme orange, vérification des 5 verrous `SafetyGate` (y compris démonstration d'un refus explicite) puis exécution sur le robot.
3. **Démonstration Live #2 : Résilience coupure réseau (2 min) :**
   - débranchement du câble Ethernet en direct, passage du synoptique et de la bannière `NedTwin` en `DÉFAUT SÉCURITÉ` en <= 1,5 s, puis reconnexion automatique.
4. **Démonstration Live #3 : Preuve de généricité multi-robots (2 min) :**
   - bascule sur `Universal UR5e` ou sur un robot ROS 1 générique (`simulation_validation/`) en montrant que seul le mappage YAML/URDF change, sans modifier le bridge C++ ni le cœur MATLAB.
5. **Résultats chiffrés et recul critique (1 min) :** graphes `benchmarks/` (fréquence, gigue, RTT, RAM RPi 4 et budgets `NedTwin`), limites identifiées (Actions ROS dans `parameter_bridge`, absence de compilateur C++ MEX sous Windows impliquant zéro `ros2genmsg`, contention mono-thread MATLAB en `MOCK` sur poste chargé) et perspectives (ROS 2 Zenoh, déploiement multi-robots).

### Plan de secours soutenance (anti-effet démo)
- En cas d'indisponibilité du bras physique le jour J : bascule sur le banc Docker ROS 1 (`simulation_validation/`) sur la RPi 4 réelle pour démontrer la chaîne complète PC Windows / Ethernet / RPi 4 ARM64 / ROS 1.
- En cas de coupure réseau complète en salle de soutenance : bascule instantanée de `NedTwin` en mode **`REPLAY`** (zéro nœud DDS, relecture d'une vraie session `.mat`/`.csv` à vitesse `x0,25` à `x4,0`) ou en mode **`MOCK`** 100 % local.
