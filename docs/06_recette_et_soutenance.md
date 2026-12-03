# 06 — Plan de Recette, Critères de Validation & Soutenance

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

---

## 2. Scénario de démonstration pour la soutenance (10 min)

1. **Preuve d'architecture (2 min) :** schéma 3 nœuds, justification parité ROS 2 Jazzy (Fast-DDS 2.14.5), budget microSD 16 Go vérifié en direct (`healthcheck.sh`).
2. **Démonstration Live #1 — Supervision & Pilotage Niryo Ned depuis MATLAB (3 min) :**
   - `connect_robot` → découverte Unicast immédiate ;
   - `monitor_joint_states` → mouvement suivi en temps réel ;
   - `send_trajectory` → mouvement sûr + démonstration du rejet d'une consigne hors bornes.
3. **Démonstration Live #2 — Résilience coupure réseau (2 min) :**
   - Débranchement câble Ethernet en direct → alerte watchdog < 1,5 s → reconnexion automatique.
4. **Démonstration Live #3 — Preuve de généricité (2 min) :**
   - Bascule sur un second robot ROS 1 (ou banc `simulation_validation/`) en montrant que seul le YAML de configuration change, sans toucher au code C++ du bridge ni à MATLAB.
5. **Résultats chiffrés & recul critique (1 min) :** graphes `benchmarks/` (fréquence, gigue, RTT, RAM RPi 4), limites identifiées (Actions ROS dans `parameter_bridge`, absence compilateur C++ MEX sous Windows → zéro `ros2genmsg`) et perspectives (ROS 2 Zenoh, déploiement multi-robots).

### Plan de secours soutenance (anti-effet démo)
- En cas d'indisponibilité du bras physique le jour J : bascule immédiate sur le banc Docker ROS 1 (`simulation_validation/`) sur la RPi 4 réelle (démontre la chaîne complète PC Windows ↔ Ethernet ↔ RPi 4 ARM64 ↔ ROS 1) + vidéo courte pré-enregistrée de la manipulation réelle sur le Niryo Ned.
