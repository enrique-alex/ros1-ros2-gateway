# 02 : Cahier des Charges Fonctionnel & Technique (CdCF / CdCT)

## 1. Finalité du système

Concevoir, déployer et valider une **passerelle embarquée générique ROS 1 / ROS 2** sur Raspberry Pi 4 permettant de **superviser** et **piloter** en toute sécurité, depuis **MATLAB R2026b (ROS 2 natif sous Windows)**, un bras robotique **Niryo Ned (ROS 1)** ainsi que tout autre robot exposant des interfaces ROS 1 standards, sans aucune génération de messages personnalisés (`ros2genmsg`) sur le poste Windows.

### Périmètre

- **Inclus :** pontage temps réel bidirectionnel par liste blanche (topics & services standards), façade optionnelle découplée pour fonctions Niryo Ned, watchdog réseau & fail-safe, client MATLAB modulaire (connexion, supervision 3D/courbes, envoi trajectoires sécurisées, benchmark), simulateur local sans robot, banc de validation d'agnosticité Docker, documentation complète.
- **Exclus (hors MVP) :** streaming vidéo HD non compressé à travers la Pi, planification MoveIt2 embarquée sur la Pi, compilation sur cible RPi 4, stockage de rosbags sur la microSD.

---

## 2. Exigences Fonctionnelles (CdCF)

| ID | Exigence | Critère d'acceptation mesurable | Vérification |
| --- | --- | --- | --- |
| `REQ-FUNC-01` | Supervision de l'état articulaire | MATLAB reçoit `/joint_states` (`sensor_msgs/JointState`, 6 axes) et affiche les angles temps réel + jumeau 3D | Test banc + mock |
| `REQ-FUNC-02` | Supervision de l'arbre cinématique | MATLAB reçoit `/tf` et `/tf_static` (`tf2_msgs/TFMessage`) avec durabilité `transient_local` sur `/tf_static` | `ros2("topic", "info")` + script |
| `REQ-FUNC-03` | Pilotage articulaire sécurisé | MATLAB envoie une trajectoire `trajectory_msgs/JointTrajectory` validée (bornes articulaires + vitesse max) et exécutée par le contrôleur ROS 1 | Test Ned + banc sim |
| `REQ-FUNC-04` | Généricité multi-robots (Couche 1) | La passerelle fonctionne sans modification de code sur un robot ROS 1 générique (hors Niryo) par simple configuration YAML/env | `simulation_validation/` |
| `REQ-FUNC-05` | Façade optionnelle Niryo Ned (Couche 2) | Calibration, learning mode, arrêt et statut Ned accessibles depuis MATLAB via `std_srvs/*` et `std_msgs/String` (JSON), activables par profil Docker | Test intégration Ned |
| `REQ-FUNC-06` | Développement autonome hors laboratoire | L'ensemble des scripts MATLAB peut être testé localement sans robot ni RPi 4 grâce à `mock_ned_local.m` | Exécution `matlab -batch` |
| `REQ-TWIN-01` | Application jumeau numérique `NedTwin` | Application `uifigure` 100 % programmatique (`matlab_client/+nedtwin/`, zéro `.mlapp`), bascule à chaud `LIVE` / `MOCK` / `REPLAY` et choix du modèle (`ned`, `ned2`, `ur5e`, URDF externe avec mappage d'axes) | `TestNedTwinP0`, `TestGenericRobotP2` |
| `REQ-TWIN-02` | Rendu 3D STL non bloquant et anticipation | Architecture callbacks + buffer circulaire préalloué + 3 arbres `hgtransform` (réel opaque STL, consigne bleue, prévisualisation orange) sans `receive()` dans l'UI, avec enveloppe de travail 3D en cache `.mat` hors Git | `TestNedTwinP0`, `TestWorkspaceEnvelopeP2` |
| `REQ-TWIN-03` | Porte de sécurité pré-envoi (`SafetyGate`) et apprentissage | 5 contrôles obligatoires avant activation du bouton `Exécuter`, réglables à chaud dans l'onglet `Sécurité & Apprent.` : bornes URDF (marge réglable), vitesse max (bornée URDF), auto-collision 3D filtrée SRDF, plan de table Z, manipulabilité (`geometricJacobian`, avertissement articulaire ou blocage strict) ; mode `Test à blanc` et séquence d'apprentissage multi-points intégrés | `TestSafetyGate`, `TestSafetySettingsAndLearning`, `TestTrajectoryPlanner` |
| `REQ-TWIN-04` | Jumeau de la passerelle et diagnostic suivi | Synoptique 4 étages (`Robot > RPi 4 > Fast DDS > MATLAB`) avec fréquence, âge, gigue, pertes, watchdog, RTT écho et arrêt d'urgence `/gateway/ned/stop` ; diagnostic par axe (RMS, crête, temps d'établissement à 1 deg), trace TCP 3D et histogramme de période | `TestGatewayAndDiagnostics` |
| `REQ-TWIN-05` | Enregistreur de vol, `REPLAY` et export média | Enregistrement côté PC Windows uniquement (`.mat` + `.csv`, 0 octet sur microSD RPi), relecture déterministe (`x0,25` à `x4,0`, pause, `seek`) et export vidéo `.mp4` / `.gif` | `TestRecorderReplay`, `TestVideoExportP2` |

---

## 3. Exigences Techniques & Non-Fonctionnelles (CdCT)

| ID | Domaine | Exigence | Cible chiffrée |
| --- | --- | --- | --- |
| `REQ-PERF-01` | Débit télémétrie | Fréquence moyenne reçue sur `/joint_states` côté MATLAB | >= **45 Hz** (pour source 50 Hz), perte < 2 % |
| `REQ-PERF-02` | Stabilité temporelle | Gigue (écart-type de la période inter-messages sur 10 s) | <= **5 ms** sur Ethernet dédié |
| `REQ-PERF-03` | Latence commande | Temps aller-retour (RTT) commande → retour d'état ou écho heartbeat | <= **20 ms** (p95) sur Ethernet dédié |
| `REQ-PERF-04` | Charge RPi 4 | Consommation CPU / RAM du conteneur `ros1_bridge` en régime établi | CPU < **50 %** (1 cœur eq.), RAM < **300 Mo** |
| `REQ-STOR-01` | Carte microSD 16 Go | Espace disque libre minimal garanti après déploiement complet | >= **6 Go libres** (~40 % de la SD) |
| `REQ-STOR-02` | Endurance SD | Zéro `colcon` sur la Pi, zéro swapfile SD (`zram`), logs bornés (`10m x 3` Docker, `50M` journald), zéro rosbag sur SD | Vérifié par `audit_rpi.sh` & `healthcheck.sh` |
| `REQ-NET-01` | Parité ROS 2 / DDS | Alignement strict **ROS 2 Jazzy + Fast-DDS 2.14.x** (`rmw_fastrtps_cpp`) des deux côtés | Vérifié en build + runtime |
| `REQ-NET-02` | Résilience Windows | Découverte fonctionnelle malgré multi-NIC et pare-feu Windows grâce à Fast DDS Unicast XML (`FASTRTPS_DEFAULT_PROFILES_FILE`) | Test sur PC Windows réel |
| `REQ-SAFE-01` | Validation consignes | Rejet côté MATLAB de toute consigne hors limites articulaires, NaN/Inf, ou dépassant la vitesse articulaire max | Tests unitaires `send_trajectory.m` |
| `REQ-SAFE-02` | Détection perte lien | Le watchdog détecte une coupure réseau MATLAB ↔ RPi ou RPi ↔ Robot et passe en état `DEGRADED`/`FAILSAFE` (arrêt commande) | Détection <= **1,5 s** |
| `REQ-PORT-01` | Zéro `ros2genmsg` | Aucune dépendance à un compilateur C++ côté Windows ; 100 % interfaces ROS 2 standards | Vérifié sur PC sans compilateur MEX |
| `REQ-PORT-02` | Reproductibilité | Provisioning RPi automatisé (`setup_rpi.sh`), déploiement Windows (`deploy_from_windows.ps1`), build ARM64 CI GitHub Actions | Reproductible de zéro en < 30 min |
| `REQ-TWIN-06` | Budgets jumeau `NedTwin` | Rendu moyen <= **33,0 ms/image** (cible 30 FPS), surcoût mémoire actif < **400 Mo**, latence d'affichage `réception -> pixel` < **100 ms** en `MOCK`, blocage UI maximal <= **200 ms** sur poste nominal | `benchmark_nedtwin_budgets.m` |
