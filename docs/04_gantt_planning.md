# 04 — Planning Agile par Paliers MVP & Répartition Binôme

## 1. Stratégie incrémentale (Paliers MVP)

| Palier | Objectif livrable | Critère de sortie (« Definition of Done ») |
| --- | --- | --- |
| **M0 — Socle & Diagnostic** | Audit PC, architecture verrouillée, dépôt Git, docs, mock MATLAB 100 % local | Scripts MATLAB passent en mode `local` sans robot ni Docker |
| **M1 — Bridge & Banc Simulé** | Image Docker ARM64/AMD64 `ros1_bridge` (Jazzy + ROS One), `parameter_bridge` YAML, banc générique `simulation_validation/` | Flux `/joint_states` + commande trajectoire validés entre conteneur ROS 1 générique et MATLAB |
| **M2 — Déploiement RPi 4 16 Go** | Flash Ubuntu Server 24.04 ARM64, `audit_rpi.sh`, `setup_rpi.sh` (`zram` + log rotation), `docker pull` depuis GHCR, lien Ethernet Fast DDS Unicast | `healthcheck.sh` au vert, > 9 Go libres sur SD, RTT < 20 ms mesuré depuis MATLAB |
| **M3 — Intégration Niryo Ned & Sécurité** | Connexion au bras physique Polytech, validation Couche 1, activation Couche 2 (façade Ned) et Watchdog fail-safe | Supervision temps réel 50 Hz, exécution trajectoire sécurisée, test coupure câble détecté < 1,5 s |
| **M4 — Recette, Benchmarks & Soutenance** | Campagne de mesures (`benchmarks/`), preuve de généricité (robot non-Ned), rapport final & répétition démo | Grille de recette `06_recette_et_soutenance.md` validée à 100 % |

---

## 2. Diagramme de Gantt indicatif (8 semaines)

```mermaid
gantt
    title Planning Projet Integrateur — ros1-ros2-gateway (Polytech Lille 4A)
    dateFormat  YYYY-MM-DD
    axisFormat  S%W

    section M0 Socle & Cadrage
    Audit PC, risques, repo Git & mock MATLAB      :done, m0a, 2026-12-03, 4d
    Validation enseignant (Ned, IP, flux)          :m0b, after m0a, 3d

    section M1 Bridge & Simulation
    Dockerfile multi-stage Jazzy+ROS One + CI      :m1a, after m0a, 7d
    Banc ROS 1 generique & test YAML whitelist     :m1b, after m1a, 5d

    section M2 Embarque RPi 4 16 Go
    Installation Ubuntu Server ARM64 & setup_rpi   :m2a, after m0b, 4d
    Fast DDS Unicast Ethernet Windows <-> RPi 4    :m2b, after m1b, 5d

    section M3 Niryo Ned & Fail-Safe
    Integration Couche 1 sur bras Niryo Ned        :m3a, after m2b, 7d
    Facade Couche 2 Ned + Watchdog coupure reseau  :m3b, after m3a, 7d

    section M4 Recette & Soutenance
    Benchmarks (Hz, jitter, RTT, CPU/RAM/SD)       :m4a, after m3b, 5d
    Preuve genericite, rapport & repetition demo   :m4b, after m4a, 6d
```

---

## 3. Répartition claire du binôme

Pour éviter les conflits Git et maximiser le parallélisme, chaque membre possède un périmètre principal avec revue croisée systématique par Pull Request :

| Domaine | **Binôme A — Embarqué & Bridge** | **Binôme B — MATLAB, Réseau DDS & Métrologie** |
| --- | --- | --- |
| **Périmètre principal** | `rpi_bridge/` (Docker ARM64, `bridge_topics.yaml`, scripts RPi 16 Go, façade Couche 2 Ned, watchdog) + `.github/workflows/` | `matlab_client/` (`setup_ros2_env.m`, Fast DDS Windows XML, `monitor_joint_states.m`, `send_trajectory.m`, `mock_ned_local.m`, benchmarks) |
| **Co-responsabilité** | `simulation_validation/` (simulateur ROS 1 générique) | `docs/` (CdC, architecture réseau, recette, soutenance) |
| **Intégration commune** | Tests croisés RPi 4 ↔ MATLAB sur Ethernet dédié, essais salle TP sur Niryo Ned, recette finale | Idem |

### Rituels binôme
- Point synchro 15 min avant chaque séance TP (vérification `git pull`, état RPi 4, objectifs du créneau).
- Toute modification de `bridge_topics.yaml` ou `.env.example` est validée à deux avant merge sur `main`.
