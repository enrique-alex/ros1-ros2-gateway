# Benchmarks & Métrologie (`ros1-ros2-gateway`)

Ce dossier conserve les résultats chiffrés légers (fichiers CSV de synthèse et graphes PNG optimisés) produits par `matlab_client/tests/benchmark_joint_states.m` et `rpi_bridge/scripts/healthcheck.sh`.

## Indicateurs suivis (alignés `docs/02_cahier_des_charges.md`)

| Indicateur | Exigence | Cible |
| --- | --- | --- |
| Fréquence moyenne `/joint_states` | `REQ-PERF-01` | >= 45 Hz (source 50 Hz) |
| Gigue (écart-type période inter-messages) | `REQ-PERF-02` | <= 5 ms (Ethernet dédié) |
| Latence RTT (p95) | `REQ-PERF-03` | <= 20 ms |
| CPU / RAM conteneur `ros1_bridge` (RPi 4) | `REQ-PERF-04` | CPU < 50 % (1 cœur), RAM < 300 Mo |
| Espace disque libre microSD 16 Go | `REQ-STOR-01` | >= 6 Go libres |

## Convention de nommage

`YYYYMMDD_<mode>_<source>_benchmark.csv` (ex. `20261210_ethernet_ned_benchmark.csv`).  
Ne jamais commiter de fichiers `.mat`, `.bag` ou `.mcap` bruts dans ce dossier.
