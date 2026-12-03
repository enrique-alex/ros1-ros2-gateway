# Watchdog Réseau & Fail-Safe (`REQ-SAFE-02`)

Supervise en continu la fraîcheur des deux liens critiques sur la Raspberry Pi 4 :
1. **Lien Robot ROS 1 ↔ RPi 4 :** fraîcheur des messages reçus sur `/joint_states`.
2. **Lien PC MATLAB ↔ RPi 4 :** fraîcheur du heartbeat optionnel `/gateway/matlab_heartbeat` (`std_msgs/Header`).

## Machine d'états

- `INIT` : démarrage, attente du premier flux `/joint_states`.
- `OK` : flux robot (et client MATLAB si connecté) dans le délai nominal (`<= WATCHDOG_TIMEOUT_SEC`, défaut `1.5 s`).
- `DEGRADED` : perte du heartbeat MATLAB alors que le robot reste joignable (passage en mode observation uniquement).
- `FAILSAFE` : perte de `/joint_states` au-delà de `WATCHDOG_TIMEOUT_SEC` (coupure câble / crash bridge / arrêt robot). Publication immédiate de l'état JSON sur `/gateway/watchdog_state`.
