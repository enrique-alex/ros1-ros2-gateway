# Modèle URDF Niryo Ned pour MATLAB (`importrobot()`)

## Provenance exacte (dépôt de référence hors Git)

Cloné en lecture seule dans `C:\Projets\_refs\ned_ros` :
- **Ned 1 :** `niryo_robot_description/urdf/ned/niryo_ned.urdf.xacro` + `niryo_ned_param.urdf.xacro`
- **Ned 2 :** `niryo_robot_description/urdf/ned2/niryo_ned2.urdf.xacro` + `niryo_ned2_param.urdf.xacro`
- **Meshes STL :** `niryo_robot_description/meshes/ned/stl/` (0,13 Mo) et `meshes/ned2/stl/` (1,94 Mo).
- **Meshes Collada (`.dae`) :** **37,53 Mo** sur Ned 1 — volontairement **exclus de Git** (`.gitignore`).

## Fichiers dans ce dossier

- `niryo_ned.urdf` : URDF pur XML (macros `${...}` résolues numériquement, géométries primitives légères) immédiatement chargeable par `importrobot()` dès que **Robotics System Toolbox** est installé.
- `sync_urdf_from_refs.ps1` : copie localement (hors Git) les STL légers depuis `C:\Projets\_refs\ned_ros` et génère `meshes/ned/niryo_ned_stl.urdf` (auto-détecté par `monitor_joint_states.m`) pour un rendu maillé détaillé.

## Compatibilité Robotics System Toolbox

- **Poste MATLAB unique (Enrique, MATLAB R2026b) :** `Robotics System Toolbox 26.2` est installé et vérifié — `importrobot('matlab_client/urdf/niryo_ned.urdf', 'DataFormat', 'column')` (ou `meshes/ned/niryo_ned_stl.urdf` après `sync_urdf_from_refs.ps1`) charge directement les 8 corps (`base_link` → `tool_link`) et les 6 axes révolutes (`joint_1`..`joint_6`).
- **Mode générique hors 6 axes (`TEST-08`) :** `monitor_joint_states.m` bascule automatiquement sur l'affichage cinématique pur MATLAB lorsque le robot cible n'expose pas les 6 axes du Niryo Ned.
