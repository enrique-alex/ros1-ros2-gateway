# Modèles URDF Niryo Ned & Ned 2 pour MATLAB (`importrobot()` / `NedTwin`)

## Provenance exacte (dépôt de référence hors Git)

Cloné en lecture seule dans `C:\Projets\_refs\ned_ros` :
- **Ned 1 :** `niryo_robot_description/urdf/ned/niryo_ned.urdf.xacro` + `niryo_ned_param.urdf.xacro`
- **Ned 2 :** `niryo_robot_description/urdf/ned2/niryo_ned2.urdf.xacro` + `niryo_ned2_param.urdf.xacro`
- **Meshes STL :** `niryo_robot_description/meshes/ned/stl/` (0,13 Mo) et `meshes/ned2/stl/` (1,98 Mo).
- **Meshes Collada (`.dae`) :** **37,53 Mo** sur Ned 1 — volontairement **exclus de Git** (`.gitignore`).

## Fichiers dans ce dossier

- `niryo_ned.urdf` : URDF pur XML de **Niryo Ned 1** (macros `${...}` résolues numériquement, géométries primitives légères `<visual>` et `<collision>`) immédiatement chargeable par `importrobot()`.
- `niryo_ned2.urdf` : URDF pur XML de **Niryo Ned 2** (cinématique, limites articulaires et anneau LED spécifiques à Ned 2, géométries primitives `<visual>` et `<collision>`).
- `sync_urdf_from_refs.ps1` : copie localement (hors Git) les STL légers de `ned` et `ned2` depuis `C:\Projets\_refs\ned_ros` et génère `meshes/ned/niryo_ned_stl.urdf` ainsi que `meshes/ned2/niryo_ned2_stl.urdf` (avec les rotations RPY exactes des STL Ned 2).

## Compatibilité Robotics System Toolbox & NedTwin

- **Poste MATLAB unique (Enrique, MATLAB R2026b) :** `Robotics System Toolbox 26.2` charge nativement `niryo_ned_stl.urdf`, `niryo_ned2_stl.urdf`, `loadrobot("universalUR5e")` ou tout URDF générique via `nedtwin.RobotModelSpec`.
- **Mode générique hors 6 axes (`TEST-08`) :** `monitor_joint_states.m` conserve son fallback cinématique pur MATLAB lorsque le robot cible n'utilise pas `Robotics System Toolbox`.
