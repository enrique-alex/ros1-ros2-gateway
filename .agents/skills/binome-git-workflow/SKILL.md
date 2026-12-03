---
name: binome-git-workflow
description: Conventions Git du binôme Polytech Lille pour ros1-ros2-gateway (branches, commits conventionnels, revue PR et blocage strict des secrets et fichiers lourds).
---

# Skill : Workflow Git Binôme — `ros1-ros2-gateway`

## 1. Modèle de branches

- `main` : branche stable et démontrable en soutenance. **Aucun push direct** de code non testé ; toute intégration passe par une Pull Request relue par le binôme.
- `feat/<sujet>` : nouvelle fonctionnalité (ex. `feat/watchdog-failsafe`, `feat/ned-facade-calibration`).
- `fix/<sujet>` : correction de bug ou de configuration réseau (ex. `fix/fastdds-unicast-ports`).
- `docs/<sujet>` : cahier des charges, architecture, compte-rendu de recette.
- `bench/<sujet>` : scripts et résultats de mesures (CSV légers + graphiques PNG optimisés).

## 2. Commits conventionnels (Conventional Commits)

Format strict : `<type>(<scope>): <résumé impératif court>`

- **Types autorisés :** `feat`, `fix`, `docs`, `chore`, `refactor`, `test`, `ci`, `perf`.
- **Scopes recommandés :** `bridge`, `docker`, `matlab`, `facade`, `watchdog`, `sim`, `docs`, `ci`.
- **Exemples :**
  - `feat(matlab): add pure-MATLAB FK fallback for 3D joint monitor`
  - `fix(bridge): enforce transient_local QoS on /tf_static whitelist`
  - `docs(network): document Fast DDS 2.14 FASTRTPS_DEFAULT_PROFILES_FILE`

## 3. Garde-fous sécurité & hygiène (avant chaque commit)

Vérifier systématiquement `git status` et `git diff --cached` :
- **Interdit absolu :** `.env`, clés SSH (`id_ed25519*`, `*.pem`), tokens GitHub, mots de passe Wi-Fi/RPi, IP sensibles hors LAN local de labo.
- **Interdit binaire / artefacts :** `*.asv`, `*.mex*`, `*.mat` lourds, `slprj/`, `*.bag`, `*.mcap`, `*.db3`, `*.dae` (37 Mo sur Ned !), `*.tar*`, `build/`, `install/`.
- **Fins de ligne (Windows ↔ Linux) :** respecter `.gitattributes` (`eol=lf` obligatoire sur tous les `.sh`, `Dockerfile`, `.py`, `.yaml`, `.xml`). Vérifier qu'aucun script bash n'a de `\r\n` avant déploiement sur RPi 4.

## 4. Rythme de synchronisation binôme

1. Avant de coder : `git checkout main && git pull --rebase origin main && git checkout -b feat/<sujet>`.
2. Avant d'ouvrir la PR : exécuter les vérifications locales (syntaxe YAML/XML/Python/Bash, tests MATLAB en mode `local`).
3. En PR : décrire brièvement ce qui a été testé (sur simulateur local vs sur RPi 4 / robot physique) et toute modification de `.env.example` ou `bridge_topics.yaml`.
