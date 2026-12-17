# Définition des objectifs du projet : passerelle générique ROS 1 / ROS 2

**Cadre :** Projet intégrateur 4e année, Polytech Lille  
**Objet :** Formulation du besoin et des objectifs fonctionnels du projet (hors choix de solutions techniques).

---

## 1. Contexte et problématique

De nombreux robots déjà déployés en laboratoire ou en industrie fonctionnent encore sous ROS 1 (Robot Operating System, première génération). À l'inverse, les environnements logiciels récents dédiés à la supervision, à la commande ou au développement applicatif reposent désormais sur ROS 2.

Ces deux générations ne communiquent pas directement entre elles. Un poste ou une application ROS 2 ne peut donc ni lire l'état d'un robot ROS 1, ni lui envoyer des ordres sans intermédiaire.

Développer une liaison spécifique pour un seul robot et un seul logiciel client ne répondrait pas durablement au problème. Le moindre changement de robot, de système d'exploitation ou de langage de programmation obligerait à tout reconstruire.

## 2. Objectif principal

L'objectif central du projet est de concevoir et valider une **passerelle de communication bidirectionnelle, générique et portable entre ROS 1 et ROS 2**.

Cette passerelle doit permettre de **superviser** et de **piloter en sécurité** n'importe quel système robotique ROS 1 depuis n'importe quel environnement client ROS 2, indépendamment du système d'exploitation et du langage utilisé côté client (Linux, Windows, C/C++, Python ou tout outil scientifique ou industriel compatible ROS 2).

Le cœur du travail porte donc sur la passerelle elle-même : elle doit pouvoir être déportée d'un système ou d'un robot à un autre tout en conservant un fonctionnement fiable et reproductible.

## 3. Objectifs fonctionnels détaillés

Pour répondre à cet objectif principal, le système doit satisfaire cinq exigences fonctionnelles :

1. **Assurer l'interopérabilité bidirectionnelle ROS 1 / ROS 2.**  
   La passerelle doit remonter en continu l'état du robot (positions articulaires, repères géométriques, état général) vers l'espace ROS 2, et transmettre en sens inverse les consignes de mouvement ainsi que les commandes de service vers le robot ROS 1.

2. **Garantir l'indépendance vis-à-vis de l'environnement client.**  
   La passerelle doit rester agnostique du poste qui s'y connecte. Un utilisateur travaillant sous Linux en C++ ou en Python, comme un opérateur utilisant un autre outil scientifique compatible ROS 2, doit pouvoir exploiter le robot sans modifier la passerelle et sans installer de définitions propriétaires côté client.

3. **Garantir la réutilisabilité sur différents robots ROS 1.**  
   Le fonctionnement du pont ne doit pas être lié à un modèle particulier. Passer d'un robot à un autre doit reposer sur une adaptation de configuration, sans réécriture du cœur de la passerelle. Les éventuelles fonctions propres à un constructeur doivent rester isolées et optionnelles.

4. **Offrir des performances compatibles avec la supervision et la commande en temps réel.**  
   La transmission doit préserver une cadence régulière, un taux de perte négligeable et une latence suffisamment faible pour observer le robot en direct et exécuter des trajectoires fluides.

5. **Encadrer la sécurité d'exploitation et la tolérance aux pannes.**  
   Le système doit empêcher l'exécution de consignes incompatibles avec les limites du robot, permettre un arrêt rapide en cas d'anomalie et détecter rapidement toute coupure de communication afin de basculer dans un état sûr, avec reprise propre au retour du lien.

## 4. Validation attendue et périmètre

La validation du projet repose sur deux démonstrations complémentaires :

- **Un cas d'application complet sur matériel réel :** valider la supervision temps réel, le pilotage sécurisé et la détection de perte de liaison sur un bras robotique de la salle de TP (le Niryo Ned 2, utilisé comme support concret de démonstration).
- **Une preuve de généricité et de portabilité :** démontrer que la même passerelle fonctionne sans modification de son cœur sur un autre robot ROS 1 et reste exploitable depuis différents environnements clients (par exemple un client natif Linux en Python ou C++, en plus du poste de démonstration).

La passerelle vise la supervision cinématique et la commande de mouvement. Les usages très gourmands en bande passante (comme le transfert de flux vidéo haute définition) et la planification lourde embarquée restent en dehors du besoin visé.

## 5. Suite de la démarche

Cette note définit uniquement le besoin et les objectifs fonctionnels à atteindre. Les choix de solutions (architecture matérielle et logicielle, support embarqué retenu pour héberger la passerelle, choix de l'environnement client de démonstration, réglages réseau et protocoles) feront l'objet de l'étape suivante de conception, où chaque décision sera justifiée au regard de ces objectifs.
