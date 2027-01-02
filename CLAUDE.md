# Projet Drone

Quadrirotor 5 pouces construit et programmé de A à Z : estimation, commande et firmware écrits soi-même (pas Betaflight en vol).
Projet d'apprentissage : comprendre chaque brique compte autant que le résultat.

## Objectif final

Drone qui suit et éclate un ballon de couleur, par asservissement purement visuel.
- Caméra + CNN embarqué (Raspberry Pi) qui détecte le ballon. Boucle de visée ~5 Hz jugée acceptable.
- Le drone recentre la cible dans l'image (c'est ce qui contrôle le yaw), avance droit vers elle à faible inclinaison, garde son altitude, éclate le ballon avec une pique en bois.
- Pas de navigation, de trajectoire ni de waypoints : la convergence suffit. Une dérive est acceptable si la bande passante de l'asservissement visuel la domine.
- Essais en gymnase (intérieur, sans vent), ballon tenu par une personne, idéalement en mouvement. Ambition : détecter à 6-8 m.
- Pas de radiocommande (budget) : les modes passent par le Wi-Fi de la Pi.
- Machine à états prévue (sujette à évolution) : SOL, DÉCOLLAGE, STATIONNAIRE, TRACKING, MAINTIEN, ATTERRISSAGE. Cible perdue : stabilisation à vitesse nulle.

## V1 (en cours)

Décollage depuis le sol, montée à ~2-3 m, stationnaire stable en roll et pitch. Pas de caméra. Angle de yaw non contrôlé (dérive lente acceptée), vitesse de yaw régulée à 0 par le gyro.
La V1 doit poser les bases communes à la version finale : firmware, pilotes capteurs, boucle temps réel, sorties moteurs, sécurité. La version finale y ajoutera surtout la Pi, la vision et la communication.

## Matériel

- Contrôleur de vol : SpeedyBee F405 V4 (STM32F405, Cortex-M4F 168 MHz, FPU simple précision, 1 Mo flash, 192 Ko RAM). Livré avec Betaflight.
- ESC : SpeedyBee BLS 60A 4-en-1 (stack 30×30 avec le FC), 3-6S.
- Moteurs : 4 × iFlight XING-E Pro 2306 2450 KV. Hélices : HQProp 5×4.3×3 V2S tripales.
- Batterie : LiPo Tattu 4S 2300 mAh 75C (XT60). Smoke stopper Amass XT60.
- Raspberry Pi 4 (3 Go). Caméra et UBEC 5 V ≥ 3 A pour la Pi gérés par un collègue.
- À commander : châssis Mark4 5" 225 mm, chargeur équilibreur type B6AC, sac LiPo ignifugé.

## Organisation du dépôt

```
Hardware/             Fiche de la carte (brochage, capteurs, orientation IMU) + sauvegardes Betaflight brutes
V1/Python/            Référence : conception et simulation (validée)
  Estimator/            filtres complémentaires attitude & altitude (+ README, formulas.md)
    Calibration/          calibration à l'armement (biais gyro, p_ref) et application des biais IMU
  Servo Control/        commande + simulation boucle fermée (simu.py, command_loop.py)
V1/Cpp/               Portage C++17 du Python
  Core/                 code embarquable
    common/               types d'échange (io_types), constantes (math_utils)
    estimator/            calibration/ (biais IMU, calibration à l'armement) + attitude/ + altitude/
    control/              config_drone + attitude/ + altitude/ (contrôleur, rampe) + mixer/
  bench/                banc de replay C++ vs Python (voir bench/README.md)
  probe/                sonde de taille ARM : flash / RAM de Core/ (voir probe/README.md)
  cmake/                fichier toolchain arm-none-eabi (STM32F405)
  cross_compilation.md  notions : chaîne de compilation, CMake, liaison, mémoire
  CMakeLists.txt        cibles drone_core (bibliothèque), replay (PC) et size_probe (ARM)
```

## Conventions

- Repères : monde X avant, Y gauche, Z haut ; corps U avant, V gauche, W haut. Angles en rad, SI partout.
- `Core/` doit rester embarquable : `float` partout (pas de `double`, suffixe `f`), pas d'allocation dynamique, pas d'exceptions. `bench/` tourne sur PC et peut utiliser la bibliothèque standard librement.
- Le C++ garde la structure du Python (mêmes classes, mêmes noms de méthodes, même ordre d'opérations). Un fichier va dans le plus petit dossier qui contient tous ses utilisateurs.
- Signaux échangés entre blocs = structs de `io_types.hpp`. Paramètres = structs `Config*` avec valeurs par défaut identiques au Python.
- Méthodes `const` seulement si elles ne modifient pas l'état ; membres toujours initialisés.
- Toute modification de la chaîne embarquée se valide par le banc : `simu.py` → `replay` → `compare.py` (colonnes `_py` / `_cpp`, erreur relative < 1e-3).
- Build PC : CMake + GCC MSYS2 UCRT64 (`C:\msys64\ucrt64\bin`), dossier `V1/Cpp/build`.
- Build ARM : Arm GNU Toolchain 16.2 (`arm-none-eabi-g++`), dossier `V1/Cpp/build-arm`, configuré avec `"-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake" -DCMAKE_BUILD_TYPE=Release` (guillemets obligatoires sous PowerShell). Après toute modification de `Core/`, vérifier qu'aucun `__aeabi_d*` (double), `malloc`, `_Znw` ou `__cxa_throw` n'apparaît dans `size_probe.elf`.

## Travailler avec Claude

- Répondre en français. Code et commentaires du code en anglais.
- Démarche d'apprentissage : expliquer, relire, proposer des corrections ciblées. Ne pas écrire le projet à la place de l'utilisateur, sauf demande explicite (« fais-le »), et dans ce cas indiquer précisément chaque modification.
- Ne pas lancer la simulation Python sans demande (elle ouvre des fenêtres de graphes).

## Avancement

- [x] Estimateurs et commande conçus et validés en Python
- [x] Portage C++ de toute la chaîne embarquée, validé par le banc (écart relatif < 2e-4, dû au float)
- [x] Boucle de vitesse de yaw (PI sur r, k_psi estimé à 0.011 m), Python + C++ + banc
- [x] Compilation croisée ARM de `Core/` : 9,4 Ko de flash (0,9 %, dont 5,7 Ko de `libm`), 296 o de RAM hors pile, ni double, ni tas, ni exceptions. Reste à mesurer sur carte : temps d'exécution et pile.
- [x] Phase 1 matériel : FC seul sur USB avec Betaflight. Capteurs détectés et sains (ICM-42688-P, DPS310), brochage relevé, bruit au repos, sauvegarde usine, mode DFU vérifié avec pilote WinUSB (voir `Hardware/`).

Chantiers suivants (janvier : FC seul ; châssis, moteurs et Pi en février) :
- [ ] A. Calibration à l'armement : biais gyro + `p_ref` moyennés juste avant décollage, avec contrôle d'immobilité. Python → C++ → banc.
- [ ] B. Firmware maison (FC seul sur USB) : LED, liaison PC, IMU (SPI), baro (I2C), boucle 200 Hz exécutant `Core/` sur capteurs réels, temps d'exécution et pile, calibration 6 faces de l'accéléromètre.
- [ ] C. Protocole Pi ↔ FC et machine à états V1 (ARM / TAKEOFF / LAND / KILL, heartbeat, failsafe), testés avec le PC à la place de la Pi.
- [ ] D. Phase 2 matériel (optionnelle, soudure XT60 + condensateur) : FC + ESC + batterie derrière le smoke stopper, lecture tension batterie, firmware de l'ESC.
- [ ] E. Février : montage sur châssis, moteurs (sens, ordre, DShot), bruit moteurs en marche (blackbox, micro-SD) réinjecté dans la simulation, Pi réelle.
- [ ] Premier vol V1

## Décisions

- 2026-12-29 — Commande du vol dès la V1 : la Pi sert de « radiocommande ». PC ──Wi-Fi──► Pi ──UART──► FC. Commandes ARM / TAKEOFF / LAND / KILL ; heartbeat Pi → FC, failsafe si perdu (~0,5 s : atterrissage, ou coupure près du sol). Pas de déclenchement par minuteur. Même liaison que la version finale.
- 2026-12-31 — Calibrations : biais gyro et `p_ref` mesurés à chaque armement (pas à la mise sous tension : dérive thermique et de pression entre-temps). Biais et échelle de l'accéléromètre mesurés une fois pour toutes par la méthode des 6 faces, avec le firmware maison, puis stockés.

## Questions ouvertes

- Détails du protocole Pi ↔ FC (format des messages, débit, UART utilisé).
- Sécurité des premiers essais avec hélices (banc roll/pitch, sangle).
- Détection du sol et coupure des moteurs à l'atterrissage.
