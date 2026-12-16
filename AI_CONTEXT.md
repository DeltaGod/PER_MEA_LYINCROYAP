# Voilier autonome MEA — Contexte complet du projet

> **But de ce fichier :** donner à toute personne qui reprend le projet un contexte immédiat et complet. Il se suffit à lui-même : matériel, architecture du firmware, chaque choix de conception, chaque problème rencontré et sa solution, le logiciel de la station sol, les procédures de compilation et de flash, et le travail restant. À lire en entier avant de commencer.

---

## 0. En bref (à lire en premier)

- **Ce que c'est :** un **drone de surface autonome propulsé par le vent** (un petit voilier) construit autour d'une **LilyGO T-Beam V1.1** (ESP32). Sa mission est **l'acquisition autonome de données marines** : naviguer jusqu'à des waypoints GPS, relever des données de capteurs et envoyer la télémétrie en **LoRa 433 MHz** à une station sol.
- **C'est un projet d'école (PER)** en France. La documentation existe en **français et en espagnol** ; les commentaires du code mélangent **anglais, français et espagnol**. L'auteur du firmware communique en **anglais**.
- **La propulsion est une voile rigide à profil d'aile** qui s'oriente librement comme une girouette (environ 45° par rapport à la coque). La direction utilise **deux actionneurs** : un aileron binaire ±10° (choix de l'amure) et un **« safran » à treuil** multi-tours (cap). **Une seule hélice avec un ESC** sert de secours quand il n'y a pas de vent.
- **Il n'y a NI capteur de vent NI retour de position du safran ou de la voile.** La direction du vent est *estimée* à partir de la trace GPS. C'est la plus grosse limite de la conception.
- **État du firmware :** le contrôle manuel, le GPS et la navigation, et la télémétrie LoRa sont **faits et testés sur le matériel**. L'estimation du vent et la navigation autonome à la voile sont **codées mais jamais testées sur l'eau**. Les capteurs externes, l'enregistrement des données et la propulsion autonome **ne sont pas implémentés**.
- **Le firmware a été entièrement réécrit** à partir du code défectueux du premier groupe. Raison n°1 de la réécriture : l'ancien code utilisait `ESP32Servo` (LEDC), qui **casse la lecture de la radiocommande par interruptions**. La réécriture utilise **MCPWM** à la place.
- **Deux T-Beam sont utilisées :** une sur le bateau (le « drone »), une sur la table (le « transceiver », la radio de la station sol). Le transceiver fait le lien USB ↔ LoRa avec une interface web (« IHM »).
- **Pièges matériels qui piègent tout le monde :** la T-Beam ne peut être alimentée que par sa batterie ou son USB (pas par les broches du connecteur) → un câble USB a été soudé sur le rail 5 V du PCB en guise de rustine ; alimentée seulement par USB, la tension s'effondre (moteur par « à-coups », flash qui échoue). **Utiliser une LiPo chargée.**

---

## 1. Identité du projet et personnes

| | |
|---|---|
| **Projet** | PER — drone voilier de surface autonome pour l'acquisition de données océanographiques |
| **Carte** | LilyGO T-Beam V1.1 (ESP32 WROVER + LoRa SX1276 + GPS u-blox NEO-6M + gestion d'alimentation AXP192) |
| **Langage / cible** | C++ Arduino, cœur ESP32 Arduino 3.x |
| **Auteur du code d'origine** | Mohamed EL JILY (premier groupe — `boat.ino`, considéré aujourd'hui comme défectueux / ancien) |
| **Auteur du firmware actuel** | Facundo Arito (élève ingénieur ; a conçu le PCB V2 sous KiCad ; a réécrit tout le firmware) |
| **Dépôt Git** | `https://github.com/DeltaGod/PER_MEA_LYINCROYAP.git` (branche `main`) |
| **Lieu des essais** | Brest, France (≈ 48,36° N, −4,56° O) |
| **Langues dans le dépôt** | Rapports en français et en espagnol ; commentaires du code en anglais, français et espagnol |

---

## 2. Principe physique (comment le bateau fonctionne vraiment)

Le bateau est propulsé par une **voile à profil d'aile libre en rotation** sur un axe vertical. Grâce à sa forme aérodynamique, la voile s'aligne seule : le vent arrive toujours à environ 45° de l'axe de la coque — **aucun réglage actif de l'angle de voile n'est nécessaire** pour la propulsion de base.

La direction et le cap utilisent **deux actionneurs qui travaillent ensemble** :

| Actionneur | Composant | Rôle | Comportement |
|---|---|---|---|
| **Aileron de voile** | Servo Futaba S3003 | Petit volet au bord de fuite de la voile | **Binaire ±10° uniquement.** Choisit le côté vers lequel la voile pousse → choisit l'amure (bâbord / tribord). Codé comme un signe : `sailState = +1` ou `−1`. Seules les deux positions extrêmes ont un sens physique. |
| **Safran à treuil** | Graupner Regatta ECO II (mod. 5176) | Actionneur principal du cap | **Servo treuil multi-tours en position :** le PWM fixe une *position cible de l'axe*, pas une vitesse. 1500 µs = centre mécanique ; course totale = 6 tours ; tient sa position sous charge. |
| **Hélice** | Un ESC (Pro-Tronik Black Fet) | Propulsion de secours sans vent | Un seul ESC (la poussée différentielle à deux ESC d'origine a été supprimée sur le PCB V2). |

**Pas de capteur de vent.** La direction du vent est **déduite de la trace GPS** dans le temps (voir §10). Il n'y a pas non plus de **retour de position** sur le safran à treuil : le firmware ne connaît jamais vraiment l'angle réel du safran ou de la voile, seulement la valeur commandée.

**Résumé des commandes :**

| Pour… | On fait… |
|---|---|
| Changer le côté vers lequel la voile pousse (amure) | Basculer l'aileron ±10° (voie RC CH2) |
| Changer le cap | Bouger le treuil du safran (CH4) |
| Faire tourner l'hélice (sans vent) | Gaz CH3 (bidirectionnel ; mode manuel uniquement) |
| Changer de mode de fonctionnement | Interrupteur 3 positions CH5 |

---

## 3. Matériel

### 3.1 Composants principaux

| Composant | Détails |
|---|---|
| **LilyGO T-Beam V1.1** | ESP32-D0WDQ6-V3 (WROVER), LoRa SX1276 (433 MHz ici), GPS u-blox NEO-6M, circuit de gestion d'alimentation AXP192, support LiPo 18650/JST, USB-C |
| **Servo de voile** | Futaba S3003 — centre **1520 µs** (pas 1500 !), utilisé en binaire ±10° |
| **Treuil du safran** | Graupner Regatta ECO II 5176 — servo treuil, centre 1500 µs, course 6 tours, au repos 300–350 mA, **en charge jusqu'à 2,5–3,3 A** |
| **ESC** | Pro-Tronik Black Fet (BF20A/30A/45A). Le nombre de cellules LiPo et la coupure basse tension **se règlent obligatoirement avec la carte EPRG-3** (impossible depuis l'émetteur). Accepte le mode bidirectionnel. |
| **Émetteur RC** | Pro-Tronik PTR-6A — 6 voies FHSS 2,4 GHz, PWM 1000–2000 µs, 50 Hz. **Le minimum du manche des gaz est ≈ 1265 µs, pas 1000.** |
| **Récepteur RC** | Pro-Tronik R8X (8 voies), sécurité intégrée |
| **Antenne GPS** | Taoglas active, connecteur **u.FL** |
| **PCB** | Carte d'interface maison sous KiCad 9 ; V1 (défectueuse) et V2 (actuelle) |
| **Batterie** | Principale : LiPo 2S (~7,4 V) pour l'électronique. Propulsion : LiPo 4S séparée (Pichler 5500 mAh, 14,8 V nominal) pour l'ESC et le moteur uniquement, masse commune (voir `notice_batterie_propulsion.pdf`). Problème de coupure basse tension au §13. |

### 3.2 Brochage complet — PCB V2 (actuel ; la référence est `main/src/config/BoardConfig.h`)

| Signal | GPIO | Remarques |
|---|---|---|
| RC CH2 (bascule de voile) | 39 | SVN, entrée seule |
| RC CH3 (gaz) | 14 | libérée (ne partage plus l'I2C) |
| RC CH4 (treuil du safran) | 13 | libérée |
| RC CH5 (choix du mode) | 4 | interrupteur 3 positions |
| Sortie PWM servo de voile | 2 | via adaptateur de niveau NPN BC548 |
| Sortie PWM treuil du safran | 25 | via adaptateur de niveau NPN BC548 |
| Sortie PWM ESC1 | 15 | **un seul ESC** (ESC2 supprimé) |
| ADC batterie | 36 | SVP, ADC1_CH0, entrée seule ; pont diviseur externe R5 = 562k / R6 = 120k |
| LoRa SCK / MISO / MOSI / CS | 5 / 19 / 27 / 18 | SPI **HSPI** |
| **LoRa RST** | **23** | reset matériel (bonne broche ; la doc LilyGO indique 14 par erreur). Libre depuis la suppression de CH6. |
| LoRa IRQ (DIO0) | 26 | lecture par scrutation |
| GPS RX / TX (Serial1) | 34 / 12 | 9600 bauds |
| I2C SDA / SCL | 21 / 22 | AXP192 interne **+ connecteur d'extension** (LIBRE pour de futurs capteurs) |

**Ne JAMAIS utiliser GPIO35** : la T-Beam a un pont à faible impédance (~370 Ω) soudé en permanence dessus, qui consomme ~20 mA en continu. La mesure de la batterie se fait sur GPIO36.

**Conflits évités (résolus sur le PCB V2) :** GPIO21/22 sont maintenant réservées à l'I2C (la RC a été déplacée) ; GPIO23 est libre pour le RST du LoRa (CH6 supprimée) ; GPIO32/33 (DIO1/2 du LoRa) ne sont pas utilisées par la bibliothèque LoRa (scrutation sur DIO0 seulement), donc pas de conflit.

### 3.3 Remarques matérielles sur le PCB V2

- **Adaptation 3,3 V → 5 V :** les sorties PWM passent par des transistors **NPN BC548** (émetteur commun). Le transistor *inverse* le signal, donc MCPWM doit utiliser **`DUTY_MODE_0` (actif à l'état haut) sur LES DEUX voies** — `DUTY_MODE_1` inverse deux fois et tue le signal (c'était un vrai bug, voir §13).
- **Pont diviseur de la batterie :** R5 = 562 kΩ (côté haut ; le schéma indique « 560K » mais la pièce E96 montée est une **562 kΩ** — le code utilise bien 562000.0f, ne PAS « corriger » en 560k), R6 = 120 kΩ → rapport (562k + 120k) / 120k = **5,683** sur le papier, mais le **rapport réel mesuré sur la carte est ≈ 11,4** → ADC en **2,5 dB** avec `BAT_CAL_GAIN = 2.0047` (banc, octobre–novembre 2026 : en 11 dB la broche lisait 733 à 785 mV au lieu de 0,65 V). Le 2,5 dB est linéaire jusqu'à ~1250 mV sur la broche, soit ≈ 13 V de batterie : ne jamais brancher la 4S sur ce pont sans changer l'atténuation.
- **Rail 5 V :** régulateur abaisseur Pololu 2866 alimenté par la batterie.
- **I2C toujours actif :** `Wire.end()` a été retiré de l'init de l'AXP pour que le bus I2C reste disponible pour de futurs capteurs sur le connecteur d'extension.

---

## 4. Organisation du dépôt

> **Remarque sur le dossier racine :** le nom du dossier racine a déjà changé plusieurs fois. La **racine du projet** est le dossier qui contient `main/main.ino`.

```
<racine-du-projet>/
├── README.md                   — guide de compilation et d'utilisation (en partie ancien par rapport au firmware actuel)
├── AI_CONTEXT.md               — CE FICHIER
├── main/
│   ├── main.ino                — point d'entrée : application DroneApp ; setup(){begin()} loop(){update()}
│   └── src/
│       ├── app/DroneApp.*      — chef d'orchestre + ordonnanceur coopératif
│       ├── config/             — BoardConfig.h (broches / seuils), Calibration.h (valeurs en µs)
│       ├── core/Types.h        — ControlMode, RcFrame, ActuatorCommand, GpsPosition, Waypoint…
│       ├── control/            — ModeManager, ManualController, AutoController
│       ├── drivers/            — AxpPower, RcReceiver, McpwmActuators, GpsUart, LoRaRadio, BatteryAdc
│       ├── comm/LoRaComm.*     — construction de la trame d'état JSON + traitement des commandes
│       └── navigation/         — Navigator, MissionPlan, MissionManager,
│                                 navigation.h, oldNavigation.h, NavigationConfig.h, NavigationSelector.h
├── transceiver/transceiver.ino — programme de la T-Beam station sol (pont USB ↔ LoRa + ajout du RSSI)
├── IHM/                        — station sol web (FastAPI + MongoDB + Leaflet) ; start_ihm.sh / stop_ihm.sh
├── test/                       — tests unitaires sur PC — ACTUELLEMENT CASSÉS / PÉRIMÉS (voir §15)
└── docs/                       — rapports LaTeX (FR + ES) et PDF
```

**Anciens dossiers à IGNORER (défectueux / pour référence seulement) :**
- `Informatica/Arduino/boat/` — `boat.ino` d'origine du premier groupe (Mohamed EL JILY). Défectueux.
- `Informatica/Post_GPT/` — une réécriture antérieure assistée par GPT ; à utiliser seulement comme référence d'architecture.

> Particularité de l'Arduino IDE : il ne compile que les `.cpp` du dossier du sketch ou d'un sous-dossier `src/`. Tout le code du firmware est dans `main/src/...` et utilise des **inclusions relatives** (`../dossier/Foo.h`).

---

## 5. Architecture logicielle

**Style :** programmation objet en couches, **boucle d'événements coopérative** sur un seul cœur (pas de RTOS). `DroneApp::update()` tourne à chaque `loop()` et lance chaque tâche quand sa période est écoulée (pas de `delay()`, qui casserait la mesure des impulsions RC par interruptions).

```
main.ino
└── DroneApp (chef d'orchestre)
      ├── DRIVERS
      │   ├── AxpPower        — init AXP192 : LDO2 = LoRa, LDO3 = GPS, DCDC1 = 3,3 V, ADC batterie activé
      │   ├── RcReceiver      — 4 voies PWM sur interruption (CH2/3/4/5), portMUX sûr en ISR, perte après 100 ms
      │   ├── McpwmActuators  — MCPWM (PAS LEDC) pour voile / safran / ESC ; variation limitée
      │   ├── GpsUart         — Serial1, TinyGPSPlus ; envoie UBX CFG-CFG + CFG-ANT au démarrage
      │   ├── LoRaRadio       — SX1276, SPI HSPI, 433 MHz, émission bloquante, réception par scrutation
      │   └── BatteryAdc      — GPIO36, pont 5,683 × gain 2,0047, 2,5 dB, 16 mesures + filtre α = 0,1
      ├── COMM
      │   └── LoRaComm        — émission de la trame d'état JSON (1 Hz) + traitement des commandes reçues
      ├── CONTROL
      │   ├── ModeManager     — CH5 → ControlMode {Failsafe, Sail, Manual, Automatic}
      │   ├── ManualController— manuel unifié : voile (CH2) + safran (CH4) + moteur bidirectionnel (CH3)
      │   └── AutoController  — utilise navigation.h ; observation du vent ; convertit l'angle de safran en µs du treuil
      └── NAVIGATION
          ├── Navigator       — distance et cap par haversine (sans état)
          ├── MissionPlan     — jusqu'à 16 waypoints + mode (Linéaire / Circuit)
          └── MissionManager  — machine à états : Idle → Running → Returning → Complete ; emergencyReturn()
```

**Périodes de l'ordonnanceur** (`main/src/app/DroneApp.h`) :

| Tâche | Période |
|---|---|
| Boucle de contrôle (lecture RC → mode → actionneurs) | **20 ms (50 Hz)** |
| Mesure batterie | 250 ms |
| Affichage série de débogage | 200 ms (5 Hz) |
| Émission de la trame d'état LoRa | **1000 ms (1 Hz)** |
| Lecture GPS / réception LoRa | à chaque `loop()` (non ralenties) |

---

## 6. Choix techniques critiques (règles à ne pas changer)

1. **MCPWM, jamais LEDC.** Le périphérique LEDC de l'ESP32 (utilisé par `ESP32Servo` / `analogWrite`) perturbe la lecture RC par interruptions — les voies lisent 0. MCPWM est indépendant des interruptions GPIO. *Ne jamais remettre LEDC / ESP32Servo pour les actionneurs.*
2. **Lecture RC par interruptions, sûre en ISR.** Les interruptions GPIO CHANGE relèvent `micros()` sur les fronts ; sections critiques `portMUX` ; impulsion valide entre 800 et 2200 µs ; au-delà de 100 ms sans impulsion, la voie est perdue (renvoie 0). ISR en `IRAM_ATTR`.
3. **Toutes les commandes d'actionneurs en microsecondes**, jamais en degrés — correspond au matériel PWM, moins d'erreurs de conversion.
4. **La voile est binaire** (+1 / −1 → SAIL_PLUS_US / SAIL_MINUS_US), avec une zone morte au centre et l'état mémorisé.
5. **Limitation de vitesse de variation** sur la sortie ESC : **30 µs maximum par cycle de 20 ms** (≈ 1500 µs/s) pour éviter les à-coups mécaniques.
6. **Le BC548 impose `DUTY_MODE_0` sur les deux voies PWM** (le transistor inverse déjà).
7. **Les alimentations de l'AXP192 doivent être activées dans le code**, sinon le GPS et le LoRa ne sont pas alimentés. `Wire.end()` retiré → l'I2C reste actif.
8. **Le GPS a besoin d'une init UBX au démarrage :** CFG-CFG (retour usine, efface une config en flash qui peut couper le NMEA) + CFG-ANT (`flags=0x001B`, alimente l'amplificateur de l'antenne active et bascule la RF sur le connecteur u.FL).

---

## 7. Modes de contrôle (sélecteur CH5)

`ModeManager::decode()` (référence : `main/src/control/ModeManager.cpp` + `BoardConfig.h`) :

| Impulsion CH5 | Mode | Comportement |
|---|---|---|
| **≤ 1250 µs** | **Automatic** | Suit la mission LoRa (navigation autonome quand une cible est active et que le vent est connu) |
| **1400–1600 µs** | **Sail** | **Inactif** — toutes les sorties au neutre (valeurs par défaut de `ActuatorCommand{}`). Sert aussi de repli sûr si CH5 est hors plage. |
| **> 1800 µs** | **Manual** | Contrôle manuel unifié (voile + safran + moteur bidirectionnel) |
| **0 (signal perdu)** | **Failsafe** | **Se comporte comme Automatic** — suit la mission en autonome |

> ⚠️ **Sécurité :** Failsafe = autonome. Si la radiocommande est perdue, le bateau essaie de naviguer seul. Le mode autonome n'a **jamais été testé sur l'eau**, donc **le premier vrai essai doit se faire en Manual**, sur eau calme, avec un plan pour récupérer le bateau.
>
> Remarque : le sens *physique* du manche correspondant à CH5 bas ou haut dépend du réglage de l'émetteur (inversion de voie). Les valeurs du firmware ci-dessus font foi ; certains documents écrits à la main décrivent le sens du manche autrement.

Énumération (`core/Types.h`) : `ControlMode { Failsafe, Sail, Manual, Automatic }`. (Renommée à partir de l'ancienne séparation `ManualServo` / `ManualProp` lors de l'ajout du mode manuel unifié.)

---

## 8. Mode manuel (détail)

Une seule fonction, `ManualController::computeManual()`, commande tout :

- **CH2 → voile (binaire) :** zone morte de ±35 µs autour de 1500 µs. La première trame initialise l'état à partir de la position du manche (évite un saut à l'entrée). Dans la zone morte, le dernier état est conservé. Sortie = `SAIL_PLUS_US` (+10°) ou `SAIL_MINUS_US` (−10°).
- **CH4 → treuil du safran (en position) :** la course mesurée du manche `CH4_MIN_US=1180 … CH4_MAX_US=1790` est convertie linéairement en `ROTOR_MIN_US=1417 … ROTOR_MAX_US=1583` (= ±90° physiques). La zone morte centrale ramène à `ROTOR_CENTER_US=1500`.
- **CH3 → hélice (BIDIRECTIONNELLE) :** manche des gaz *à cran* (ne revient pas au centre tout seul). Voir ci-dessous.

### 8.1 Moteur bidirectionnel (ajouté ; le neutre de l'ESC est maintenant 1500 µs)

Au départ, le moteur allait seulement en avant de 0 à 100 % (ESC unidirectionnel, 1000 µs = arrêt). Il est passé à **±100 %** avec l'ESC en **mode bidirectionnel** (neutre = 1500 µs) :

| Manche CH3 | Puissance | µs ESC |
|---|---|---|
| `CH3_FULL_US` = 1100 | +100 % avant | 2000 |
| `CH3_CENTER_US` = 1545 (±`ESC_CENTER_DEADBAND_US` = 40) | 0 % arrêt | 1500 |
| `CH3_ZERO_US` = 1990 | −100 % arrière | 1000 |

Pour que tout le firmware reste cohérent, **le neutre à 1500 µs est utilisé partout** (`ESC_NEUTRAL_US`, aussi appelé `ESC_STOP_US`) : valeur au démarrage, Failsafe, mode Sail, arrêt automatique. La borne basse de l'écriture a été descendue à `ESC_REVERSE_MIN_US=1000` pour permettre la marche arrière. La valeur par défaut de `ActuatorCommand.esc1Us` et l'init des actionneurs sont passées de 1000 à 1500. La plage des gaz du mode automatique (`AUTO_ESC_*`) a été décalée dans la moitié avant (1600 / 1700 / 1850).

> ⚠️ **La marche arrière ne fonctionne physiquement que si l'ESC est programmé en mode bidirectionnel avec la carte EPRG-3.** Sinon, en dessous de 1500 µs rien ne se passe (avant seulement). `CH3_CENTER_US=1545` est un milieu supposé, à vérifier au banc.

---

## 9. Constantes de calibration (`main/src/config/Calibration.h`)

| Constante | Valeur | Remarques |
|---|---|---|
| `SAIL_CENTER_US` | 1520 | centre du Futaba S3003 (pas 1500) |
| `SAIL_PLUS_US` / `SAIL_MINUS_US` | 1575 / 1465 | ±10° — **à calibrer au banc** |
| `ROTOR_CENTER_US` | 1500 | centre du safran |
| `ROTOR_MIN_US` / `ROTOR_MAX_US` | 1417 / 1583 | ±90° physiques (manuel). Le matériel peut faire ±1080° mais c'est limité. |
| `ROTOR_RANGE_DEG` | 90 | demi-course physique |
| `ROTOR_AUTO_RANGE_DEG` | 20 | le mode auto n'utilise que ±20° du treuil (±90° était trop brutal) |
| `ESC_REVERSE_MIN_US` | 1000 | −100 % arrière (bidirectionnel) |
| `ESC_NEUTRAL_US` (= `ESC_STOP_US`) | 1500 | neutre / arrêt |
| `ESC_MAX_US` | 2000 | +100 % avant |
| `ESC_CENTER_DEADBAND_US` | 40 | zone morte au centre des gaz |
| `ESC_SLEW_US` | 30 µs/cycle | limite de variation |
| `AUTO_ESC_MIN/CRUISE/MAX_US` | 1600/1700/1850 | plage avant pour la propulsion auto (non testée) |
| `WIND_OBS_DISTANCE_M` | 30 | distance parcourue avant de figer l'estimation du vent |
| `WIND_OBS_SMOOTH_ALPHA` | 0.1 | facteur du lissage circulaire du cap GPS |
| Rapport du pont batterie | 5,683 | (562k + 120k) / 120k — rapport réel ≈ 11,4, corrigé par `BAT_CAL_GAIN` |
| `BAT_CAL_GAIN` | 2,0047 | calibration au banc en 2,5 dB (7,46 V au multimètre) |
| `RC_DEADBAND_US` | 35 | zone morte des manches |
| Seuils CH5 | 1250 / 1400–1600 / 1800 | Auto / Sail / Manual |

(L'ancien geste d'armement de l'ESC — gaz en bas pendant 2 s — a été **supprimé** avec le passage au bidirectionnel et au manuel unifié. Les constantes `ESC_ARM_*` ne servent plus.)

---

## 10. Navigation (autonome)

### 10.1 Estimation du vent (phase 5 — codée, non testée sur l'eau)

Pas de capteur de vent → le vent est observé en naviguant sur une amure fixe :
1. Une commande LoRa `wind-observation` la lance. Le bateau fixe la voile à +10° (une amure).
2. Le cap GPS est lissé par une moyenne glissante circulaire.
3. Après `WIND_OBS_DISTANCE_M` = 30 m parcourus, la direction du vent est figée à `cap_lissé + 90°` (via `nav_handleWindObservation`).
4. Sinon, une commande LoRa `wind-command {value: deg}` impose la direction du vent à la main (la solution de repli fiable).

Le champ `wobs` de la trame d'état donne l'avancement de l'observation (0–100 %), seulement pendant la mesure. ⚠️ Le décalage de +90° et le seuil de 30 m doivent être validés sur le terrain.

### 10.2 Algorithme de navigation à la voile (phase 6 — codé, non testé sur l'eau, sans tests unitaires)

`navigation.h` est un algorithme en un seul fichier d'en-tête **écrit par un membre de l'équipe** (branche `Testautoboat` de `DeltaGod/PER_MEA_LYINCROYAP`) et intégré ici. Il est partagé entre le firmware et une simulation. Fonctions publiques :
- `nav_handleNavigationWithState(state, boatHeading, wptHeading, wptDist, windDir, sailAngle, rudderAngle, reachedDist, boatLat, boatLng, wptLat, wptLng, corridorHalfWidth) → NavResult`
- `nav_handleWindObservation(...) → NavResult`

Ce qu'il fait :
- **Zones interdites au près et au portant** avec tirage de bords en zigzag (près interdit à ±45°, portant à ±20°).
- **Évitement de l'empannage** par une petite machine à états (on tourne en passant par le près).
- **Couloir latéral** autour de la ligne départ → waypoint (demi-largeur par défaut **100 m**).
- **Lofer / abattre** pour affiner le cap grâce à un intégrateur sur le safran.
- Choix plus malin de l'amure de départ (`nav_sideMovingTowardWaypoint` — prend le côté qui rapproche le plus du waypoint).
- Détection d'arrivée « a franchi le plan du waypoint dans le couloir » (`nav_hasPassedWaypoint`) en plus du test de distance.

**Mécanisme de sélection :** `AutoController.h` inclut `NavigationSelector.h`, qui choisit `navigation.h` ou `oldNavigation.h` selon `#define USE_OLD_NAVIGATION` dans `NavigationConfig.h` (par défaut **0** = algorithme actuel). `oldNavigation.h` est l'ancienne version de secours (conservée, non compilée par défaut).

**`AutoController`** enveloppe l'algorithme : il garde en mémoire `sailAngle_` / `rudderAngle_` (nécessaire à l'intégrateur lofer / abattre) et convertit les degrés de safran de la navigation **1 pour 1 en degrés physiques du treuil, limités à ±`ROTOR_AUTO_RANGE_DEG` = 20°**. Historique : la conversion d'origine saturait ; une première correction faisait correspondre ±20° à ±90° complets, que l'auteur a trouvé beaucoup trop brutal (« demasiado elevado ») ; retour à une course physique douce de ±20°. Le mode manuel garde les ±90° complets.

**Ce qui manque pour une vraie autonomie :** un **WinchTracker** (le Regatta ECO II n'a pas de retour de position, donc le firmware ne peut pas connaître la vraie position du safran — elle est intégrée en boucle ouverte). La propulsion autonome (ESC en mode auto) n'est pratiquement pas utilisée.

---

## 11. Protocole LoRa

**Radio :** SX1276, **433 MHz**, SF7 / BW 125 kHz / CR 4/5 par défaut. L'émission est **bloquante** (`LoRa.endPacket()` ≈ 450 ms pour un paquet d'environ 210 octets en SF7 — bloque la boucle une fois par seconde ; acceptable pour l'instant, à rendre non bloquante avant de vrais essais autonomes sur l'eau). Analyse avec `strstr()` sur des tampons de caractères (pas d'ArduinoJson).

### 11.1 Trame d'état (drone → sol, 1 Hz), format actuel

```json
{"origin":"boat","type":"info","message":{
  "mode":"standby|route-ready|navigate",
  "location":[48.36000,-4.56000],
  "servos":{"sail":10,"rudder":-12},
  "heading":270,"wind":180,"bat":7.42,
  "fix":1,"sat":7,"hdop":2.2,"rc":1,
  "wt":3,"wc":1,"wobs":42,"rssi":-104}}
```
- `servos.sail` = ±10° (binaire) ; `servos.rudder` = degrés du treuil (manuel ±90° / auto ±20°).
- `fix/sat/hdop` = état du GPS ; `rc` = 1 si le récepteur fournit des impulsions.
- `wt` / `wc` = nombre total / numéro du waypoint en cours (aplati depuis l'ancien `waypoints:{total,current}` pour gagner des octets).
- `wobs` = avancement de l'observation du vent 0–100 %, **présent seulement pendant la mesure**.
- **`rssi` n'est PAS envoyé par le bateau** — c'est le *transceiver* qui ajoute `,"rssi":<packetRssi>` avant les `}}` de fin de chaque ligne transmise (mesuré côté sol et passé par l'USB → ne compte pas dans les 255 octets du tampon LoRa).
- **`control_mode` a été supprimé** (complètement redondant avec `mode` ; l'IHM le déduit). Correspondance des modes : Failsafe / Manual / Sail → `standby`, Auto + Idle/Complete → `route-ready`, Auto + Running/Returning → `navigate`.
- Taille ≈ 210 octets (≈ 232 octets au pire avec `wobs`) — bien en dessous de la limite de **255 octets** du tampon SX1276. À garder petite : cap en entier, position à 5 décimales.
- RSSI mesuré entre −101 et −106 dBm à courte distance (testé sur le matériel).

### 11.2 Commandes (sol → drone)

```json
{"origin":"server","type":"command","message":{"navigate":true}}
{"origin":"server","type":"command","message":{"stop":true}}
{"origin":"server","type":"command","message":{"restart":true}}
{"origin":"server","type":"command","message":{"wind-observation":true}}
{"origin":"server","type":"command","message":{"wind-command":{"value":225}}}
{"origin":"server","type":"command","message":{"home":{"lat":48.36,"lon":-4.56}}}
{"origin":"server","type":"command","message":{"waypoints":{"number":2,"points":"48.36,-4.56,48.37,-4.55"}}}
```
Les 7 commandes montantes ont été vérifiées sur le matériel.

### 11.3 Transceiver (T-Beam au sol)

`transceiver/transceiver.ino` sur une seconde T-Beam, USB à 115200 bauds. Fait le lien port série USB ↔ LoRa. Accepte des commandes courtes (`navigate`, `stop`, `restart`, `wind-obs`, `wind <deg>`, `home <lat,lon>`, `wpt <lat,lon,...>`) et le JSON brut tel quel, et **ajoute le RSSI** à chaque trame d'état transmise.

---

## 12. Interface web de la station sol (IHM)

Dans `IHM/`. Technologies : serveur web **Python FastAPI** + **MongoDB** (Docker, port 27017) + **`serial_link.py`** (lit et écrit sur le port série du transceiver, utilise MongoDB comme file de messages) + une carte **Leaflet.js** dans le navigateur (port **5000**), qui interroge `/api/messages` à 1 Hz.

**Dépendances Python** (`IHM/requirements.txt`) : `fastapi`, `uvicorn`, `pymongo[asyncio]`, `pyserial`, `python-dotenv`. **MongoDB** via `IHM/docker-compose.yml` (`mongo:7`).

**Fonctions :** carte avec la position du bateau ; placement des waypoints par clic + envoi de la route ; panneau d'état avec voyants (Liaison / GPS / Batterie / RC / Contrôle) + RSSI ; rose des vents ; prédiction de trajectoire (`nav.js` = copie exacte en JS de `navigation.h` + un simulateur cinématique) ; barre d'avancement de la mesure du vent ; bascule Sim / Réel ; points d'accès `/api/start /stop /set-mode /reconnect /reset-transceiver /navigate /wind-observation /wind-command /send-route`.

**Détection automatique du transceiver :** les deux T-Beam ont une puce Silicon Labs **CP2104** avec un numéro de série unique. `config.py` trouve le port du transceiver dans `/dev/serial/by-id/` grâce à son numéro de série (pas besoin d'udev ni de root) ; `serial_link.py` le retrouve et se reconnecte quand l'USB se réénumère, et ouvre le port avec `dsrdtr/rtscts=False` pour ne pas redémarrer l'ESP32. **Numéros de série : transceiver = `01C00B54`, bateau = `02126CF1`.** (Règle udev facultative dans `IHM/99-autoboat.rules`.)

**Lancer (Linux) :**
```bash
cd IHM
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # une seule fois
./start_ihm.sh                 # détecte le transceiver ; ouvre http://localhost:5000
./start_ihm.sh /dev/ttyUSB0    # ou imposer le port
./stop_ihm.sh                  # libère le port 5000, arrête MongoDB
```
`start_ihm.sh` lance MongoDB (docker compose), `serial_link.py`, `webserver.py`, puis ouvre le navigateur. Les scripts sont robustes (TERM puis KILL, libèrent le processus uvicorn sur le port 5000, `docker compose down`, `python -u`).

**Lancer (Windows) :** le plus simple est **WSL2 + Docker Desktop** (mêmes scripts dans Ubuntu) ; rattacher l'USB à WSL avec **`usbipd-win`** (`usbipd bind/attach --wsl --busid <id>`). Autre solution sous Windows directement : Docker Desktop + Python, lancer à la main `docker compose up`, `python serial_link.py`, `python webserver.py`, et mettre `SERIAL_PORT_REAL=COMx` dans `.env`.

> ⚠️ **EDUROAM ne fonctionne pas.** Sur le WiFi EDUROAM de l'école, l'IHM ne marche pas (isolation des clients / pare-feu / proxy qui bloquent Docker, MongoDB et les communications locales). **Solution testée par le groupe : connecter l'ordinateur au partage de connexion d'un téléphone.**
>
> ⚠️ **Ne jamais ouvrir un moniteur série** (gtkterm, moniteur de l'Arduino IDE, pyserial) sur le port du transceiver **pendant que l'IHM tourne** — deux lecteurs corrompent le JSON.

---

## 13. Problèmes rencontrés et solutions (liste complète)

### 13.1 Résolus

| Problème | Cause | Solution |
|---|---|---|
| **Voies RC à 0 quand les servos sont actifs** | `ESP32Servo` utilise LEDC, qui casse le décodage RC par interruptions GPIO | Actionneurs réécrits sur **MCPWM** ; ne jamais utiliser LEDC |
| **Broches RC en conflit avec l'I2C / AXP192** | L'ancien code utilisait GPIO21/22 (I2C) et GPIO23 (RST du LoRa) pour la RC | Le PCB V2 a déplacé la RC sur GPIO39/14/13/4 ; CH6 supprimée |
| **Consommation continue de ~20 mA** | GPIO35 a un pont à faible impédance soudé dessus | Ne jamais lire GPIO35 ; ADC batterie sur GPIO36 + pont à haute impédance |
| **Le RST du LoRa ne marchait pas** | La doc LilyGO indique GPIO14 ; sur la carte c'est GPIO23 | Utiliser GPIO23 |
| **Servo du safran mort** | `MCPWM_DUTY_MODE_1` sur OPR_B inversé deux fois à travers le BC548 | `DUTY_MODE_0` sur les deux voies |
| **ESC jamais armé** | Minimum des gaz du PTR-6A ≈ 1265 µs ; le seuil d'armement était 1050 | Monté à 1300 (puis armement supprimé avec le passage au bidirectionnel) |
| **Bloqué en Automatic au démarrage** | ModeManager lisait CH4 au lieu de CH5 | Lire `frame.ch5` |
| **GPS muet (pas de NMEA)** | Une config CFG-PRT enregistrée dans la flash du NEO-6M coupait la sortie NMEA | Envoyer **UBX CFG-CFG** (retour usine) au démarrage |
| **GPS : 0 satellite avec l'antenne externe** | Surveillance d'antenne désactivée → amplificateur de l'antenne active non alimenté, RF sur l'antenne interne | Envoyer **UBX CFG-ANT** `flags=0x001B` |
| **Batterie lue à 17,9 V** | Résistances du pont physiquement inversées (120k / 562k) | Remettre les résistances dans le bon sens (le code était juste) |
| **Lecture batterie fausse / instable (bat ≈ 4,4 V pour 7,5 V)** | Pont réel ≈ 11,4 (pas 5,68) + dérive de l'ADC en 11 dB | ADC en 2,5 dB, 16 mesures, filtre, `BAT_CAL_GAIN = 2.0047` |
| **Port série occupé au moment du flash** | Un moniteur ou un script tenait le port | `fuser /dev/ttyUSB0` + kill, ou fermer le moniteur |

### 13.2 Alimentation — le gros problème (la T-Beam ne peut pas être alimentée par les broches du connecteur)

La T-Beam V1.1 **ne s'alimente de façon fiable que par son support de batterie (JST) ou par l'USB**, **pas** en injectant 5 V sur les broches du connecteur d'extension. Or le PCB V2 a été conçu pour alimenter la T-Beam par la broche `+5V` du connecteur (sortie du Pololu). Cette broche est sur le chemin USB-VBUS **après la diode de protection** et **n'atteint pas toujours l'AXP192** (le circuit qui active les alimentations 3,3 V / GPS / LoRa). Alimenté par les broches, l'AXP192 **ne démarre souvent pas**, et sous charge la tension s'effondre (bateau observé à **~0,81 V**), ce qui fait aussi réénumérer la puce USB-série CP2104 (`cp210x ... status -19`).

**Rustine adoptée :** un câble USB-A → USB-C a été coupé ; **le côté USB-A (+5 V / GND) est soudé directement sur le rail 5 V du PCB**, et l'USB-C est branché sur la T-Beam — l'alimentation du PCB entre donc par le *chemin USB valide* de la T-Beam (VBUS → AXP192). C'est une rustine peu propre. Une vraie révision du PCB devrait amener l'alimentation sur la bonne entrée de la T-Beam (VBUS ou la prise batterie JST), pas sur la broche `+5V` du connecteur.

### 13.3 Moteur par « à-coups » — coupure basse tension de l'ESC (PAS un bug du code)

À ~7 V, le moteur tourne par à-coups : il tourne un instant, se coupe, et ne redémarre qu'après être repassé à 0 %. **Cause :** la **coupure basse tension** de l'ESC. Une 2S à 7 V fait ~3,5 V par cellule ; sous la charge du moteur elle descend sous le seuil de coupure de l'ESC (~3,0–3,2 V par cellule), l'ESC coupe pour protéger la batterie, la tension remonte à vide, la coupure se réarme → à-coups. Bien pire si le nombre de cellules de l'ESC est mal programmé. **Solution :** une batterie bien chargée et **programmer le nombre de cellules / la coupure basse tension avec la carte EPRG-3** ; la solution documentée par le groupe était de **mettre des LiPo en série pour une tension plus élevée** (~15,4 V) et d'ajouter de la capacité / de la place pour la batterie ; le choix retenu en 2026 est une **batterie de propulsion 4S séparée** (14,8 V nominal). Aucune modification du code ne règle ce problème.

### 13.4 Le flash échoue — même chute de tension

`arduino-cli upload` échoue à répétition (`chip stopped responding`, `No serial data received`) avec la CP2104 qui se réénumère pendant l'écriture — **seulement quand la T-Beam est alimentée par le PCB**. Le pic de courant de l'effacement / écriture de la flash fait chuter la tension de l'ESP32. **Solution :** débrancher la T-Beam du PCB, la flasher, puis (sans débrancher l'USB) la remettre sur le PCB. Ou maintenir BOOT/IO0 + appuyer sur RST pour forcer le mode bootloader, et utiliser un bon câble USB.

---

## 14. Problèmes ouverts et améliorations proposées (travail futur)

| Problème ouvert | Amélioration proposée | Connecteur / remarque |
|---|---|---|
| **Portée LoRa très faible** (antenne dans le boîtier électronique) | **Antenne 433 MHz externe sur le mât principal**, en hauteur, loin du boîtier, du métal et de l'électronique | Le SX1276 de la T-Beam a un connecteur **u.FL/IPEX** ; les antennes 433 externes sont en **SMA** → il faut une **queue de cochon u.FL → SMA** (en 433 MHz, pas 2,4 GHz) |
| **GPS irrégulier** (position intermittente, peu de satellites) | **Antenne GPS active externe sur le pont**, avec vue dégagée sur le ciel, loin du LoRa et de l'électronique | L'entrée du NEO-6M est en **u.FL** ; les antennes actives sont souvent en **SMA** → adaptateur ; l'antenne doit être **active** (surveillance déjà activée dans le firmware) |
| **Pas de direction du vent ni de position de la voile → position réelle du safran inconnue** | **2 capteurs** (direction du vent + position de la voile) sur le **bus I2C via le connecteur d'extension existant du PCB** (GPIO21/22). Avec les deux, on peut déduire la vraie position du safran et fermer la boucle de contrôle | Le firmware réserve déjà l'I2C ; il faut écrire un driver `SensorBus` |
| **Peu de place pour la batterie dans le boîtier** | Revoir la mécanique pour une batterie plus grosse (garder la tension au-dessus de la coupure de l'ESC pendant toute la mission) ; prévoir les nouveaux capteurs et les connecteurs d'antenne | lié au §13.3 |
| **Pas de retour de position du safran** | **WinchTracker** logiciel (intégrer vitesse × temps) ou un vrai codeur | nécessaire pour une direction autonome fiable |
| **Pas de capteurs externes ni d'enregistrement des données** | Implémenter la phase 4 (`SensorBus`, I2C) et la phase 7 (enregistrement SPIFFS / SD) | c'est le *vrai but* du drone |
| **Propulsion autonome inutilisée** | Brancher l'ESC dans le mode auto (PropulsionAutoMode) pour les portions sans vent | `AUTO_ESC_*` déjà orientés vers l'avant |
| **Tests unitaires cassés** | Réécrire `test/test_runner.cpp` pour le comportement actuel | voir §15 |

---

## 15. Compilation, flash, état

### 15.1 Compiler et flasher (`arduino-cli`, FQBN `esp32:esp32:t-beam`)

```bash
# chemins relatifs à la racine du projet (dossier qui contient main/)
~/bin/arduino-cli compile --fqbn esp32:esp32:t-beam main
~/bin/arduino-cli upload  --port /dev/ttyUSB0 --fqbn esp32:esp32:t-beam main          # bateau
~/bin/arduino-cli upload  --port /dev/ttyUSB0 --fqbn esp32:esp32:t-beam transceiver   # radio sol
```
- **Bibliothèques :** cœur ESP32 Arduino 3.x, `AXP202X_Library` 1.1.2, `TinyGPSPlus` 1.0.3, `LoRa` 0.8.0.
- **Taille :** firmware du drone ≈ **28 % de la flash, 7 % de la RAM** (368 Ko / 25 Ko). Transceiver ≈ 23 % / 6 %.
- Identifier les cartes par leur numéro de série : `ls -l /dev/serial/by-id/` → bateau `02126CF1`, transceiver `01C00B54`.
- **Si le flash échoue (chute de tension) :** alimenter avec une LiPo chargée, ou BOOT/IO0 + RST, ou l'astuce « débrancher du PCB, flasher, remettre » (§13.4).
- Moniteur série à 115200 bauds (désactiver DTR/RTS pour ne pas bloquer l'ESP32 en reset).

### 15.2 Messages au démarrage (carte en bon état)
```
[BAT]  ADC init GPIO36 attn=2.5dB divider=5.683x gain=2.0047 offset=0.000V -> <tension>V (pin <mV>mV)
[LORA] OK  — 433 MHz, TX heartbeat 1 Hz
[ACT]  OK  — sail=1520 rotor=1500 esc=1500
[GPS ] ... (NO FIX tant qu'il n'y a pas de satellites ; la LED TIMEPULSE clignote à 1 Hz quand la position est trouvée)
```

### 15.3 État des phases

| Phase | Contenu | État |
|---|---|---|
| 1 — Radiocommande manuelle | AXP192, interruptions RC, MCPWM, modes, manuel unifié + moteur bidirectionnel | ✅ Codé et testé sur le matériel |
| 2 — GPS + navigation | GpsUart, Navigator, MissionManager | ✅ Testé en extérieur (position obtenue) |
| 3 — LoRa | Trame d'état + commandes + transceiver | ✅ Testé sur le matériel (RSSI −101…−106 dBm) |
| 5 — Estimation du vent | Trace GPS + valeur imposée à la main | ✅ Codé, **non testé sur l'eau** |
| 6 — Navigation autonome à la voile | navigation.h (Testautoboat), AutoController | ✅ Codé, **non testé sur l'eau, sans tests unitaires** |
| 4 — Capteurs (I2C) | SensorBus — le vrai but du drone : les données | ❌ Pas commencé |
| 7 — Enregistrement / mission complète | SPIFFS / SD, propulsion autonome, WinchTracker | ❌ Pas commencé |

**Les tests sont périmés / cassés :** `test/test_runner.cpp` date d'avant la réorganisation en `main/src/`, le passage à un seul ESC et le renommage Sail / Manual (il utilise `esc2Us`, les anciens seuils, `isEscArmed()`). L'ancien jalon « 106/106 tests réussis » ne compile plus. Le firmware lui-même compile et se flashe sans problème.

---

## 16. Checklist avant l'essai (avant de mettre le bateau à l'eau)

1. **Charger la LiPo** et la brancher sur le support de batterie (jamais d'alimentation par les broches du connecteur). Plus de capacité / de tension aide contre la coupure basse tension.
2. **Programmer l'ESC** avec la carte EPRG-3 : nombre de cellules, coupure basse tension et **mode bidirectionnel** (sinon pas de marche arrière).
3. **Calibrer au banc** `SAIL_PLUS_US` / `SAIL_MINUS_US` et vérifier `CH3_CENTER_US`.
4. Vérifier la **correspondance des modes CH5** sur votre émetteur (Failsafe = autonome !).
5. **Premier essai en Manual**, sur eau calme, avec un plan pour récupérer le bateau (bateau / bout). Le mode autonome n'a jamais tourné sur l'eau.
6. Ne pas ouvrir de moniteur série sur le transceiver pendant que l'IHM tourne.

---

## 17. Glossaire (le code mélange anglais, français et espagnol)

| Terme | Sens |
|---|---|
| **voile** (FR) / vela (ES) / sail (EN) | voile |
| **safran** (FR) / rudder (EN) | safran (la direction commandée par le treuil) |
| **amure** (FR) / amura (ES) / tack (EN) | côté par lequel le bateau reçoit le vent |
| **lofer** / orzar (ES) / luff up (EN) | se rapprocher du vent |
| **abattre** / arribar (ES) / bear away (EN) | s'éloigner du vent |
| **empannage** / gybe (EN) | faire passer l'arrière du bateau dans le vent (évité par l'algorithme) |
| **près** / upwind (EN) | naviguer face au vent (zone interdite ±45°) |
| **portant** / downwind (EN) | naviguer vent arrière (zone interdite ±20°) |
| **cross-track** | écart latéral par rapport à la ligne départ → waypoint (couloir) |
| **treuil** / winch (EN) | le servo multi-tours en position qui commande le safran |
| **IHM** | Interface Homme-Machine = l'interface web de la station sol |
| **heartbeat** | la trame d'état JSON envoyée à 1 Hz du bateau vers le sol |

---

## 18. Où lire plus de détails

- **`docs/informe_proyecto_es.tex` / `.pdf`** — rapport technique complet en **espagnol** (avec un guide d'utilisation pour le groupe suivant, l'installation de l'IHM sous Linux / Windows, les problèmes et améliorations).
- **`docs/rapport_projet_fr.tex` / `.pdf`** — traduction **française** du rapport espagnol.
- **`docs/rapport_projet.tex`** — ancien rapport en français (v2), en partie dépassé.
- **`README.md`** — compilation et utilisation ; en partie ancien par rapport au firmware actuel (mentionne encore deux ESC et les anciens noms de modes par endroits).
- **`02.Electronique/rapport_lecture_batterie_adc.pdf`** (Drive) — correction de la lecture de la tension batterie.

> Quand la documentation et le code ne sont pas d'accord, **c'est le code qui fait foi.** Les changements récents du code (moteur bidirectionnel, mode manuel unifié, amélioration de la navigation, nouvelle organisation des dossiers) ne sont peut-être pas repris partout dans le texte.
