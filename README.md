# Voilier autonome MEA — Firmware

Firmware d'un drone de surface autonome propulsé par le vent, basé sur la carte LilyGO T-Beam V1.1 (ESP32).  
Le drone relève des mesures scientifiques à des waypoints GPS en utilisant le vent, avec une propulsion par hélice en secours quand il n'y a pas assez de vent.

> **Attention :** certaines parties de ce README datent d'avant le PCB V2 (brochage, deux ESC, noms des modes). En cas de doute, `AI_CONTEXT.md` et le code (`main/src/config/BoardConfig.h`) font foi.

---

## Principe physique

La coque porte une **voile à profil d'aile, libre en rotation** sur un axe vertical. Grâce à sa forme aérodynamique, la voile s'aligne toute seule : le vent arrive toujours à environ 45° de l'axe du bateau. Aucun réglage actif de l'angle de voile n'est nécessaire pour la propulsion de base.

**Le cap** est contrôlé par deux actionneurs qui travaillent ensemble :

| Actionneur | Comment il dirige le bateau |
|---|---|
| **Servo d'aileron** (bord de fuite de la voile) | Un braquage binaire de ±10° crée une force latérale qui pousse la coque à bâbord ou à tribord : il choisit l'amure du bateau |
| **Treuil du rotor/safran** (arrière) | Treuil multi-tours relié à un rotor qui sert de safran — l'écart par rapport à 1500 µs fixe la vitesse et le sens de rotation, donc le cap |

Quand le vent est insuffisant, **deux ESC en poussée différentielle** prennent le relais pour propulser et diriger le bateau à l'hélice.

La direction du vent n'est jamais mesurée directement : elle est **estimée à partir de l'historique de la trace GPS** sur deux amures (phase 5).

---

## Matériel

| Composant | Détails |
|---|---|
| **Carte principale** | LilyGO T-Beam V1.1 — ESP32 WROVER + GPS u-blox NEO-6M + LoRa SX1276 433 MHz + gestion d'alimentation AXP192 |
| **PCB maison** | PCB V2 (KiCad 9.0) — adaptateurs de niveau NPN 3,3 → 5 V sur les sorties PWM, régulateur abaisseur Pololu 5 V, borniers à vis pour les ESC et servos |
| **Servo de voile** | Futaba S3003 — aileron au bord de fuite de la voile, braquage binaire ±10° uniquement (centre = 1520 µs) |
| **Servo du rotor** | Graupner Regatta ECO II (modèle 5176) — **servo treuil**, 6 tours complets, contrôle le cap par la liaison rotor/safran |
| **ESC** | Pro-Tronik Black Fet ×2 (BF30A ou BF45A) — direction par poussée différentielle, à programmer avec la carte EPRG-3 pour le bon nombre de cellules LiPo |
| **Radiocommande** | Émetteur Pro-Tronik PTR-6A + récepteur R8X 8 voies, 2,4 GHz FHSS |
| **Batterie** | LiPo 3S–4S — nécessaire au démarrage à chaud du GPS (sans elle, démarrage à froid à chaque mise sous tension, environ 2 min de plus pour avoir la position) |

### Brochage

| Signal | GPIO | Remarques |
|---|---|---|
| RC CH2 (bascule de voile) | 13 | Entrée PWM sur interruption |
| RC CH3 (gaz) | 22 | Partagée avec SCL de l'AXP192 — OK après `Wire.end()` |
| RC CH4 (rotor / différentiel) | 21 | Partagée avec SDA de l'AXP192 — OK après `Wire.end()` |
| RC CH5 (choix du mode) | 4 | Interrupteur 3 positions |
| RC CH6 (réservé) | 23 | En conflit avec le RST du LoRa — le driver LoRa n'utilise pas le reset matériel, pas de problème en pratique |
| PWM servo de voile | 2 | MCPWM Timer 0A |
| PWM treuil du rotor | 25 | MCPWM Timer 0B |
| PWM ESC 1 | 32 | MCPWM Timer 1A |
| PWM ESC 2 | 33 | MCPWM Timer 1B |
| ADC batterie | 36 | ADC1_CH0 (SVP), entrée seule — pont diviseur externe R5 = 562 kΩ / R6 = 120 kΩ sur le schéma, **rapport réel mesuré ≈ 11,4** (voir *Lecture de la tension batterie*) |
| GPS RX (GPS → ESP32) | 34 | Serial1, entrée seule |
| GPS TX (ESP32 → GPS) | 12 | Serial1 |
| LoRa SCK/MISO/MOSI/CS | 5/19/27/18 | SPI HSPI |
| LoRa DIO0 | 26 | Interruption fin RX/TX (lecture par scrutation — pas indispensable) |

---

## Architecture logicielle

Boucle d'événements sur un seul cœur (pas de RTOS), programmation objet en couches. Tout le code source est dans `main/src/`.

```
main.ino
  └── DroneApp          (chef d'orchestre — ordonnanceur logiciel)
        ├── DRIVERS
        │     ├── AxpPower        — init AXP192 : active les alimentations GPS/LoRa/3,3 V, puis Wire.end()
        │     ├── RcReceiver      — 5 voies PWM sur interruption, portMUX sûr en ISR, délai de perte 100 ms
        │     ├── McpwmActuators  — sorties MCPWM (voile, rotor, ESC1, ESC2), limitation de vitesse de variation
        │     ├── GpsUart         — Serial1, analyseur NMEA TinyGPSPlus, vidé à chaque loop()
        │     ├── LoRaRadio       — driver SPI SX1276, 433 MHz, émission bloquante, réception par scrutation
        │     └── BatteryAdc      — GPIO36, atténuation 2,5 dB, 16 mesures (moyenne sans extrêmes), gain 2,0047, filtre passe-bas α = 0,1
        ├── COMM
        │     └── LoRaComm        — trame d'état JSON émise à 1 Hz + traitement des commandes
        ├── CONTROL
        │     ├── ModeManager     — impulsion CH5 → mode de contrôle (ControlMode)
        │     └── ManualController— RC → commande des actionneurs : voile binaire, treuil en direct,
        │                           armement ESC (2 s à ≤ 1050 µs), poussée différentielle
        └── NAVIGATION
              ├── Navigator       — distance et cap par la formule de haversine (sans état)
              ├── MissionPlan     — structure de données : Waypoint[16], nombre, MissionMode
              └── MissionManager  — machine à états : Idle → Running → Returning → Complete
```

### Cadence des tâches

| Tâche | Période | Remarques |
|---|---|---|
| Lecture GPS | À chaque boucle | `gps_.update()` — ne doit pas être ralentie |
| Réception LoRa | À chaque boucle | `lora_.update()` — `parsePacket()` non bloquant |
| Boucle de contrôle | 20 ms | lecture RC → décodage du mode → commande des actionneurs |
| Mesure batterie | 250 ms | |
| Émission de la trame d'état LoRa | 1000 ms | Bloque la boucle environ 450 ms pendant l'émission en SF7/BW125 |
| Affichage série de débogage | 200 ms | 5 Hz — lisible sur le moniteur série |

---

## Modes de contrôle (CH5)

| Impulsion CH5 | Mode | Comportement |
|---|---|---|
| < 1000 µs | **Automatique** | Navigation par waypoints GPS — MissionManager actif |
| 1400–1600 µs | **ManualServo** | CH2 → bascule de voile (±10°), CH4 → treuil du rotor en direct |
| > 1800 µs | **ManualProp** | CH3 → gaz, CH4 → direction par ESC différentiels |
| 0 (signal perdu) | **Sécurité** | Tous les actionneurs au neutre |

### Plages de commande des actionneurs

| Actionneur | Arrêt / neutre | Plage | Remarques |
|---|---|---|---|
| Servo de voile | 1520 µs | 1465 / 1575 µs | Binaire uniquement — pas de position intermédiaire |
| Treuil du rotor | 1500 µs | 1000–2000 µs | L'écart à 1500 fixe la vitesse et le sens |
| ESC 1 et 2 | 1000 µs | 1000–2000 µs | Armement obligatoire ; variation limitée à 30 µs par cycle |

### Séquence d'armement des ESC (mode ManualProp)

Maintenir CH3 (gaz) à ≤ 1050 µs pendant 2 secondes de suite. Le moniteur série affiche `[hold throttle low to ARM]` pendant le compte à rebours. L'armement est annulé à chaque changement de mode : il faut réarmer à chaque retour en ManualProp.

---

## Système de mission

Les missions sont chargées pendant le fonctionnement par commande LoRa. Rien n'est écrit en dur.

```
loadMission(plan)  →  start()  →  Running
                                     │
                    Circuit : boucle sans fin ◄──────┐
                    Linéaire : waypoint suivant ─(fin)┘
                                     │ dernier waypoint atteint (Linéaire)
                                     ▼
                                 Returning  ←── emergencyReturn() depuis n'importe quel état
                                     │ arrivé au point de départ
                                     ▼
                                  Complete
```

- **MissionPlan** : jusqu'à 16 structures `Waypoint` `{lat, lon, radiusM}` + `MissionMode`
- **Point de départ (home)** : défini séparément par `setHome(lat, lon)` via LoRa — conservé quand on recharge une mission
- **Détection d'arrivée** : `Navigator::distanceM() ≤ waypoint.radiusM` (10 m par défaut ; 15 m pour le point de départ)
- **Retour d'urgence** : `emergencyReturn()` par commande LoRa — saute les waypoints restants et rentre directement au point de départ

---

## Communication LoRa

Le drone émet une trame d'état JSON toutes les secondes et écoute les commandes en permanence.  
Une seconde T-Beam avec `transceiver/transceiver.ino` sert de station sol et fait le lien entre le port USB et le LoRa.

**Réglages radio :** 433 MHz, facteur d'étalement par défaut (SF7), bande passante 125 kHz, taux de codage 4/5.

### Trame d'état (drone → sol, 1 Hz)

```json
{
  "origin": "boat",
  "type": "info",
  "message": {
    "mode": "standby | route-ready | navigate",
    "location": [48.380000, -4.490000],
    "servos": { "sail": 0, "rudder": 0 },
    "control_mode": "radio | autonomous",
    "heading": 213.5,
    "wind": 0,
    "bat": 12.54,
    "waypoints": { "total": 5, "current": 2 }
  }
}
```

Valeurs de `mode` : Sécurité/Manuel → `"standby"` | Auto + Idle/Complete → `"route-ready"` | Auto + Running/Returning → `"navigate"`.

### Commandes (sol → drone)

| Commande JSON | Effet |
|---|---|
| `{"origin":"server","type":"command","message":{"navigate":true}}` | Démarrer la mission |
| `{"origin":"server","type":"command","message":{"stop":true}}` | Arrêter la mission |
| `{"origin":"server","type":"command","message":{"restart":true}}` | Redémarrer le drone |
| `{"origin":"server","type":"command","message":{"home":{"lat":48.38,"lon":-4.49}}}` | Définir le point de départ |
| `{"origin":"server","type":"command","message":{"wind-command":{"value":225}}}` | Imposer la direction du vent (phase 5) |
| `{"origin":"server","type":"command","message":{"wind-observation":true}}` | Lancer l'observation du vent (phase 5) |
| `{"origin":"server","type":"command","message":{"waypoints":{"number":2,"points":"48.38,-4.49,48.39,-4.50"}}}` | Charger des waypoints |

### Station sol (transceiver)

Flasher `transceiver/transceiver.ino` sur une seconde T-Beam. La brancher au PC en USB à 115200 bauds.  
Taper les commandes courtes dans n'importe quel moniteur série — le transceiver les met au bon format JSON et les envoie en LoRa :

```
navigate                      → démarrer la mission
stop                          → arrêter la mission
restart                       → redémarrer le drone
wind-obs                      → lancer l'observation du vent
wind 225                      → imposer un vent de 225°
home 48.380000,-4.490000      → définir le point de départ
wpt 48.380,-4.490,48.381,-4.491   → charger 2 waypoints (mode Linéaire)
{...JSON brut...}             → envoyé tel quel (pour les scripts)
```

Les trames d'état reçues s'affichent ainsi :
```
[RX rssi=-52] {"origin":"boat","type":"info","message":{...}}
```

---

## Affichage sur le moniteur série

À 115200 bauds, 5 Hz :

```
[SAIL    ] CH2=1500 CH3=1500 CH4=1500 CH5=1490 CH6=   0 | sail=1520 rotor=1500 esc1=1000 esc2=1000 | bat=12.54V
[GPS ] lat= 48.380123 lon=  -4.491234 spd=  0.0km/h hdg=  0.0° sat=8 hdop=1.2 age=200ms
[LORA] tx=42  rxRssi=-52
```

En mode Automatique, une quatrième ligne s'ajoute :
```
[MISN ] RUNNING  LINEAR  wp=2/5 target=(48.381000,-4.492000 r=10m) dist=47m brg=213°
```

Quand le GPS n'a pas de position :
```
[GPS ] NO FIX  visible=9  chars=35280  badCRC=0
       last: $GPGSV,3,1,09,02,45,185,40,...
```

Quand le LoRa reçoit une commande, elle s'affiche tout de suite :
```
[LORA] RX rssi=-52  {"origin":"server","type":"command","message":{"navigate":true}}
[LORA] CMD: navigate → startMission
```

---

## Compilation

Nécessite le **cœur ESP32 pour Arduino** (esp32:esp32 3.x) et ces bibliothèques :

- `AXP202X_Library` 1.1.2
- `TinyGPSPlus` 1.0.3
- `LoRa` 0.8.0

### En ligne de commande (arduino-cli)

```bash
# Firmware du drone
~/bin/arduino-cli compile --fqbn esp32:esp32:t-beam \
  /chemin/vers/PER_MEA_LYINCROYAP/main

# Station sol (transceiver)
~/bin/arduino-cli compile --fqbn esp32:esp32:t-beam \
  /chemin/vers/PER_MEA_LYINCROYAP/transceiver

# Flasher (adapter le port)
~/bin/arduino-cli upload --port /dev/ttyUSB0 --fqbn esp32:esp32:t-beam \
  /chemin/vers/PER_MEA_LYINCROYAP/main
```

Dernière compilation réussie : **359 Ko de flash (27 %), 25 Ko de RAM (7 %)** — firmware du drone.  
Transceiver : **302 Ko de flash (23 %), 21 Ko de RAM (6 %)**.

### Arduino IDE

Ouvrir `main/main.ino` (drone) ou `transceiver/transceiver.ino` (station sol) dans Arduino IDE 2.x, choisir la carte **T-Beam** et le port, puis Téléverser.

### Lire le port série (Linux, sans IDE)

```bash
python3 -m venv /tmp/venv && /tmp/venv/bin/pip install pyserial -q
/tmp/venv/bin/python3 -c "
import serial, time, sys
s = serial.Serial()
s.port='/dev/ttyUSB0'; s.baudrate=115200; s.timeout=0.5
s.dsrdtr=False; s.rtscts=False; s.open()
s.dtr=False; s.rts=False
while True:
    line = s.readline()
    if line: print(line.decode('utf-8','replace').rstrip(), flush=True)
"
```

> **Remarque :** ouvrir le port avec DTR/RTS actifs bloque l'ESP32 en reset. Utiliser `dsrdtr=False` puis désactiver `dtr`/`rts` après l'ouverture, comme ci-dessus.

---

## Tests unitaires sur PC

Les tests de la logique tournent sur l'ordinateur (pas besoin de la carte) :

```bash
cd test
mkdir -p build && cd build
cmake .. && make
./test_runner
```

Ils couvrent ModeManager et ManualController : **106 tests, tous réussis**.

---

## Avancement

| Phase | Contenu | État |
|---|---|---|
| 1 — Radiocommande manuelle | AXP192, 5 voies RC sur interruption, actionneurs MCPWM, changement de mode, armement des ESC | ✅ Terminé — 106 tests réussis |
| 2 — GPS | Driver GpsUart (TinyGPSPlus), position affichée sur le port série | ✅ Terminé — testé sur la carte |
| 2b — Navigation | Navigator (haversine), MissionPlan, machine à états MissionManager | ✅ Terminé |
| 3 — LoRa | Trame d'état JSON à 1 Hz + réception des commandes + programme du transceiver | ✅ Terminé — testé sur la carte |
| 4 — Capteurs | Bus I2C des capteurs (broches à définir — pas GPIO21/22), collecte des mesures | 🔲 Pas commencé |
| 5 — Estimation du vent | Direction du vent estimée à partir de la trace GPS, méthode des 2 amures | 🔲 Pas commencé |
| 6 — Navigation à la voile autonome | SailAutoMode, PropulsionAutoMode, WinchTracker | 🔲 Pas commencé |
| 7 — Mission complète | Waypoints chargés par LoRa, enregistrement dans la SPIFFS, essai complet sur l'eau | 🔲 Pas commencé |

---

## Lecture de la tension batterie (batterie principale 2S)

Mis à jour après la correction d'octobre–novembre 2026. Explication complète : `02.Electronique/rapport_lecture_batterie_adc.pdf` sur le Drive.

| Élément | Valeur |
|---|---|
| Broche | GPIO36 (ADC1_CH0) |
| Pont diviseur | 562 kΩ / 120 kΩ sur le schéma (rapport 5,68), mais le **rapport réel mesuré sur la carte est ≈ 11,4** (R6 n'est probablement pas une 120 kΩ) |
| Atténuation de l'ADC | **2,5 dB** (avant : 11 dB, qui lisait 733 à 785 mV au lieu de 0,65 V et dérivait) |
| Plage utilisable en 2,5 dB | environ 100 à 1250 mV sur la broche, soit **jusqu'à environ 13 V de batterie** avec le pont réel. Au-delà, la lecture sature (le journal affiche `WARN: pin > 1250mV`) |
| Filtrage | 16 mesures par lecture, moyenne sans les extrêmes, puis filtre passe-bas α = 0,1 (≈ 2,5 s) |
| Calibration | `Calibration::BAT_CAL_GAIN = 2.0047`, décalage 0 (`main/src/config/Calibration.h`) |
| Résultat au banc | Batterie à 7,46 V (multimètre) → broche ≈ 0,65 V ± 4 mV → environ 7,2 à 7,4 V affichés dans `bat` |

**Refaire la calibration** (par exemple après un changement de résistance ou de carte) : mesurer la batterie au multimètre, lire `raw=` dans le message `[BAT]` du port série (toutes les 5 s environ), puis régler
`GAIN_nouveau = GAIN_ancien × (V_multimètre / V_raw)`.

**Ne pas brancher la batterie de propulsion 4S (16,8 V pleine) sur ce pont :** la broche verrait environ 1,47 V, au-dessus de la plage du 2,5 dB. Pour mesurer une 4S, passer en 6 dB (≈ 150 à 1750 mV) ou en 11 dB, puis refaire la calibration. La 4S n'alimente que les ESC et le moteur ; seule la masse est commune avec la batterie principale.

---

## Problèmes matériels connus

| Problème | Conséquence | Solution |
|---|---|---|
| GPIO23 partagée entre le RST du LoRa et la voie RC CH6 | CH6 et le reset matériel du LoRa ne peuvent pas être actifs ensemble | Résolu : le driver LoRa n'utilise pas le RST (passe -1) — le SX1276 démarre bien sans |
| Le GPS a besoin de la batterie LiPo pour démarrer à chaud | Sans batterie, démarrage à froid à chaque mise sous tension (environ 2 min pour avoir la position en extérieur) | Installer la LiPo avant les essais |
| Le nombre de cellules des ESC se règle avec la carte EPRG-3 | Mauvaise coupure basse tension si non programmé | Programmer avant tout essai d'ESC sous tension |
| GPIO35 inutilisable pour un ADC externe | La T-Beam a un pont interne 10 kΩ + 10 kΩ soudé sur GPIO35 — il écrase et vide tout signal externe | L'ADC batterie utilise GPIO36 avec un pont externe |
| Lecture batterie fausse en 11 dB | La broche lisait 733 à 785 mV au lieu de 0,65 V et dérivait d'une session à l'autre | Corrigé (octobre–novembre 2026) : ADC en 2,5 dB + calibration au banc, voir *Lecture de la tension batterie* |
| GPIO32/33 partagées entre les sorties ESC et DIO1/DIO2 du LoRa | Conflit possible si la bibliothèque LoRa utilise les interruptions DIO1/2 | Pas de problème : la bibliothèque LoRa n'utilise que DIO0 (GPIO26) ; DIO1/2 inutilisées |
| L'émission LoRa bloque la boucle environ 450 ms | Le GPS pourrait perdre des caractères ; la boucle de contrôle s'arrête pendant l'émission | Le tampon du GPS suffit ; acceptable pour la phase 3. Passer à une émission non bloquante avant la phase 6 |

---

## Organisation du dépôt

```
PER_MEA_LYINCROYAP/
├── README.md                  — ce fichier
├── AI_CONTEXT.md              — référence technique détaillée (matériel, historique des bugs)
├── main/
│   ├── main.ino               — point d'entrée
│   └── src/
│       ├── app/               — chef d'orchestre DroneApp
│       ├── comm/              — couche protocole LoRaComm
│       ├── config/            — BoardConfig.h, Calibration.h (brochage, plages en µs)
│       ├── control/           — ModeManager, ManualController
│       ├── core/              — Types.h (énumérations et structures communes)
│       ├── drivers/           — AxpPower, RcReceiver, McpwmActuators, GpsUart, LoRaRadio, BatteryAdc
│       └── navigation/        — Navigator, MissionPlan, MissionManager
├── transceiver/
│   └── transceiver.ino        — programme de la station sol (seconde T-Beam, pont USB ↔ LoRa)
└── test/
    ├── CMakeLists.txt
    ├── stubs/Arduino.h        — simulation minimale d'Arduino pour compiler sur PC
    └── test_runner.cpp        — 106 tests
```
