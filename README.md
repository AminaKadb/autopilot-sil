# Autopilot SIL — Plateforme de Validation d'Autopilote pour Drone Autonome

Plateforme **Software-In-the-Loop (SIL)** de validation d'algorithmes de guidage, navigation et contrôle (GNC) pour drone à voilure fixe, développée en C++17.

> Projet personnel de démonstration technique — architecture inspirée des systèmes aéronautiques embarqués.

---
## Interface GCS — temps réel

![Autopilot SIL GCS](docs/images/gcs_demo.png)
---

## Architecture

```
autopilot-sil/
├── src/
│   ├── physics/        Modèle dynamique 2D, intégrateur Euler/RK4
│   ├── sensors/        GPS, IMU, Altimètre simulés avec bruit et pannes
│   ├── estimation/     Filtre complémentaire + EKF 6 états
│   ├── control/        PID cascade (OuterLoop altitude + InnerLoop attitude)
│   ├── guidance/       Pure Pursuit, L1 Guidance, WaypointManager
│   ├── core/           Protocole SilFrame (en cours)
│   ├── mission/        FaultInjector, MissionExecutor (en cours)
│   ├── network/        UDP inter-processus (en cours)
│   └── utils/          Logger CSV, MathUtils (en cours)
├── docs/
│   ├── architecture.md
│   └── equations.md
└── config/
    ├── aircraft.json
    ├── sensors.json
    ├── mission.json
    └── environment.json
```

---

## Modules implémentés et validés

### Physique (`src/physics/`)

Modèle dynamique 2D d'un drone à voilure fixe :

- **États** : `[x, y, vx, vy, pitch, omega]`
- **Commandes** : `[thrust (N), elevator (rad)]`
- **Forces** : gravité, traînée (Cd), portance (Cl·sin(pitch)), poussée
- **Intégrateur** : Euler explicite V1, interface `IIntegrator` pour passage futur à RK4 sans modifier le reste du code
- **ActuatorModel** : saturation + lag premier ordre (τ = 50 ms moteur)
- **EnvironmentModel** : vent constant + rafales sinusoïdales + turbulences gaussiennes

```bash
# Validation physique autonome
g++ -std=c++17 -Wall -O2 -I src/physics \
    src/physics/physics_test_main.cpp src/physics/DynamicsModel.cpp \
    -o physics_test.exe
.\physics_test.exe
```

### Capteurs (`src/sensors/`)

Trois capteurs simulés, tous implémentant `ISensor` :

| Capteur    | Fréquence | Modèle de bruit              |
|------------|-----------|------------------------------|
| GPS        | 10 Hz     | Gaussien σ=2m (x), σ=1.5m (y) |
| IMU        | 100 Hz    | Gaussien + biais dérivant    |
| Altimètre  | 50 Hz     | Gaussien σ=0.3m + latence 60ms |

**4 modes de panne** activables via `injectFault()` : `SIGNAL_LOSS`, `FREEZE`, `NOISE_SPIKE`, `BIAS_DRIFT`.

**Principe fondamental SIL** : l'autopilote n'accède jamais aux états réels de `DynamicsModel` — uniquement aux mesures bruitées des capteurs.

```bash
g++ -std=c++17 -Wall -O2 -I src/physics -I src/sensors \
    src/sensors/sensors_test_main.cpp src/physics/DynamicsModel.cpp \
    -o sensors_test.exe
```

### Estimation d'état (`src/estimation/`)

Deux filtres implémentant `IEstimator`, interchangeables sans modifier l'autopilote :

**Filtre complémentaire** :
- Propagation haute fréquence (IMU 100 Hz) + correction basse fréquence (GPS 10 Hz, altimètre 50 Hz)
- Erreur altitude moyenne : ~0.40 m en phase nominale

**EKF — Filtre de Kalman Étendu** (6 états) :
- Vecteur d'état : `[x, y, vx, vy, pitch, bias_ax]`
- Estime le biais accéléromètre en temps réel
- Erreur altitude moyenne : ~0.17 m en phase nominale (2.4× plus précis que CF)
- Robuste à la perte GPS : continue de propager via IMU + covariance

```bash
g++ -std=c++17 -Wall -O2 -I src/physics -I src/sensors -I src/estimation \
    src/estimation/estimation_test_main.cpp src/physics/DynamicsModel.cpp \
    -o estimation_test.exe
```

### Contrôle PID cascade (`src/control/`)

Architecture deux boucles :

```
Consigne altitude
      ↓
[OuterLoop PID]  →  pitch désiré
      ↓
[InnerLoop PID]  →  thrust (N) + elevator (rad)
      ↓
[ActuatorModel]  →  commandes filtrées → DynamicsModel
```

- `PIDController` : Kp/Ki/Kd + anti-windup + saturation, brique réutilisable
- `OuterLoop` : altitude → pitch désiré (Kp=0.003, Ki=0.0005, Kd=0.002)
- `InnerLoop` : pitch → elevator (limité à ±0.025 rad pour stabilité) + thrust feedforward avec régulation vitesse

**Note physique** : à haute vitesse (vx > 20 m/s), la portance (∝ V²) domine — un contrôleur **TECS** (Total Energy Control System) serait nécessaire pour découpler altitude et vitesse. C'est l'évolution naturelle identifiée pour la V2.

```bash
g++ -std=c++17 -Wall -O2 \
    -I src/physics -I src/sensors -I src/estimation -I src/control \
    "src/control/Control test main.cpp" src/physics/DynamicsModel.cpp \
    -o control_test.exe
```

### Guidage (`src/guidance/`)

Deux lois de guidage implémentant `IGuidanceLaw` :

**Pure Pursuit** :
- Géométrique, sans état interne
- Visée à `lookahead_dist = 18 m` devant le drone
- Modulation de vitesse en approche des waypoints

**L1 Guidance** (Park, Deyst, How — 2004) :
- Point de visée calculé sur le segment de trajectoire courant
- Correction cross-track error proportionnelle à `L1_distance`
- Meilleure convergence latérale que Pure Pursuit

**WaypointManager** : parser JSON minimal sans dépendance externe, compatible Windows/Linux.

```bash
g++ -std=c++17 -Wall -O2 \
    -I src/physics -I src/sensors -I src/estimation \
    -I src/control -I src/guidance \
    "src/guidance/guidance test main.cpp" src/physics/DynamicsModel.cpp \
    -o guidance_test.exe
```

---

## Compilation (Windows — MinGW g++ 13.2)

Prérequis : g++ ≥ 13 (MinGW-w64), aucune dépendance externe.

```bash
# Depuis la racine autopilot-sil/

# 1. Physique seule
g++ -std=c++17 -Wall -O2 -I src/physics \
    src/physics/physics_test_main.cpp src/physics/DynamicsModel.cpp \
    -o physics_test.exe && .\physics_test.exe

# 2. Capteurs
g++ -std=c++17 -Wall -O2 -I src/physics -I src/sensors \
    src/sensors/sensors_test_main.cpp src/physics/DynamicsModel.cpp \
    -o sensors_test.exe && .\sensors_test.exe

# 3. Estimation
g++ -std=c++17 -Wall -O2 -I src/physics -I src/sensors -I src/estimation \
    src/estimation/estimation_test_main.cpp src/physics/DynamicsModel.cpp \
    -o estimation_test.exe && .\estimation_test.exe

# 4. Contrôle PID
g++ -std=c++17 -Wall -O2 \
    -I src/physics -I src/sensors -I src/estimation -I src/control \
    "src/control/Control test main.cpp" src/physics/DynamicsModel.cpp \
    -o control_test.exe && .\control_test.exe

# 5. Guidage
g++ -std=c++17 -Wall -O2 \
    -I src/physics -I src/sensors -I src/estimation \
    -I src/control -I src/guidance \
    "src/guidance/guidance test main.cpp" src/physics/DynamicsModel.cpp \
    -o guidance_test.exe && .\guidance_test.exe
```

---

## Résultats de validation

| Module       | Métrique                     | Résultat       |
|--------------|------------------------------|----------------|
| Physique     | Décollage voilure fixe       | ✓ y_max = 78m  |
| GPS          | Erreur position moyenne      | 1.60 m (σ=2m)  |
| IMU          | Biais estimé (EKF)           | < 0.01 m/s²    |
| Altimètre    | Erreur altitude moyenne      | 0.29 m (σ=0.3m)|
| EKF          | Erreur altitude (nominale)   | 0.17 m         |
| CF           | Erreur altitude (nominale)   | 0.40 m         |
| EKF vs CF    | Gain de précision altitude   | ×2.4           |
| EKF GPS loss | Tenue sans GPS               | ✓ (altimètre)  |

---

## Choix techniques justifiés

| Choix | Justification |
|-------|--------------|
| Euler explicite V1 | Simple, debuggable à 100 Hz. Interface `IIntegrator` permet RK4 sans toucher `DynamicsModel` |
| Sans CRC16 | SIL localhost — pas de corruption réseau. `sequence_id` suffit pour détecter les pertes |
| `ISensor` abstrait | Injection de pannes polymorphe, mock trivial pour tests unitaires |
| `IEstimator` abstrait | CF ↔ EKF sans modifier l'autopilote ni les tests |
| `IGuidanceLaw` abstrait | Pure Pursuit ↔ L1 en changeant une ligne dans `main()` |
| Headers-only sensors/estimation/control/guidance | Portabilité maximale, pas de `CMakeLists.txt` requis pour les tests |

---

## Roadmap V2

- [ ] `core/SilFrame` — protocole binaire UDP inter-processus
- [ ] `network/UdpSocket` — architecture distribuée 3 processus
- [ ] `utils/Logger` — CSV timestampé CLOCK_MONOTONIC
- [ ] `mission/FaultInjector` — pannes configurables JSON
- [ ] TECS (Total Energy Control System) — découplage altitude/vitesse
- [ ] RK4Integrator — précision accrue (remplace Euler sans refactoring)
- [ ] `visualization/` — Qt6 trajectoire temps réel

---

## Auteur

Amina Kaddouri — Ingénieure Logiciel Embarqué  
Master Microsystèmes & Capteurs Connectés — Université Gustave Eiffel  
Apprentissage Bertrandt Group (ADAS, HIL/SIL, C++17, Linux)