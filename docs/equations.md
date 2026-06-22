# Equations mathematiques — Autopilot SIL

## 1. Modele dynamique 2D (DynamicsModel)

### Repere et etats

```
Repere inertiel :
  x  →  position horizontale (m)
  y  ↑  altitude (m, positif vers le haut)

Etat : S = [x, y, vx, vy, pitch, omega]
  x     : position horizontale (m)
  y     : altitude (m)
  vx    : vitesse horizontale (m/s)
  vy    : vitesse verticale (m/s)
  pitch : angle de tangage (rad, positif nose-up)
  omega : vitesse angulaire de tangage (rad/s)

Commandes : u = [thrust, elevator]
  thrust   : poussee moteur (N),  [0, 28] N
  elevator : gouverne de profondeur (rad), [-0.35, +0.35] rad
```

### Vitesse relative au vent

```
vx_rel = vx - wind_vx
vy_rel = vy - wind_vy
V      = sqrt(vx_rel^2 + vy_rel^2)   (vitesse aerodynamique)
q_dyn  = 0.5 * rho * V^2             (pression dynamique, Pa)
```

### Forces aérodynamiques

**Trainee (drag)** — opposee a la vitesse relative :
```
Fd   = q_dyn * S * Cd
Fdx  = -Fd * vx_rel / V
Fdy  = -Fd * vy_rel / V
```

**Portance (lift)** — perpendiculaire a la vitesse relative :
```
Cl   = cl_alpha * sin(pitch)          (modele lineaire, borne par sin)
Fl   = q_dyn * S * Cl
Flx  = -Fl * vy_rel / V              (perpendiculaire a V)
Fly  =  Fl * vx_rel / V
```

**Poussee** — dans la direction du pitch :
```
Ftx  = thrust * cos(pitch)
Fty  = thrust * sin(pitch)
```

### Equations du mouvement (Newton)

```
ax   = (Ftx + Fdx + Flx) / m
ay   = (Fty + Fdy + Fly - m*g) / m

dx/dt    = vx
dy/dt    = vy
dvx/dt   = ax
dvy/dt   = ay
dpitch/dt= omega
domega/dt= (cm_elevator * elevator * q_dyn * S - 0.5*omega) / I
```

**Amortissement gyroscopique** : `-0.5 * omega` modele la stabilite naturelle en tangage.

### Parametres aéronef (aircraft.json)

| Parametre    | Valeur  | Unite  | Description                    |
|--------------|---------|--------|-------------------------------|
| m            | 2.0     | kg     | Masse                         |
| I            | 0.05    | kg·m²  | Inertie tangage               |
| S            | 0.25    | m²     | Surface alaire                |
| Cd           | 0.04    | —      | Coefficient de trainee        |
| cl_alpha     | 3.5     | 1/rad  | Pente de portance             |
| cm_elevator  | 1.2     | 1/rad  | Efficacite gouverne (>0=nose-up) |
| g            | 9.81    | m/s²   | Gravite                       |
| rho          | 1.225   | kg/m³  | Densite air (ISA sea-level)   |

### Condition de décollage

Pour quitter le sol, la force verticale totale doit depasser le poids :
```
Fty + Fly > m*g
thrust*sin(pitch) + cl_alpha*sin(pitch)*q_dyn*S > m*g

A V=13 m/s, pitch=15 deg :
  Fly = 3.5*sin(15°)*0.5*1.225*169*0.25 = 23.4 N
  Fty = 28*sin(15°)                      =  7.2 N
  Total = 30.6 N > 19.62 N = m*g  → decollage ✓
```

---

## 2. Modele d'actionneur (ActuatorModel)

**Saturation** :
```
u_sat = clamp(u_cmd, u_min, u_max)
```

**Lag premier ordre** (filtre passe-bas discret) :
```
y(t+dt) = y(t) + (u_sat - y(t)) * dt / tau

tau_thrust   = 0.05 s   (constante de temps moteur)
tau_elevator = 0.02 s   (constante de temps servo)
```

---

## 3. Modele environnement (EnvironmentModel)

**Vent constant** :
```
Vw = [wind_vx, wind_vy]
```

**Rafales (enveloppe sinusoidale periodique)** :
```
phase = mod(t, T_gust)
si phase < T_duration :
  gust_vx = A_gust * sin(pi * phase / T_duration)
sinon :
  gust_vx = 0
```

**Turbulences (bruit gaussien blanc)** :
```
turb_vx ~ N(0, sigma_turb)    a chaque pas de temps
```

---

## 4. Filtre complémentaire

```
// Propagation (100 Hz)
vx(t+dt) = vx(t) + ax_imu * dt
vy(t+dt) = vy(t) + (ay_imu - g) * dt
x(t+dt)  = x(t)  + vx * dt
y(t+dt)  = y(t)  + vy * dt
pitch(t+dt) = pitch(t) + omega_imu * dt

// Correction GPS (10 Hz, quand disponible)
x = x + alpha_pos * (x_gps - x)     alpha_pos = 0.02
y = y + alpha_pos * (y_gps - y)

vx_gps = (x_gps - x_prev_gps) / dt_since_gps
vx = vx + alpha_vel * (vx_gps - vx)  alpha_vel = 0.02

// Correction altimetre (50 Hz)
y = y + alpha_alt * (alt_meas - y)   alpha_alt = 0.05
```

---

## 5. EKF — Filtre de Kalman Étendu

### Vecteur d'etat

```
X = [x, y, vx, vy, pitch, bias_ax]   (dim 6)
```

### Equation de propagation non-lineaire

```
f(X, u) :
  x_dot     = vx
  y_dot     = vy
  vx_dot    = (ax_imu - bias_ax) * cos(pitch)
  vy_dot    = ay_imu - g
  pitch_dot = omega_imu
  bias_dot  = 0
```

### Jacobien F = df/dX

```
F = I_6 + (df/dX) * dt

Elements non-nuls supplementaires :
  F[0,2] = dt                              (dx/dvx)
  F[1,3] = dt                              (dy/dvy)
  F[2,4] = -(ax-bias)*sin(pitch)*dt        (dvx/dpitch)
  F[2,5] = -cos(pitch)*dt                  (dvx/dbias)
```

### Matrice de bruit de processus Q

```
Q = diag(q_pos, q_pos, q_vel, q_vel, q_pitch, q_bias) * dt

q_pos   = 0.01  (m²/s)
q_vel   = 0.10  ((m/s)²/s)
q_pitch = 0.01  (rad²/s)
q_bias  = 0.001 ((m/s²)²/s)
```

### Etape de prediction

```
X_pred = X + f(X, u) * dt         (integration Euler)
P_pred = F * P * F^T + Q
```

### Mise a jour GPS (z = [x_gps, y_gps])

```
H_gps = [1 0 0 0 0 0]   (2x6)
        [0 1 0 0 0 0]

S = H_gps * P * H_gps^T + R_gps

R_gps = diag(r_gps_x, r_gps_y)
  r_gps_x = sigma_x^2 = 4.0   m²
  r_gps_y = sigma_y^2 = 2.25  m²

K = P * H_gps^T * S^-1           (gain de Kalman, 6x2)

X = X + K * (z_gps - H_gps * X)
P = (I - K * H_gps) * P
```

**Inversion 2x2 analytique** (pas de librairie matricielle) :
```
S = [S00  S01]    S^-1 = 1/det * [ S11  -S01]
    [S10  S11]                   [-S10   S00]

det = S00*S11 - S01*S10
```

### Mise a jour altimetre (z = alt_meas)

```
H_alt = [0 1 0 0 0 0]   (1x6)

S = P[1,1] + r_alt       r_alt = 0.09 m²

K = P[:,1] / S           (6x1)

X = X + K * (z_alt - X[1])
P = P - K * P[1,:]
```

### Matrice de covariance initiale P_0

```
P_0 = diag(10.0, 5.0, 2.0, 2.0, 0.1, 0.5)

P_0[0,0] = 10.0   (incertitude initiale x)
P_0[1,1] =  5.0   (incertitude initiale y)
P_0[2,2] =  2.0   (incertitude initiale vx)
P_0[3,3] =  2.0   (incertitude initiale vy)
P_0[4,4] =  0.1   (incertitude initiale pitch)
P_0[5,5] =  0.5   (incertitude initiale bias_ax)
```

---

## 6. PID discretise (PIDController)

```
e(k)    = consigne - mesure

P(k)    = Kp * e(k)
I(k)    = I(k-1) + Ki * e(k) * dt
          avec I(k) = clamp(I(k), int_min, int_max)   (anti-windup)
D(k)    = Kd * (e(k) - e(k-1)) / dt

u(k)    = clamp(P(k) + I(k) + D(k), out_min, out_max)
```

**Anti-windup** : la saturation de l'integrale est independante de la saturation de la sortie. Cela evite que l'integrale accumule sans limite quand l'actionneur est sature.

---

## 7. Pure Pursuit

```
WP_current = waypoints[i]
dist = sqrt((x_wp - x)^2 + (y_wp - y)^2)

// Modulation de vitesse
si dist < approach_dist :
  t = dist / approach_dist   (0..1)
  vx_cmd = vx_approach + t * (vx_cruise - vx_approach)
sinon :
  vx_cmd = vx_cruise

altitude_setpoint = WP_current.y
```

---

## 8. L1 Guidance (Park, Deyst, How — 2004)

```
// Segment de reference [A -> B]
A = WP_{i-1},  B = WP_i

// Direction unitaire du segment
u_seg = (B - A) / |B - A|

// Projection du drone sur le segment
t_proj = (P_drone - A) . u_seg
P_proj = A + t_proj * u_seg

// Point L1
P_L1 = P_proj + L1_distance * u_seg
P_L1 = clamp(P_L1, A, B)   si depasse B

// Cross-track error (erreur laterale)
CTE = (P_drone - A) x u_seg / |u_seg|   (produit vectoriel signe)

// Consigne altitude
altitude_setpoint = B.y - gain_cte * CTE
  avec gain_cte = 2 * CTE / L1_distance   (proportionnel a l'angle)
```

---

## Constante pi — portabilite Windows/Linux

```cpp
// IIntegrator.hpp — defini une seule fois, inclus par toute la chaine
#ifndef SIL_PI
#  ifdef M_PI
#    define SIL_PI M_PI        // Linux/GCC
#  else
#    define SIL_PI 3.14159265358979323846  // MSVC sans _USE_MATH_DEFINES
#  endif
#endif
```