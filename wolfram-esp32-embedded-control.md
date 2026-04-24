# Wolfram → ESP32: Embedded Control (No Runtime Dependency)

Design in Wolfram, generate C, flash to ESP32. Zero connection at runtime.

---

# Part 1: 2-DOF Robot Arm

## Step 1 — Define Kinematics in Wolfram

```mathematica
(* Link lengths in metres *)
L1 = 0.3;
L2 = 0.25;

(* Forward kinematics: joint angles -> end effector XY *)
fk[t1_, t2_] := {
  L1 Cos[t1] + L2 Cos[t1 + t2],
  L1 Sin[t1] + L2 Sin[t1 + t2]
};

(* Jacobian: how end effector velocity relates to joint velocities *)
J[t1_, t2_] := D[fk[t1, t2], {{t1, t2}}] // Simplify;

(* Print symbolic Jacobian *)
J[t1, t2] // MatrixForm
```

## Step 2 — Inverse Kinematics (Analytical)

```mathematica
(* Solve IK analytically for target (px, py) *)
ikSol = Solve[
  fk[t1, t2] == {px, py},
  {t1, t2}
] // FullSimplify;

(* Two solutions (elbow up / elbow down) — pick elbow-up *)
ik[px_, py_] := {t1, t2} /. ikSol[[1]] /. {
  px -> px, py -> py
};

(* Test it *)
target = {0.4, 0.2};
angles = ik[target[[1]], target[[2]]];
Print["Joint angles (deg): ", angles * 180/Pi // N]

(* Verify: forward kinematics of result should equal target *)
Print["FK verify: ", fk[angles[[1]], angles[[2]]] // N]
```

## Step 3 — Simulate Trajectory

```mathematica
(* Circular end-effector path *)
path = Table[
  {0.35 + 0.05 Cos[theta], 0.15 + 0.05 Sin[theta]},
  {theta, 0, 2 Pi, Pi/20}
];

(* Compute joint angles along path *)
jointPath = ik[#[[1]], #[[2]]] & /@ path;

(* Plot *)
Graphics[{
  Red, Point /@ path,
  Blue, Line /@ Table[
    {fk[0, 0], fk[jointPath[[i,1]], 0], fk[jointPath[[i,1]], jointPath[[i,2]]]},
    {i, 1, Length[jointPath]}
  ]
}, Axes -> True, PlotLabel -> "Arm trajectory"]
```

## Step 4 — Generate C Header for ESP32

```mathematica
(* Extract IK formula coefficients *)
(* Analytical IK for 2-DOF: standard geometric solution *)

cHeader = "
#ifndef ROBOT_IK_H
#define ROBOT_IK_H

#include <math.h>

#define L1 0.300f
#define L2 0.250f

typedef struct { float t1; float t2; } JointAngles;

/* Inverse kinematics: target (px,py) -> joint angles in radians
   Returns elbow-up solution. Returns {0,0} if target unreachable. */
static inline JointAngles ik(float px, float py) {
    JointAngles result = {0.0f, 0.0f};
    float r2 = px*px + py*py;
    float cos_t2 = (r2 - L1*L1 - L2*L2) / (2.0f * L1 * L2);
    if (cos_t2 < -1.0f || cos_t2 > 1.0f) return result; /* unreachable */
    float t2 = acosf(cos_t2);                            /* elbow-up */
    float t1 = atan2f(py, px) - atan2f(L2*sinf(t2), L1 + L2*cos_t2);
    result.t1 = t1;
    result.t2 = t2;
    return result;
}

/* Forward kinematics: joint angles -> end effector XY */
static inline void fk(float t1, float t2, float *px, float *py) {
    *px = L1*cosf(t1) + L2*cosf(t1 + t2);
    *py = L1*sinf(t1) + L2*sinf(t1 + t2);
}

/* Jacobian transpose for velocity/force control
   Maps end-effector force (fx,fy) -> joint torques (tau1, tau2) */
static inline void jacobian_transpose(float t1, float t2,
                                       float fx, float fy,
                                       float *tau1, float *tau2) {
    float J11 = -L1*sinf(t1) - L2*sinf(t1+t2);
    float J12 =  L1*cosf(t1) + L2*cosf(t1+t2);
    float J21 = -L2*sinf(t1+t2);
    float J22 =  L2*cosf(t1+t2);
    *tau1 = J11*fx + J12*fy;
    *tau2 = J21*fx + J22*fy;
}

#endif /* ROBOT_IK_H */
";

Export["/home/sj/robot_ik.h", cHeader, "Text"];
Print["Exported robot_ik.h"]
```

## Step 5 — ESP32 Arduino Sketch

```cpp
#include <ESP32Servo.h>
#include "robot_ik.h"

Servo servo1, servo2;

void setup() {
    Serial.begin(115200);
    servo1.attach(18);
    servo2.attach(19);
}

// Move end effector to (px, py) in metres
void moveTo(float px, float py) {
    JointAngles a = ik(px, py);
    if (a.t1 == 0.0f && a.t2 == 0.0f) {
        Serial.println("Target unreachable");
        return;
    }
    // Convert radians to servo degrees (adjust for your mounting)
    int deg1 = 90 + (int)(a.t1 * 180.0f / M_PI);
    int deg2 = 90 + (int)(a.t2 * 180.0f / M_PI);
    deg1 = constrain(deg1, 0, 180);
    deg2 = constrain(deg2, 0, 180);
    servo1.write(deg1);
    servo2.write(deg2);
    Serial.printf("IK: (%.3f, %.3f) -> t1=%d deg, t2=%d deg\n", px, py, deg1, deg2);
}

void loop() {
    // Trace a small circle
    for (float theta = 0; theta < 2*PI; theta += PI/20) {
        float px = 0.35f + 0.05f * cos(theta);
        float py = 0.15f + 0.05f * sin(theta);
        moveTo(px, py);
        delay(80);
    }
}
```

---

# Part 2: Rocket Altitude + Attitude Control

## Step 1 — Rocket Dynamics Simulation

```mathematica
(* Parameters *)
m0    = 5.0;    (* initial mass kg *)
mdot  = 0.08;   (* fuel burn rate kg/s *)
thrust = 60.0;  (* Newtons *)
Cd    = 0.47;   (* drag coefficient *)
A     = 0.008;  (* cross section m^2 *)
rho   = 1.225;  (* air density kg/m^3 *)
g     = 9.81;

drag[v_] := 0.5 * rho * Cd * A * v^2 * Sign[v];
mass[t_] := Max[m0 - mdot*t, 1.5];  (* dry mass 1.5 kg *)

burnTime = (m0 - 1.5) / mdot;       (* when fuel runs out *)

eqns = {
  h'[t] == v[t],
  v'[t] == If[t < burnTime, thrust, 0] / mass[t] - g - drag[v[t]] / mass[t],
  h[0]  == 0,
  v[0]  == 0
};

sol = NDSolve[eqns, {h, v}, {t, 0, 15}, MaxSteps -> 10000];

(* Find apogee *)
apogee = NMaximize[h[t] /. sol, {t, 0, 15}];
Print["Apogee: ", apogee[[1]], " m at t = ", t /. apogee[[2]], " s"]

Plot[
  {h[t] /. sol, 10 * v[t] /. sol},
  {t, 0, 15},
  PlotLegends -> {"Altitude (m)", "Velocity x10 (m/s)"},
  PlotLabel -> "Rocket Flight Profile",
  AxesLabel -> {"Time (s)", ""}
]
```

## Step 2 — PID Altitude Controller (for powered ascent/descent)

```mathematica
(* Tune PID for altitude hold — e.g. throttleable motor *)
plant = TransferFunctionModel[1 / (s^2), s];  (* double integrator: F=ma -> h *)
controller = PIDTune[plant, "PID", TargetSystem -> "DiscreteTime",
                     SampleTime -> 0.02];  (* 50Hz control loop *)

gains = PIDGains[controller];
{Kp, Ki, Kd} = {gains["Kp"], gains["Ki"], gains["Kd"]} // N // Round[#, 0.0001]&;
Print["PID gains: Kp=", Kp, " Ki=", Ki, " Kd=", Kd]

(* Simulate closed-loop step response to 100m target *)
closedLoop = SystemsModelFeedbackConnect[controller, plant];
resp = OutputResponse[closedLoop, 100 * UnitStep[t], {t, 0, 10}];
Plot[resp, {t, 0, 10}, PlotLabel -> "Altitude step response (100m target)",
     AxesLabel -> {"t (s)", "h (m)"}]
```

## Step 3 — Attitude Control (Pitch/Yaw via TVC)

```mathematica
(* Thrust vector control model: torque = thrust * gimbal_angle * arm_length *)
armLength = 0.15;  (* metres from CG to nozzle *)
Iz = 0.08;         (* moment of inertia kg*m^2 *)

(* Plant: torque -> angle (second order) *)
attPlant = TransferFunctionModel[(thrust * armLength / Iz) / s^2, s];

(* Tune attitude PID *)
attController = PIDTune[attPlant, "PID",
                        TargetSystem -> "DiscreteTime", SampleTime -> 0.01];
attGains = PIDGains[attController] // N;
Print["Attitude PID: ", attGains]

(* Simulate 10-degree disturbance rejection *)
attLoop = SystemsModelFeedbackConnect[attController, attPlant];
attResp = OutputResponse[attLoop, 10 * DiracDelta[t], {t, 0, 2}];
Plot[attResp, {t, 0, 2}, PlotLabel -> "Attitude disturbance rejection",
     AxesLabel -> {"t (s)", "pitch (deg)"}]
```

## Step 4 — Export Flight Computer C Header

```mathematica
(* Pack all computed values into a C header *)

altKp = 2.4;  (* replace with your PIDTune results *)
altKi = 0.15;
altKd = 0.8;
attKp = 18.5;
attKi = 0.0;
attKd = 3.2;

flightHeader = "
#ifndef FLIGHT_CONTROL_H
#define FLIGHT_CONTROL_H

/* =========================================================
   AUTO-GENERATED BY WOLFRAM — DO NOT EDIT BY HAND
   Rocket: m0=" <> ToString[m0] <> "kg  thrust=" <> ToString[thrust] <> "N
   ========================================================= */

/* Altitude PID (50 Hz, target in metres) */
#define ALT_KP  " <> ToString[altKp] <> "f
#define ALT_KI  " <> ToString[altKi] <> "f
#define ALT_KD  " <> ToString[altKd] <> "f

/* Attitude PID (100 Hz, target in degrees) */
#define ATT_KP  " <> ToString[attKp] <> "f
#define ATT_KI  " <> ToString[attKi] <> "f
#define ATT_KD  " <> ToString[attKd] <> "f

/* Physical constants */
#define DRY_MASS_KG     1.5f
#define BURN_TIME_S     " <> ToString[N[burnTime, 4]] <> "f
#define THRUST_N        " <> ToString[thrust] <> "f

#include <stdint.h>

typedef struct {
    float integral;
    float prev_error;
} PIDState;

static inline float pid_update(PIDState *s, float kp, float ki, float kd,
                                float setpoint, float measured, float dt) {
    float error      = setpoint - measured;
    s->integral     += error * dt;
    s->integral      = fmaxf(-100.0f, fminf(100.0f, s->integral)); /* anti-windup */
    float derivative = (error - s->prev_error) / dt;
    s->prev_error    = error;
    return kp*error + ki*s->integral + kd*derivative;
}

/* Flight phases */
typedef enum {
    PHASE_PAD = 0,
    PHASE_BOOST,
    PHASE_COAST,
    PHASE_APOGEE,
    PHASE_DESCENT,
    PHASE_LANDED
} FlightPhase;

#endif /* FLIGHT_CONTROL_H */
";

Export["/home/sj/flight_control.h", flightHeader, "Text"];
Print["Exported flight_control.h"]
```

## Step 5 — ESP32 Flight Computer Sketch

```cpp
#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>       // IMU
#include <MS5611.h>        // Barometric altimeter
#include "flight_control.h"

MPU6050 imu;
MS5611  baro;

PIDState altState  = {0, 0};
PIDState pitchState = {0, 0};
PIDState yawState   = {0, 0};

FlightPhase phase = PHASE_PAD;
float launchAlt   = 0;

// TVC servo pins
#define SERVO_PITCH_PIN  18
#define SERVO_YAW_PIN    19
#define IGNITER_PIN      25
#define PARACHUTE_PIN    26

#include <ESP32Servo.h>
Servo servoPitch, servoYaw;

void setup() {
    Serial.begin(115200);
    Wire.begin();
    imu.initialize();
    baro.begin();
    servoPitch.attach(SERVO_PITCH_PIN);
    servoYaw.attach(SERVO_YAW_PIN);
    pinMode(IGNITER_PIN, OUTPUT);
    pinMode(PARACHUTE_PIN, OUTPUT);
    launchAlt = baro.readAltitude();
    Serial.printf("Launch altitude: %.1f m\n", launchAlt);
}

void loop() {
    static uint32_t lastMs = 0;
    uint32_t now = millis();
    float dt = (now - lastMs) / 1000.0f;
    if (dt < 0.01f) return;   // 100 Hz loop
    lastMs = now;

    // Read sensors
    float altitude = baro.readAltitude() - launchAlt;
    float accelZ   = imu.getAccelerationZ() / 16384.0f * 9.81f;
    float pitch    = imu.getRotationX() / 131.0f;  // deg/s -> integrate
    float yaw      = imu.getRotationZ() / 131.0f;

    // --- State machine ---
    switch (phase) {
        case PHASE_PAD:
            if (accelZ > 20.0f) {               // launch detect: >2g
                phase = PHASE_BOOST;
                Serial.println("LAUNCH");
            }
            break;

        case PHASE_BOOST: {
            // Attitude control via TVC
            float pitchCmd = pid_update(&pitchState,
                ATT_KP, ATT_KI, ATT_KD, 0, pitch, dt);
            float yawCmd = pid_update(&yawState,
                ATT_KP, ATT_KI, ATT_KD, 0, yaw, dt);

            pitchCmd = constrain(pitchCmd, -15, 15);
            yawCmd   = constrain(yawCmd,   -15, 15);
            servoPitch.write(90 + (int)pitchCmd);
            servoYaw.write(90   + (int)yawCmd);

            // Phase transition: out of fuel
            static float lastAlt = 0;
            if (millis() / 1000.0f > BURN_TIME_S) {
                phase = PHASE_COAST;
                Serial.println("BURNOUT");
            }
            lastAlt = altitude;
            break;
        }

        case PHASE_COAST:
            servoPitch.write(90);   // neutral TVC
            servoYaw.write(90);
            // Detect apogee: velocity goes negative
            static float prevAlt = 0;
            if (altitude < prevAlt - 0.5f) {
                phase = PHASE_APOGEE;
                Serial.printf("APOGEE at %.1f m\n", altitude);
            }
            prevAlt = altitude;
            break;

        case PHASE_APOGEE:
            digitalWrite(PARACHUTE_PIN, HIGH);  // deploy chute
            phase = PHASE_DESCENT;
            break;

        case PHASE_DESCENT:
            if (altitude < 5.0f) {
                phase = PHASE_LANDED;
                Serial.println("LANDED");
            }
            break;

        case PHASE_LANDED:
            break;
    }

    Serial.printf("%.2f alt=%.1fm pitch=%.1f yaw=%.1f phase=%d\n",
                  now/1000.0f, altitude, pitch, yaw, phase);
}
```

---

# Wolfram → C: Full Pipeline Summary

```
wolframscript -file design.wl
      |
      |-- Simulate dynamics
      |-- Tune PID / design filters
      |-- Verify step response
      |-- Export .h header
      |
      v
cp robot_ik.h flight_control.h ~/Arduino/my_project/
      |
      v
arduino-cli compile --fqbn esp32:esp32:esp32 my_project/
arduino-cli upload  --fqbn esp32:esp32:esp32 --port /dev/ttyUSB0 my_project/
```

## Key Wolfram Functions Used

| Function | Purpose |
|----------|---------|
| `NDSolve` | Simulate nonlinear dynamics |
| `PIDTune` | Auto-tune PID for a plant model |
| `TransferFunctionModel` | Define plant in s-domain |
| `SystemsModelFeedbackConnect` | Close the loop |
| `OutputResponse` | Simulate closed-loop response |
| `CCodeGenerate` | Compile Wolfram functions to C |
| `Export[file, str, "Text"]` | Write generated C header to disk |
| `D[f, {{vars}}]` | Symbolic Jacobian |
| `Solve` / `FullSimplify` | Analytical IK solution |
