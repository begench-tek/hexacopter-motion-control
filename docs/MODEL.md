# Mathematical model

Source: [1] K. Singh, *Modelling and Controls of a Hexacopter*, Texas A&M
University-Kingsville, 2018, Chapter 3 (p. 15-27). Equation numbers are from [1].
Cross-checked against [3] Alaimo et al., ICUAS 2013.

## State and input

State (12 values): position `x y z`, velocity `vx vy vz` (inertial frame, z up),
Euler angles `phi theta psi`, body rates `p q r`.

Input: six rotor speeds squared, `w1^2 ... w6^2`, each >= 0.

## Forces and torques (15), (31)

    T         = k (w1^2 + w2^2 + w3^2 + w4^2 + w5^2 + w6^2)
    tau_phi   = 3/4 k l (w2^2 + w3^2 - w5^2 - w6^2)
    tau_theta = k l (-w1^2 - w2^2/4 + w3^2/4 + w4^2 + w5^2/4 - w6^2/4)
    tau_psi   = b (-w1^2 + w2^2 - w3^2 + w4^2 - w5^2 + w6^2)

## Equations of motion (39)-(44)

    x'' = T/m (cos psi sin theta cos phi + sin psi sin phi)
    y'' = T/m (sin psi sin theta cos phi - cos psi sin phi)
    z'' = T/m  cos theta cos phi - g

    p' = (Iyy - Izz)/Ixx q r + Ir/Ixx q wG + tau_phi/Ixx
    q' = (Izz - Ixx)/Iyy p r - Ir/Iyy p wG + tau_theta/Iyy
    r' = (Ixx - Iyy)/Izz p q               + tau_psi/Izz

    wG = -w1 + w2 - w3 + w4 - w5 + w6

Euler angle rates, from (9):

    phi'   = p + sin phi tan theta q + cos phi tan theta r
    theta' = cos phi q - sin phi r
    psi'   = (sin phi q + cos phi r) / cos theta

These are singular at theta = +-90 deg, so the simulator must stop the flight
with a message before reaching it.

## Command to rotor speeds (48)

    w1^2 = T/6k                - 2 tau_theta/5kl - tau_psi/10b
    w2^2 = T/6k + tau_phi/3kl  -   tau_theta/5kl + tau_psi/5b
    w3^2 = T/6k + tau_phi/3kl  +   tau_theta/5kl - tau_psi/5b
    w4^2 = T/6k                + 2 tau_theta/5kl + tau_psi/10b
    w5^2 = T/6k - tau_phi/3kl  +   tau_theta/5kl - tau_psi/5b
    w6^2 = T/6k - tau_phi/3kl  -   tau_theta/5kl + tau_psi/5b

## Default parameters ([1], Table 2, p. 34)

| Parameter | Value | Unit |
|---|---|---|
| g | 9.81 | m/s^2 |
| m | 2.468 | kg |
| l | 0.225 | m |
| k | 2.980e-6 | N s^2 |
| b | 1.140e-7 | N m s^2 |
| Ixx, Iyy | 4.856e-3 | kg m^2 |
| Izz | 8.801e-3 | kg m^2 |
| Ir | 3.357e-5 | kg m^2 |

[1] gives no units for k and b; those above follow from the equations. [3] uses
the same values except m = 0.468 kg. We use [1], as the task states.

Hover check: `w = sqrt(m g / 6k)` = 1163.7 rad/s (about 11,110 rpm).

## Points to explain in the report

1. **Pitch equation.** (37) and (43) in [1] print `q r` in the first term. It must
   be `p r`, as in (35) and in [3] eq. (25). We use `p r`.
2. **Gyroscopic sign.** (35) and [3] eq. (25) give the opposite sign to (42)-(43).
   With the yaw torque signs of (30), rotor 1 spins in +z, and deriving the term
   from the rotors' angular momentum gives the signs of (42)-(43). We use those.
3. **Torque geometry.** For arms at 60 deg, the lever arms are sin 60 = 0.866 for
   roll and cos 60 = 1/2 for pitch. (28) uses sin 60, but (31) uses 3/4 and 1/4.
   We keep (31) because it is the assigned model and (48) is its exact inverse.
   With the geometric factors, rotor speeds from (48) would give 15% more roll
   torque and 20% more pitch torque than requested, and a yaw command would also
   produce a pitch torque.
4. **No air drag.** The model in [1] has none, so horizontal speed persists after
   levelling out. That is correct behaviour for this model, not a bug.

## Integration methods

`python tools/plots.py integrators`: free tumbling at hover thrust for 2 s, initial rates
(0.8, 0.6, 0.5) rad/s, position error against RK4 at 0.1 ms.

| Step | Euler | RK4 |
|---|---|---|
| 50 ms | 0.73 m | 9.4e-7 m |
| 20 ms | 0.29 m | 2.4e-8 m |
| 10 ms | 0.15 m | 1.5e-9 m |
| 5 ms | 0.073 m | 9.6e-11 m |

Euler error halves with the step (order 1); RK4 falls about 16 times (order 4).
