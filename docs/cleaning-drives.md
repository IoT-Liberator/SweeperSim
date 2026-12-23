# Brush and fan dynamics

The S50 board model reads the enabled PWM outputs once per 2.5 ms physics
span. The main and side brushes use TIM4 CH2 and CH3, with shared enable
PA11. PA8 and PC12 change their directions. Low is positive by convention.
The fan uses TIM5 CH2 and PE2. The board sees current magnitudes on PC0
(fan), PC3 (main) and PA3 (side). TIM8 CH4 can capture PC9 edges.

## Inputs and estimates

The optional `sim:rotor_dynamics` block inside `sim:motor_feedback`
selects the shaft model. The entries are in fan, main, side order.
The S50 values below are **simulation estimates**. No motor current,
inertia, gear loss, cleaning load, speed or tach pulses per turn have
been measured here. Absolute physical direction remains unverified.

| Parameter | Fan | Main brush | Side brush |
| --- | ---: | ---: | ---: |
| Speed at reference load and full command (rpm) | 18,000 | 1,300 | 330 |
| Output shaft inertia including gearing (kg m²) | 0.0000012 | 0.000048 | 0.00022 |
| Stall current at 15.6 V (A) | 3.0 | 1.8 | 0.70 |
| Current source anchors (12-bit ADC counts) | 40, 2560 | 384, 768 | 128, 400 |
| Milliamperes at 4096 counts | 2640 | 2640 | 1320 |

The fan reference comes from the SDF tach frequency and assumed six
pulses per revolution. The main roller uses its nominal speed. The side
sweep uses its higher wall-follow speed as a full-duty reference. The
controller chooses duty. The model never reads a cleaning mode to set RPM.

With no dynamics block, existing feedback models keep their linear PWM
curves and tach synthesis. Robots without motor feedback gain no new
sensor sources.

## Solver and supply

At reference voltage V, define winding resistance R = V / stall current.
Let K = (V − R × rated current) / rated angular speed. The same constant
relates torque to current and back EMF to speed. Each powered rotor solves

    I = (duty × pack voltage − K × angular speed) / R
    inertia × angular acceleration = K × I − resisting torque

The implicit step solves for speed magnitude after subtracting dry
friction, keeping a stalled shaft still until torque overcomes resistance.
Timesteps use the loaded pack voltage. An unpowered motor coasts with
zero winding current. A direction reversal can increase winding current
before shaft speed changes sign. A board-only reset retains shaft speeds.

The lower current anchor sets dry friction. The difference between the
two anchors sets drag at rated speed. Main and side drag vary linearly
with speed. Floor rays under the roller centre and both ends, and at four
points on the side sweep, approximate bristle contact. Normalized contact
is one on level ground in the nominal pose, decreases toward zero with
clearance and is capped at two on raised surfaces. Roller clearance uses
the available deck travel and the roller radius. Side clearance uses
the nominal hub height. The contact calculation samples the existing
floor without applying reaction forces to the chassis.

The fan has quadratic aerodynamic drag. To exercise a restriction,
set `airflow_restriction` between 0 and 1 in an SDF copy. Increasing it
reduces aerodynamic load, allowing higher free speed. This is a simplified
load curve. There is no pressure or filter sensor. The two
`extra_drag_nm` values apply independent opposing torques to the main
and side brushes. They default to zero and allow a controlled obstruction
without changing PWM. Entanglement and debris are not inferred from the
scene.

The ADC source clips winding magnitude at 4095 counts. The rail supplies
the positive part of signed duty times signed winding current before ADC
clipping. Braking energy dissipates locally. Fan tach frequency follows
shaft speed while PE2 and the motor supply are present. A powered fan can
report pulses during coast at zero command. Loss of PE2 forces PC9 low.
The existing timer model handles capture enable, edge selection and
prescaling. Analog pulse filtering and a measured tach waveform remain
unverified.

With [electrical recording](telemetry.md) enabled, the brush and fan
PWM columns remain command magnitudes. Current columns are measured at
the simulated shunts. `fan_hz` is the frequency presented to the capture
input and `rail_a` includes the wheels. There is no brush speed sensor.
