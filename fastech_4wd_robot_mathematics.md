# Mathematics Behind the FASTECH 4WD Front-Differential Robot

## 1. Project Control Concept

This project uses a **four-wheel-drive robot** where the **front left** and **front right** wheels are the main differential-drive reference wheels.

The rear wheels are also driven, but they follow the front wheel commands through the hardware layer.

```text
GUI command
    ↓
/diff_drive_controller/cmd_vel
    ↓
diff_drive_controller
    ↓
front_left_wheel_joint + front_right_wheel_joint
    ↓
Hardware mirror logic
    ↓
rear_left_wheel_joint + rear_right_wheel_joint
    ↓
FASTECH Ethernet SDK velocity command
```

The intended behavior is:

| Command | Front Left | Front Right | Rear Left | Rear Right |
|---|---:|---:|---:|---:|
| Forward | Forward | Forward | Follows front-left | Follows front-right |
| Reverse | Reverse | Reverse | Follows front-left | Follows front-right |
| Forward + Left | Slower | Faster | Reduced follower | Reduced follower |
| Forward + Right | Faster | Slower | Reduced follower | Reduced follower |
| Reverse + Left | Reverse arc | Reverse arc | Reduced follower | Reduced follower |
| Reverse + Right | Reverse arc | Reverse arc | Reduced follower | Reduced follower |

---

## 2. Robot Parameters

The main robot parameters are:

| Parameter | Symbol | Value |
|---|---:|---:|
| Wheel radius | `r` | `0.085 m` |
| Wheel separation | `L` | `0.55 m` |
| Half wheel separation | `L / 2` | `0.275 m` |
| Front wheel x-position | `x_front` | `+0.225 m` |
| Rear wheel x-position | `x_rear` | `-0.225 m` |
| Gear ratio | `G` | `100:1` |
| Motor pulses per revolution | `P_motor` | `4000 pulses/rev` |
| Effective pulses per wheel revolution | `P_wheel` | `400000 pulses/rev` |

The effective wheel pulse count is:

```text
P_wheel = P_motor × G
        = 4000 × 100
        = 400000 pulses/wheel revolution
```

---

## 3. Operator Unit Conversion

The GUI uses operator-friendly units:

| GUI Unit | Internal ROS Unit |
|---|---|
| `cm/min` | `m/s` |
| `deg/min` | `rad/s` |

### Linear Speed Conversion

```text
v [m/s] = speed_cm_min / 100 / 60
```

Example:

```text
300 cm/min = 300 / 100 / 60
           = 0.05 m/s
```

### Angular Speed Conversion

```text
ω [rad/s] = steering_deg_min × π / 180 / 60
```

Example:

```text
300 deg/min = 300 × π / 180 / 60
            ≈ 0.0873 rad/s
```

---

## 4. Differential Drive Mathematics

The differential-drive controller receives:

| Symbol | Meaning | Unit |
|---|---|---|
| `v` | Robot center linear speed | `m/s` |
| `ω` | Robot yaw angular speed | `rad/s` |
| `L` | Left-right wheel separation | `m` |

The left and right side linear wheel speeds are:

```text
v_L = v - (L / 2) × ω
v_R = v + (L / 2) × ω
```

Where:

| Symbol | Meaning |
|---|---|
| `v_L` | Left side ground speed |
| `v_R` | Right side ground speed |
| `v` | Robot center speed |
| `ω` | Robot yaw rate |
| `L` | Wheel separation |

### Example: Forward Left Turn

Assume:

```text
v = 0.05 m/s
ω = 0.04 rad/s
L = 0.55 m
```

Then:

```text
v_L = 0.05 - 0.275 × 0.04
    = 0.039 m/s

v_R = 0.05 + 0.275 × 0.04
    = 0.061 m/s
```

So during a left turn:

```text
left side  = slower
right side = faster
```

---

## 5. Wheel Linear Speed to Wheel Angular Speed

The wheel angular speed is calculated from the wheel ground speed:

```text
ω_wheel = v_wheel / r
```

Where:

| Symbol | Meaning |
|---|---|
| `ω_wheel` | Wheel angular speed, rad/s |
| `v_wheel` | Wheel ground speed, m/s |
| `r` | Wheel radius, m |

Example:

```text
v_wheel = 0.05 m/s
r = 0.085 m

ω_wheel = 0.05 / 0.085
        ≈ 0.588 rad/s
```

---

## 6. Wheel Angular Speed to FASTECH Pulse/sec

FASTECH receives velocity in pulse/sec.

First, calculate pulses per wheel radian:

```text
pulses_per_rad = P_wheel / 2π
```

With a `100:1` gearbox:

```text
P_wheel = 400000 pulses/rev

pulses_per_rad = 400000 / 2π
               ≈ 63661.98 pulses/rad
```

Then:

```text
pps = |ω_wheel| × pulses_per_rad
```

### Example at 300 cm/min

```text
300 cm/min = 0.05 m/s

ω_wheel = 0.05 / 0.085
        ≈ 0.588 rad/s

pps = 0.588 × 63661.98
    ≈ 37430 pulse/sec
```

### Example at 3000 cm/min

```text
3000 cm/min = 0.5 m/s

ω_wheel = 0.5 / 0.085
        ≈ 5.882 rad/s

pps = 5.882 × 63661.98
    ≈ 374300 pulse/sec
```

---

## 7. Direction Sign Logic

Because the left and right motors are physically mounted in opposite directions, the right side usually needs a negative direction sign.

Current recommended direction signs:

| Wheel | `dir_sign` |
|---|---:|
| Front left | `+1` |
| Front right | `-1` |
| Rear left | `+1` |
| Rear right | `-1` |

The command sent to each wheel is:

```text
signed_velocity = wheel_command × dir_sign
```

Then:

```text
if signed_velocity >= 0:
    direction = CW
else:
    direction = CCW
```

---

## 8. Why Rear Slip Happens

A four-wheel robot with fixed wheels cannot turn perfectly without slip.

Each wheel has a position relative to the robot center:

```text
front_x = +0.225 m
rear_x  = -0.225 m
left_y  = +0.275 m
right_y = -0.275 m
```

For a robot moving with linear velocity `v` and yaw rate `ω`, the local velocity at a wheel is approximately:

```text
v_x = v - ω × y
v_y = ω × x
```

The wheel can roll in the `v_x` direction, but it cannot freely roll sideways in the `v_y` direction.

That lateral velocity causes scrub/slip.

For the front and rear wheels:

```text
front lateral velocity = ω × (+0.225)
rear lateral velocity  = ω × (-0.225)
```

The front and rear wheels want to move sideways in opposite directions during turning.

Therefore, some slip is physically unavoidable on a fixed 4-wheel platform.

The goal of the algorithm is to **reduce slip**, not mathematically eliminate it.

---

## 9. Smooth Steering Algorithm

The smooth steering GUI uses three main methods:

1. Curvature limit
2. Acceleration ramp
3. Rear wheel gain reduction

---

## 10. Curvature / Minimum Turning Radius Limit

Turning radius is:

```text
R = v / ω
```

A small radius means a sharp turn.

To prevent excessive rear slip, the GUI limits angular speed:

```text
ω_max = |v| / R_min
```

Where:

| Symbol | Meaning |
|---|---|
| `ω_max` | Maximum allowed angular speed |
| `v` | Current target linear speed |
| `R_min` | Minimum turning radius |

Example:

```text
v = 0.05 m/s
R_min = 1.2 m

ω_max = 0.05 / 1.2
      ≈ 0.0417 rad/s
```

So even if the operator requests a high steering value, the GUI limits it to keep the turning radius large enough.

---

## 11. Acceleration Ramp

The GUI does not instantly jump to the target command.

It uses rate limiting:

```text
new_v = old_v + clamp(target_v - old_v, -a_max × dt, +a_max × dt)
```

```text
new_ω = old_ω + clamp(target_ω - old_ω, -α_max × dt, +α_max × dt)
```

Where:

| Symbol | Meaning |
|---|---|
| `a_max` | Linear acceleration limit |
| `α_max` | Angular acceleration limit |
| `dt` | GUI timer interval |

Example:

```text
a_max = 0.15 m/s²
dt = 0.1 s

maximum linear speed change per cycle = 0.15 × 0.1
                                      = 0.015 m/s
```

So the robot smoothly ramps speed instead of jumping instantly.

---

## 12. Forward to Reverse Without Forced Stop

The GUI and hardware code are designed so that forward-to-reverse transition does not require pressing STOP.

Instead of:

```text
forward → stop → reverse
```

The command naturally ramps through zero:

```text
+0.05 → +0.035 → +0.020 → +0.005 → -0.010 → -0.025 → -0.040
```

The C++ code does not force `FAS_MoveStop()` during direction change.

This makes the motion smoother.

The only normal full-stop button is the GUI `STOP` button.

---

## 13. Rear Wheel Slip Reduction Algorithm

In simple mirror mode:

```text
rear_left  = front_left
rear_right = front_right
```

This gives maximum AWD force, but during turns it can cause rear-side slip.

The improved algorithm reduces rear wheel force during turns:

```text
rear_left  = front_left  × rear_gain
rear_right = front_right × rear_gain
```

Turn intensity is calculated as:

```text
turn_intensity = |front_right - front_left| / (|front_right| + |front_left| + ε)
```

Where `ε` is a very small number to avoid division by zero.

Rear gain is:

```text
rear_gain = 1 - (1 - min_rear_gain) × turn_intensity
```

Recommended starting value:

```text
min_rear_gain = 0.65
```

| Motion | Turn Intensity | Rear Gain |
|---|---:|---:|
| Straight | `0.0` | `1.00` |
| Mild turn | `0.3` | `0.895` |
| Strong turn | `1.0` | `0.65` |

This means:

```text
straight driving = full AWD
turning = reduced rear pushing force
```

---

## 14. Complete Numerical Example

Assume:

```text
linear speed = 300 cm/min = 0.05 m/s
minimum turning radius = 1.2 m
wheel separation = 0.55 m
wheel radius = 0.085 m
pulses per wheel revolution = 400000
```

Angular speed limit:

```text
ω = v / R
  = 0.05 / 1.2
  = 0.0417 rad/s
```

Left and right side speeds:

```text
v_L = 0.05 - 0.275 × 0.0417
    = 0.0385 m/s

v_R = 0.05 + 0.275 × 0.0417
    = 0.0615 m/s
```

Wheel angular speeds:

```text
ω_L = 0.0385 / 0.085
    = 0.453 rad/s

ω_R = 0.0615 / 0.085
    = 0.724 rad/s
```

FASTECH pulse/sec:

```text
pps_L = 0.453 × 63661.98
      ≈ 28840 pps

pps_R = 0.724 × 63661.98
      ≈ 46090 pps
```

Turn intensity:

```text
turn_intensity = |0.724 - 0.453| / (0.724 + 0.453)
               ≈ 0.23
```

Rear gain:

```text
rear_gain = 1 - (1 - 0.65) × 0.23
          ≈ 0.92
```

Rear command:

```text
rear_left  ≈ front_left  × 0.92
rear_right ≈ front_right × 0.92
```

This reduces rear slip during the turn.

---

## 15. Recommended Tuning Values

Start with these values:

| Parameter | Recommended Start |
|---|---:|
| Linear speed | `300 cm/min` |
| Steering command | `300 deg/min` |
| Minimum turning radius | `1.2 m` |
| Linear acceleration limit | `0.15 m/s²` |
| Angular acceleration limit | `0.25 rad/s²` |
| Rear minimum gain | `0.65` |
| Pulses per wheel revolution | `400000` |

If rear slip still occurs:

| Problem | Tuning Change |
|---|---|
| Rear side slips during turn | Increase minimum turning radius to `1.5–2.0 m` |
| Robot jerks when starting | Reduce linear acceleration limit |
| Robot jerks when steering | Reduce angular acceleration limit |
| Rear wheels push too much | Reduce `min_rear_gain` from `0.65` to `0.50` |
| Robot turns too slowly | Increase steering command or reduce minimum turn radius slightly |

---

## 16. Key Summary

The project mathematics can be summarized as:

```text
GUI operator units
    ↓
convert cm/min and deg/min to m/s and rad/s
    ↓
apply acceleration ramp
    ↓
apply minimum turning radius limit
    ↓
diff_drive_controller computes left/right wheel speed
    ↓
front wheels receive differential velocity commands
    ↓
rear wheels follow front wheels with rear_gain reduction
    ↓
wheel angular speed converted to pulse/sec
    ↓
FASTECH Ethernet SDK drives the motors
```

The most important formulas are:

```text
v_L = v - (L / 2) × ω
v_R = v + (L / 2) × ω
```

```text
ω_wheel = v_wheel / r
```

```text
pps = |ω_wheel| × (P_wheel / 2π)
```

```text
P_wheel = P_motor × gear_ratio
```

```text
ω_max = |v| / R_min
```

```text
rear_gain = 1 - (1 - min_rear_gain) × turn_intensity
```

