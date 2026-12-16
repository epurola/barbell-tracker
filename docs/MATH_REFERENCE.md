# Math Reference — Plain-English Formulas

Every real formula used in this repo, written with readable words instead of Greek symbols or textbook jargon.

---

## 1. Startup 1-Second Calibration (`src/processing/ImuCalibration.cpp`)

Takes `500` readings while you hold still (`N = 500`):

- **Average (zero offset & gravity direction):**
  ```text
  average = (sum of all 500 readings) / 500
  ```
- **Wiggle check (how much you moved during the 1 second):**
  ```text
  wiggle = sqrt( (sum of reading^2 / 500) - average^2 )
  ```
  Must be `<= 0.02` (spin) and `<= 0.15` (acceleration) or calibration fails.
- **Total strength of gravity (3D length):**
  ```text
  total_gravity = sqrt( ax^2 + ay^2 + az^2 )
  ```
  Must be within `±15%` of `9.81` (`8.34` to `11.28`).

---

## 2. Smoothing Out Shakes (`src/processing/ImuFilter.cpp`, `include/processing/ContactEnvelopeFilter.h`)

Used on the accelerometer (`20 Hz` VBT/Jump, `50 Hz` Sprint/Block) and on the contact smoother (`12 Hz`). **Not** used on the spin sensor (keeps rotation delay at `0 ms`).

- **Smoothing step (runs every `dt = 0.002 s`):**
  ```text
  weight     = dt / (dt + 1 / (2 * 3.14159 * cutoff_hz))
  smooth_now = smooth_prev + weight * (raw_now - smooth_prev)
  ```
  - At `12 Hz` and `dt = 0.002 s`: `weight = 0.13` (each new reading only moves the smooth line 13% of the way).
  - *Example:* `-10 + 0.13 * (40 - (-10)) = -3.5`.

---

## 3. Keeping Track of "Straight Up" (`src/processing/OrientationEstimator.cpp`)

Stores 3D tilt as 4 numbers `(qw, qx, qy, qz)` whose combined length is always `1`.

- **Step 1 — Compare "felt down" vs. "guessed down" (3D tilt error):**
  Turn the acceleration vector into length `1` (`ax, ay, az`) and compare against where the tracker currently thinks gravity points (`vx, vy, vz`):
  ```text
  err_x = ay * vz - az * vy
  err_y = az * vx - ax * vz
  err_z = ax * vy - ay * vx
  ```
  *(If both arrows point the exact same way, `err = 0`. Otherwise `err` points along the exact axis needed to twist it back level.)*

- **Step 2 — Auto-leveling pull + drift memory:**
  ```text
  bias_now  = bias_prev + 0.03 * err * dt       // learns hidden spin drift (capped at ±0.15)
  spin_used = raw_spin + pull_gain * err + bias_now
  ```
  - `pull_gain = 1.5` when standing still for `50 ms`
  - `pull_gain = 0.12` while running (strong enough to hold level for 55+ s, gentle enough to ignore single strides)

- **Step 3 — Rotate the 3D tilt by `spin_used` over `dt = 0.002 s`:**
  ```text
  dq_w = 0.5 * (-qx * spin_x - qy * spin_y - qz * spin_z)
  dq_x = 0.5 * ( qw * spin_x + qy * spin_z - qz * spin_y)
  dq_y = 0.5 * ( qw * spin_y - qx * spin_z + qz * spin_x)
  dq_z = 0.5 * ( qw * spin_z + qx * spin_y - qy * spin_x)

  q_new = q_old + dq * dt
  q_new = q_new / sqrt(qw^2 + qx^2 + qy^2 + qz^2)   // keep length pinned to 1.0
  ```

---

## 4. Turning Sensor Readings Into Speed & Position (`src/processing/KinematicsEstimator.cpp`)

- **Rotate sensor acceleration into true world up/sideways:**
  ```text
  t       = 2 * cross(q_xyz, accel_sensor)
  a_world = accel_sensor + qw * t + cross(q_xyz, t)
  ```
- **Remove gravity (so standing still = `0` and free fall = `-9.81`):**
  ```text
  az = a_world_z - 9.80665
  ```
- **Turn acceleration → speed → position (every `dt = 0.002 s`):**
  ```text
  speed_now = speed_prev + 0.5 * dt * (accel_prev + accel_now)
  pos_now   = pos_prev   + 0.5 * dt * (speed_prev + speed_now)
  ```
- **Stillness reset:** When acceleration and spin stay near `0` for several samples in a row, reset `speed_now = 0` so tiny errors can't build up.

---

## 5. Barbell VBT (`src/processing/BarbellRepAnalyzer.cpp`)

- **Range of Motion (ROM):**
  ```text
  rom = top_position - bottom_position
  ```
- **Mean Lift Speed:**
  ```text
  mean_speed = (sum of upward speeds during lift) / number_of_samples
  ```
- **Velocity Loss (%):**
  ```text
  velocity_loss_pct = 100 * (best_rep_speed - current_rep_speed) / best_rep_speed
  ```

---

## 6. Standing Jump & Hurdle Hops (`StandingJumpAnalyzer.cpp`, `HurdleContactAnalyzer.cpp`)

- **Jump Height from Air Time:**
  ```text
  height_m  = 0.125 * 9.80665 * air_time_sec^2
  height_cm = 100 * height_m
  ```
  *(Comes from `0.5 * g * (air_time / 2)^2`, since you spend half the air time going up and half coming down.)*

- **Reactive Strength Index (RSI):**
  ```text
  rsi = height_m / contact_time_sec
  ```

---

## 7. Sprint Mode (`src/processing/SprintContactAnalyzer.cpp`)

- **Ground Contact Time & Air Time (back-dated to exact start/end):**
  ```text
  contact_time = trough_bottom_time - raw_zero_crossing_time
  air_time     = next_raw_zero_time - trough_bottom_time
  ```
- **Steps Per Second (Stride Rate):**
  ```text
  steps_per_sec = 1000 / (contact_time_ms + air_time_ms)
  ```
- **Left vs. Right Asymmetry (%):**
  ```text
  asymmetry_pct = 100 * abs(even_avg - odd_avg) / (0.5 * (even_avg + odd_avg))
  ```
- **Contact Drift (Fatigue):**
  ```text
  contact_drift_ms = second_half_avg_contact - first_half_avg_contact
  ```

---

## 8. Block Start (`src/processing/BlockStartAnalyzer.cpp`)

- **Total Forward Acceleration (works facing any direction):**
  ```text
  a_forward = sqrt( ax^2 + ay^2 )
  ```
- **Push Angle (Projection Angle over the full push):**
  ```text
  up_speed_gained      = sum( az * dt )
  forward_speed_gained = sum( a_forward * dt )
  push_angle_deg       = atan2( up_speed_gained, forward_speed_gained ) * (180 / 3.14159)
  ```
  *(Uses the whole push instead of one instant so a single 2 ms bounce spike can't skew the angle.)*
