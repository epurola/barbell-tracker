# State Machine & Sensor-Fusion Changelog

A chronological log of every bug found in real training data (track sprints, block starts, treadmill tempo runs, and room tests), how it was discovered, what caused it, and how the state machines and orientation pipeline were fixed.

---

## Quick Index

| # | Area | Issue Fixed | Commit(s) |
| :-: | :--- | :--- | :---: |
| 1 | Sprint & Block Start | High-frequency harness bounce splitting contacts into fake 50–80 ms GCTs | `9f96af5` |
| 2 | Block Start | False triggers in SET, inflated peak drive angles, and 8-step cap | `4464d43`, `9f96af5` |
| 3 | Sprint Contact | Standing/movement-triggered timing (`t0`) & 1–2 gate split support | `9f96af5` |
| 4 | Standing Jump (CMJ) | Failed to re-arm between jumps on a waist strap | `9f96af5` |
| 5 | Orientation & Kinematics | Gravity-vector tilt & ZUPT interference during running | `9f96af5`, `0271476` |
| 6 | Sprint & Block Start | Raw `az` touchdown onset back-dating (fixing 12 Hz LPF phase lag) | `8cf6567` |
| 7 | Sprint Contact | Mid-flight false steps (`65 ms` min GCT) & early toe-off on mid-stance dips | `f3119cd` / `97b479a` |
| 8 | Orientation & IMU Filter | Long-rep orientation drift (gyro phase lag + uncompensated gyro bias) | `f3119cd` / `97b479a` |

---

## Detailed Change History

### 1. Contact Envelope Filter & Bounce Immunity (`SprintContactAnalyzer`, `BlockStartAnalyzer`)
- **Commit:** `9f96af5`
- **Files:** `include/processing/ContactEnvelopeFilter.h`, `include/processing/SprintContactAnalyzer.h/.cpp`, `include/processing/BlockStartAnalyzer.h/.cpp`
- **How we found it:** First real track sprint & block start CSV traces (`vbt_trace.csv`–`vbt_trace_(11).csv`, `vbt_sprint_set1.csv`) showed impossibly low contact times (`50–80 ms`) and double-counted steps whenever the sensor bounced on the vest/belt.
- **Root cause:** Touchdown and toe-off were triggered directly off single raw `az` samples. A single 4–8 ms high-frequency oscillation from the mount/clothing dipping below `-2.5 m/s²` mid-stance prematurely ended contact, and the rebound spike triggered a fake second step.
- **How it was fixed:**
  - Added `ContactEnvelopeFilter` (a 12 Hz low-pass envelope filter on `az`) to track the smooth body-mass acceleration hill separately from high-frequency mount chatter.
  - Required **sustained** drop below the toe-off threshold (`TOEOFF_HOLD_US = 16 ms`) instead of a single sample, and back-dated toe-off to the start of the hold.
  - Added `MIN_FLIGHT_TIME_US` / `MIN_STEP_AERIAL_US` (`55 ms` initially) and `TOUCHDOWN_IMPACT_ACCEL_MPS2` confirmation so minor flight bumps could not immediately re-trigger stance.

---

### 2. Block Start Robustness, Impulse-Weighted Drive Angle & 16-Step Tracking (`BlockStartAnalyzer`)
- **Commits:** `4464d43`, `9f96af5`
- **Files:** `include/processing/BlockStartAnalyzer.h`, `src/processing/BlockStartAnalyzer.cpp`, `include/contracts/ModeTypes.h`, `web/index.html`, `src/ui/UiManager.cpp`
- **How we found it:**
  - Real block start traces showed early push timeouts (`MAX_BLOCK_PUSH_US`), occasional false launches while settling into SET, noisy single-sample peak drive angles, and a desire to see stride rate and more than 8 steps.
- **Root cause:**
  - `MAX_BLOCK_PUSH_US` was too short for full block clearance, and SET detection lacked a calm-hold guard (`SET_CALM_ACCEL_MPS2`) and an explosive launch guard (`MIN_VALID_DRIVE_ACCEL_MPS2`).
  - Drive angle was previously taken from a single peak sample, making it sensitive to brief impact spikes instead of the true net push direction.
- **How it was fixed:**
  - Tuned `MAX_BLOCK_PUSH_US = 650 ms`, `MIN_BLOCK_PUSH_US = 180 ms`, `SET_CALM_ACCEL_MPS2 = 1.2 m/s²` (`300 ms` hold), and `MIN_VALID_DRIVE_ACCEL_MPS2 = 12.0 m/s²`.
  - Replaced single-sample peak angle with **impulse-weighted projection angle** (`atan2(∫az dt, ∫a_horiz dt)`) over the `120 ms` initial burst (`SET_PITCH_WINDOW_US`) and each step's stance phase (ignoring samples `< 2.0 m/s²`).
  - Expanded tracked block start steps from 8 to **16 steps** and added **stride rate** to the Block Start UI.

---

### 3. Movement-Triggered Sprint Timing & 1–2 Gate Splits (`SprintContactAnalyzer`)
- **Commit:** `9f96af5`
- **Files:** `include/processing/SprintContactAnalyzer.h`, `src/processing/SprintContactAnalyzer.cpp`, `src/runtime/RuntimeTasks.cpp`, `src/ui/UiManager.cpp`, `web/index.html`
- **How we found it:** Sprint mode previously only timed gate-to-gate fly splits and couldn't start the clock from a stationary standing start, and the UI showed unused Gate 3 fields even when only 1 gate was connected.
- **Root cause:** `SprintContactAnalyzer` had no stationary arming / movement-onset timestamp (`movementStartTimestampUs_`) or `started_from_still` flag.
- **How it was fixed:**
  - Added stationary arming in `SprintContactAnalyzer::Idle` (same concept as Block Start): if the athlete holds still and then launches, `t0` is stamped at movement onset (`started_from_still = true`) so **1-gate** (`0 → G1`) and **2-gate** (`0 → G1 → G2` plus `G1 → G2`) splits both work cleanly from a standing start, while flying starts still time `G1 → G2`.
  - Fixed Web UI stop-rep display bug (previously required two Stop presses to show reps) and hid unused gate rows.

---

### 4. Standing Jump (CMJ) Calm Re-Arming (`StandingJumpAnalyzer`)
- **Commit:** `9f96af5`
- **Files:** `include/processing/StandingJumpanalyzer.h`, `src/processing/StandingJumpAnalyzer.cpp`
- **How we found it:** Code audit of the analyzers during sprint/block-start hardening showed that `StandingJumpAnalyzer` relied strictly on the global `stationary` flag to re-arm between jumps.
- **Root cause:** Normal breathing and postural sway on a waist strap can prevent the strict global `stationary` flag from firing, leaving the analyzer stuck disarmed between consecutive jumps.
- **How it was fixed:** Added a fallback calm-hold re-arm (`|az| <= CALM_REARM_ACCEL_MPS2` and `|vz| <= CALM_REARM_VELOCITY_MPS` for `CALM_REARM_HOLD_US`) so consecutive CMJs reliably re-arm.

---

### 5. Running-Mode Orientation & ZUPT Fixes (`OrientationEstimator`, `KinematicsEstimator`, `ImuPipeline`)
- **Commits:** `9f96af5`, `0271476`
- **Files:** `include/processing/OrientationEstimator.h/.cpp`, `src/processing/KinematicsEstimator.cpp`, `src/processing/ImuPipeline.cpp`
- **How we found it:**
  - First, verified ZUPT behavior in running modes so ZUPT wouldn't corrupt velocity/orientation during stance.
  - Second, treadmill tempo traces (`vbt_trace_(21).csv`–`vbt_trace_(28).csv`, 40–55 s reps) showed `az` gradually drifting downward by several `m/s²` mid-run (flight dropping from `-9.8 m/s²` down toward `-15 m/s²`), eventually breaking step detection.
- **Root cause:**
  - During sustained running, the accelerometer never stays near `1g` with low gyro rate, so fast accelerometer re-leveling never ran. Worse, brief mid-stride `1g` crossings could falsely trigger fast re-leveling (`ACCEL_CORRECTION_GAIN = 1.5`) while the athlete was accelerating horizontally, tilting the gravity estimate!
  - Conversely, with zero continuous correction during running, small residual gyro errors accumulated over 30–50 seconds.
- **How it was fixed:**
  - Required **sustained calm** (`CALM_HOLD_SAMPLES = 25`, i.e., `50 ms` continuous at `0.92–1.08 g` and gyro `<= 0.8 rad/s`) before fast re-leveling can run, blocking brief mid-stride `1g` crossings from tilting gravity.
  - Enabled a gentle continuous running accelerometer correction (`SPRINT_RUNNING_ACCEL_GAIN`, initially `0.04f`, gated to `< 4g`) exclusively in `SprintContact` mode so long reps pull gravity back toward true vertical over many strides without reacting to any single stride's horizontal push.

---

### 6. Raw `az` Touchdown Onset Back-Dating (`SprintContactAnalyzer`, `BlockStartAnalyzer`)
- **Commit:** `8cf6567`
- **Files:** `include/processing/SprintContactAnalyzer.h/.cpp`, `include/processing/BlockStartAnalyzer.h/.cpp`
- **How we found it:** Room-running traces (`vbt_trace_(12).csv`, `vbt_trace_(13).csv`) and track traces (`vbt_trace_(14).csv`–`vbt_trace_(20).csv`) showed GCT reading ~15–25 ms too short even on clean steps.
- **Root cause:** `candidateTouchdownUs_` was stamped when the **12 Hz filtered** `azFilt` crossed `2.0 m/s²`. Because a 12 Hz low-pass filter has ~15–20 ms of phase lag on a sharp footstrike, touchdown was stamped ~15–20 ms *late*, directly subtracting 15–20 ms from every GCT.
- **How it was fixed:** Changed touchdown onset stamping in `handleAerial` / `HandleFirstStepsAerial` to watch **raw `azRaw`** crossing `0.0 m/s²` (`AERIAL_TOUCHDOWN_ONSET_RAW_MPS2 = 0.0f`), then confirming on the impact peak (`TOUCHDOWN_IMPACT_ACCEL_MPS2`) and back-dating touchdown to that raw `0.0 m/s²` crossing.

---

### 7. Mid-Flight False Steps & Unloading-Trough Toe-Off (`SprintContactAnalyzer`)
- **Commit:** `f3119cd` (`feat/garmin-ble`) / `97b479a` (`main`)
- **Files:** `include/processing/SprintContactAnalyzer.h`, `src/processing/SprintContactAnalyzer.cpp`
- **How we found it:** Max-speed track sprint traces (`vbt_trace_(8).csv`, `vbt_trace_(33).csv`–`vbt_trace_(35).csv`) still produced bogus low `min GCT` (`~65 ms`) on a few steps.
- **Root cause (two separate bugs seen directly in the waveforms):**
  1. **Mid-flight false step:** During max-speed flight, leg-swing / vest recoil occasionally spiked `azRaw` to `15–17 m/s²` around `60–75 ms` after toe-off — just above the old `55 ms` flight lockout and `14.0 m/s²` impact threshold — creating a fake stance in mid-air that immediately ended ~65 ms later.
  2. **Early toe-off on mid-stance dips:** At high speed, the vertical acceleration curve often has a brief dip between the braking peak and propulsion peak. Using a flat `-3.0 m/s²` threshold could fire toe-off too early (or miss the true unloading bottom).
- **How it was fixed:**
  - Raised `TOUCHDOWN_IMPACT_ACCEL_MPS2` from `14.0` → **`18.0 m/s²`** (real footstrikes peak at `45–60+ m/s²`; mid-flight recoil stays below `17 m/s²`).
  - Raised `MIN_FLIGHT_TIME_US` from `55 ms` → **`80 ms`** (real sprint flight times are `110–190 ms`), and lowered `MAX_CONTACT_TIME_US` to `320 ms`.
  - Replaced flat-threshold toe-off with **unloading-trough toe-off**:
    - Enters trough tracking only once `azFilt <= -5.0 m/s²` AND `azRaw <= -9.0 m/s²` (true unloading into free fall).
    - Aborts cleanly if `azRaw > -3.0 m/s²` (handles any mid-stance dip that bounces back up).
    - Tracks the minimum `az` trough and confirms toe-off once `azRaw` rebounds by `+2.0 m/s²` (or holds `16 ms`), back-dating toe-off to the exact trough timestamp (`toeoffTroughTimestampUs_`).

---

### 8. Eliminating Long-Rep Orientation Drift (`ImuFilter`, `OrientationEstimator`)
- **Commit:** `f3119cd` (`feat/garmin-ble`) / `97b479a` (`main`)
- **Files:** `src/processing/ImuFilter.cpp`, `include/processing/OrientationEstimator.h`, `src/processing/OrientationEstimator.cpp`
- **How we found it:** Sprint traces (`vbt_trace_(33)`–`vbt_trace_(35)`) and earlier 50 s tempo runs still showed slow baseline tilt (`az` drifting negative over time), even after adding the `0.04f` running accel gain.
- **Root cause (three compounding factors):**
  1. **Low-pass filtering the gyroscope** in `ImuFilter` added phase lag between gyro rotation and accelerometer vectors during rapid trunk oscillation, causing orientation error to rectify into a steady tilt.
  2. **Uncompensated gyro bias drift** (temperature/vibration shift after the initial 1-second calibration) was too strong for a `0.04f` proportional-only gain to hold back.
  3. **Sample-gap re-init bug:** If an I2C/RTOS gap `> 50 ms` occurred mid-stride, `OrientationEstimator` blindly re-initialized orientation from the instantaneous accelerometer vector (which is NOT `1g` vertical during a footstrike!).
- **How it was fixed:**
  - Removed the low-pass filter on the gyroscope in `ImuFilter.cpp` (accelerometer remains filtered; gyro passes through with zero phase lag).
  - Raised `SPRINT_RUNNING_ACCEL_GAIN` from `0.04f` → **`0.12f`**.
  - Added a **Mahony integral gyro-bias term** (`GYRO_BIAS_INTEGRAL_GAIN = 0.03f`, clamped to `±0.15 rad/s`) that automatically learns and cancels slow gyro bias drift on the fly without needing sensor-specific hardcoding.
  - Guarded sample-gap re-initialization so it only re-initializes from gravity when the sample is actually calm (`0.92–1.08 g` and low gyro rate).
- **Verification (2026-12-14 tempo session, `vbt_trace_(36).csv`–`vbt_trace_(42).csv`):**
  - Across **7 sustained 45–56 s tempo reps (166 total steps)**:
    - Mean `az` stayed within **`-0.04` to `-0.23 m/s²`** of zero (zero drift).
    - Mid-flight `az` sat rock-steady at **`-10.2` to `-10.55 m/s²`** (right next to `-9.81 m/s²` free fall).
    - **166 / 166 steps detected** — `0` missed steps, `0` false mid-flight triggers, `0` bogus short GCTs.

---

## Current Key Thresholds (`SprintContactAnalyzer`)

| Parameter | Value | Purpose |
| :--- | :---: | :--- |
| `CONTACT_LPF_CUTOFF_HZ` | `12.0 Hz` | Smooth envelope filter for `azFilt` |
| `AERIAL_TOUCHDOWN_ONSET_RAW_MPS2` | `0.0 m/s²` | Raw `az` crossing used to back-date touchdown |
| `TOUCHDOWN_IMPACT_ACCEL_MPS2` | `18.0 m/s²` | Impact confirmation (rejects mid-flight vest recoil) |
| `MIN_CONTACT_TIME_US` | `65 ms` | Minimum valid ground contact duration |
| `MAX_CONTACT_TIME_US` | `320 ms` | Ends sprint bout if athlete stops/walks |
| `MIN_FLIGHT_TIME_US` | `80 ms` | Aerial lockout before next touchdown can arm |
| `TOEOFF_UNLOAD_FILT_MPS2` | `-5.0 m/s²` | Envelope must be unloading before trough tracking starts |
| `TOEOFF_UNLOAD_RAW_MPS2` | `-9.0 m/s²` | Raw `az` must reach free-fall unloading to enter trough |
| `TOEOFF_ABORT_RAW_MPS2` | `-3.0 m/s²` | Aborts trough if mid-stance dip bounces back up |
| `TOEOFF_REBOUND_DELTA_MPS2` | `+2.0 m/s²` | Rebound above trough minimum confirms toe-off (back-dated to trough) |
| `SPRINT_RUNNING_ACCEL_GAIN` | `0.12` | Continuous AHRS gravity pull during running (`< 4g`) |
| `GYRO_BIAS_INTEGRAL_GAIN` | `0.03` | Online Mahony gyro-bias estimator (clamped `±0.15 rad/s`) |
