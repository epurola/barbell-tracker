# Metrics & Trace Graph Guide

A practical guide to **what every stat means** in all 5 training modes and **what to look for on the `/trace` chart** (`http://vbt.local/trace`).

---

## Quick Primer: The 3 Signals on `/trace`

| Signal | Unit | What it shows | Best used for |
| :--- | :---: | :--- | :--- |
| **`az`** | `m/s²` | Vertical linear acceleration (gravity removed). `+` = pushing up / landing impact, `-9.81` = pure freefall | **Jump, Hurdle Hops, Sprint, Block Start** |
| **`vz`** | `m/s` | Vertical velocity (integrated from `az`, zeroed during stillness via ZUPT). `+` = moving up, `-` = moving down | **Barbell VBT** |
| **`pz`** | `cm` | Vertical displacement / height change (integrated from `vz`) | **Barbell ROM sanity check** |

> **Tip:** On `/trace`, the gray bar along the very bottom shows when the firmware detected **`Stationary`** (`ZUPT` active). Colored background bands and dots on the curve show the exact millisecond each analyzer switched phases.

---

## 1. Barbell VBT (Velocity-Based Training)

**Mount:** Barbell sleeve / collar (orientation doesn't matter).

### What Each Stat Tells You
| Stat | What it means | How to use it |
| :--- | :--- | :--- |
| **Best Mean Vel (`m/s`)** | Fastest average concentric (lifting) speed in the set | Tracks daily readiness & bar speed at a given load (`~1.0+ m/s` = speed/power, `~0.5–0.75 m/s` = strength, `< 0.4 m/s` = near-max grind) |
| **Set Avg (`m/s`)** | Average concentric speed across all reps in the set | Overall quality of the set |
| **Velocity Loss (`%`)** | How much slower your last rep was compared to your best rep | **10–15%** = explosive power / CNS-friendly; **20%+** = hypertrophy / high fatigue (turns yellow at 10%, red at 20%) |
| **Peak Velocity (`m/s`)** | Highest instantaneous upward speed reached during the lift | Great for explosive lifts (jump squats, clean pulls) |
| **Peak Accel (`m/s²`)** | Maximum upward explosion right out of the bottom | Shows reversal punch / intent |
| **Last ROM (`cm`)** | Vertical distance the bar traveled on the last rep | Confirms consistent depth (squats/bench); min threshold is `10 cm` |
| **Conc / Ecc Time (`ms`)** | Time spent lifting up (`Conc`) vs. lowering down (`Ecc`) | Tracks tempo consistency |

### What to Look For on `/trace` (Default signal: `vz`)
- **Phases:** `Idle` (gray) → `Eccentric` (yellow, `vz < -0.10 m/s`) → `Concentric` (green, `vz > +0.08 m/s`) → back to `Idle` (`vz < +0.05 m/s`).
- **Clean rep shape:** Smooth dip below `0` (lowering), crosses `0` at the bottom, rises smoothly above `0` (lifting), and settles cleanly back to `0.00 m/s` with the gray **Stationary** bar lighting up between reps.
- **Check `pz`:** Peak-to-bottom height should match your actual lift distance (e.g. ~50–70 cm for a squat).
- **Red flags:**
  - `vz` drifting up or down between reps without returning to `0` → pause 0.3s still at the top so ZUPT resets cleanly.
  - `0 REPS` → check if `pz` reached at least `10 cm` or if `vz` crossed both `-0.10` and `+0.08 m/s`.

---

## 2. Standing Jump (CMJ — Countermovement Jump)

**Mount:** Lower back (sacrum) or waist strap.

### What Each Stat Tells You
| Stat | What it means | How to use it |
| :--- | :--- | :--- |
| **Best / Avg Height (`cm`)** | Jump height calculated from flight time: $h = \frac{1}{8} g t_{\text{flight}}^2$ | Classic **CNS readiness** test — a 5–10% drop below baseline signals fatigue |
| **Flight Time (`ms`)** | Exact time spent airborne from takeoff to landing | Raw input for jump height (`500 ms ≈ 30.6 cm`, `600 ms ≈ 44.1 cm`, `700 ms ≈ 60.1 cm`) |
| **Takeoff Vel (`m/s`)** | Upward speed at the moment your toes leave the floor | Directly tied to jump height ($v = \sqrt{2gh}$) |
| **Peak Vel (`m/s`)** | Highest upward velocity reached during push-off | Shows peak concentric power |
| **Per-Jump Table (`J1–J6`)** | Height and `% of Best` for each jump in the set | Spot fatigue across reps (yellow if `< 90%` of best) |

### What to Look For on `/trace` (Default signal: `az`)
- **Phases:** `Idle` → `Propulsion` (yellow, push `+3.0 m/s²`) → `Flight` (blue, freefall `≤ -7.5 m/s²` until landing `≥ -5.0 m/s²`).
- **Clean jump shape:**
  1. Flat `0 m/s²` with **Stationary** bar active (arms the jump).
  2. Dip below `0` (countermovement), then tall positive spike (`+10` to `+25 m/s²`, **Propulsion**).
  3. Sharp drop to a flat shelf near **`-9.8 m/s²`** (**Flight** — pure freefall!).
  4. Huge positive landing spike (`+30` to `+70 m/s²`) right as feet hit the floor.
- **Red flags:**
  - `0 JUMPS` → make sure the gray **Stationary** bar appears for ~0.3s before jumping so the analyzer arms.
  - Flight shelf bounces instead of sitting flat near `-9.8 m/s²` → strap is too loose on the waist.

---

## 3. Hurdle Hops (Plyometric GCT & RSI)

**Mount:** Lower back (sacrum) or waist strap.

### What Each Stat Tells You
| Stat | What it means | How to use it |
| :--- | :--- | :--- |
| **Best / Mean RSI (`m/s`)** | **Reactive Strength Index** = $\text{Jump Height (m)} / \text{Contact Time (s)}$ | Measures ankle/Achilles spring stiffness: `< 1.5` fatigued/slow, `1.5–2.0` solid, `2.0–2.5` strong track athlete, `2.5–3.0+` elite |
| **Min / Mean GCT (`ms`)** | Shortest and average ground contact time between hurdles | Faster = stiffer spring (good plyo hops are typically `140–200 ms`) |
| **Last Height (`cm`) & Flight (`ms`)** | Rebound height and airtime over the last hurdle | Ensures you're actually clearing height, not just doing tiny fast hops |
| **Per-Hop Table (`H1–H10`)** | Individual GCT and RSI for every hurdle in the row | See if stiffness holds steady or breaks down on hurdles 4–6 |

### What to Look For on `/trace` (Default signal: `az`)
- **Phases:** `Idle` → `Approach` (gray, first takeoff `≤ -7.5`) → `Contact` (green, impact `≥ +15.0`) → `Rebound` (blue, toe-off `≤ -7.5`) → chains straight into next `Contact`.
- **Clean hop shape:** Repeating crisp **tall narrow positive spikes** (`Contact`, 120–220 ms wide, peaking `+30` to `+65 m/s²`) separated by clean **flat `-9.8 m/s²` troughs** (`Rebound`, 350–600 ms wide).
- **Red flags:**
  - Contact width > `250 ms` or double-humped positive peak → you're sinking at the knees instead of rebounding stiffly.
  - Missed hop → check if `az` crossed both `+15.0` on landing and `-7.5` in the air.

---

## 4. Sprint Contact + Timing Gates

**Mount:** Lower back (sacrum) or GPS vest upper-back pocket. Works with SpeedLab ESP-NOW gates on **Channel 1**.

### What Each Stat Tells You
| Stat | What it means | How to use it |
| :--- | :--- | :--- |
| **Mean / Min GCT (`ms`)** | Average and fastest ground contact time during the sprint | Shorter GCT at top speed = higher vertical stiffness (elite sprinters: `85–105 ms`; trained athletes: `105–130 ms`) |
| **Mean Flight (`ms`)** | Average time airborne between steps | Longer flight + short GCT = big stride length with high force |
| **Step Freq (`Hz`)** | Steps per second (`1 / (GCT + Flight)`) | Top-speed cadence (typically `4.0–4.8 Hz` in full sprinting) |
| **Asymmetry (`%`)** | Percentage difference between **odd** vs. **even** step contact times | `< 5%` is balanced (green); `> 5%` (yellow) can flag left/right leg imbalance or curve-running lean |
| **Contact Drift (`ms`)** | 2nd half Mean GCT minus 1st half Mean GCT | Positive `+` drift means contacts are getting slower late in the run (speed endurance fatigue) |
| **Gate Splits (`Split 1, 2, Total`)** | Wireless laser gate times (in seconds to `0.001 s`) | True fly times (e.g. 10 m / 20 m / 30 m fly) paired with your exact GCT from the same rep |

### What to Look For on `/trace` (Default signal: `az`)
- **Phases:** `Idle` → `Stance` (green, `az ≥ +10.0 m/s²`) ↔ `Aerial` (blue, `az ≤ -4.5 m/s²`).
- **Clean sprint shape:** Rhythmically spaced, sharp positive spikes (`+30` to `+65 m/s²`, 90–140 ms wide) alternating with clean negative valleys (`-6` to `-10 m/s²`).
- **Red flags:**
  - Deep negative spike (`-15` to `-25 m/s²`) right after a positive peak → **strap/mount bounce** (tighten the strap or use a lighter case).
  - Flat plateau clipped at **`+78 m/s²` (`8 g`)** → extreme heel-strike/impact exceeding `±8 g` sensor range.
  - `0 STEPS` with gates present → needs at least **4 steps** to show sprint metrics (gate splits still display for bench testing).

---

## 5. Block Start + Movement-Triggered Timing Gates

**Mount:** Lower back (sacrum) or GPS vest. Works with 0, 1, or 2+ SpeedLab gates on **Channel 1**.

### What Each Stat Tells You
| Stat | What it means | How to use it |
| :--- | :--- | :--- |
| **`0 → Gate 1` / `0 → Finish` (`s`)** | Time from **exact first body movement (`t0`)** to each timing gate | True **0–10 m / 0–30 m** start times with **no touch-pad needed** — works even with just **1 gate** at 10 m |
| **Peak Drive (`m/s²`)** | Highest 3D linear acceleration burst out of the blocks & first 4 steps | Measures raw horizontal push power (`~10–20+ m/s²` = `1.0–2.0+ G`) |
| **Set Angle (`°`)** | Projection angle of your initial burst out of SET (`0°` = horizontal, `90°` = vertical) | Lower angle = flatter horizontal projection out of the blocks |
| **Steps `S1–S8` GCT (`ms`)** | Ground contact time for each of your first 8 steps (~0–13 m) | Should step down smoothly as you accelerate (e.g. `195 → 165 → 145 → 130 → 115 ms`) |
| **Steps `S1–S8` Drive Angle (`°`)** | Net force production angle on each step ($\text{atan2}(a_z, \sqrt{a_x^2 + a_y^2})$) | Aim for **~25°–45°** on S1–S2 rising gradually through S8. **Too high (`> 60°`)** = popping upright too early; **too low (`< 15°`)** = over-leaning / stumbling |

### What to Look For on `/trace` (Default signal: `az`)
- **Phases:** `Idle` → `Set` (yellow, 300 ms stationary) → `Stance` (green, `t0` triggered at `accel ≥ 4.0 m/s²`) ↔ `Aerial` (blue, toe-off `az ≤ -2.5 m/s²`, touchdown `az ≥ +8.0 m/s²`).
- **Clean block start shape:**
  1. Flat `0 m/s²` with **Stationary** bar → turns yellow (**`Set`**).
  2. Immediate transition to green (**`Stance`**) at first explosion, followed by 4 clean green/blue cycles (`S1–S4`) where each green stance band gets slightly narrower.
  3. After Step 4 completes, the analyzer locks so walking back after the finish line never overwrites your `t0` or `S1–S4`.
- **Red flags:**
  - `NO START` → hold still in **SET** for at least **0.3 s** after calibration so the yellow `Set` band appears.
  - Peak Drive & Gate time appear, but no `S1–S4` table → check `/trace` to see if `az` dipped below `-2.5 m/s²` within `650 ms` of `t0`.
