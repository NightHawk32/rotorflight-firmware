# Tail Torque Assist: PR #606 and the separate loop compared

## In short

| | PR #606 | Separate loop |
|---|---|---|
| **Concept** | TTA works **through the governor** | TTA is **a loop of its own** |
| **Who controls the main motor?** | Always the governor. TTA changes what it aims for | Either the governor or TTA, never both |
| **New settings** | 6 | 5: threshold and banking. The tail motor lead is fixed |
| **Do governor gains change TTA?** | Yes | No |
| **What does `gov_tta_limit` limit?** | TTA's input to the governor | The headspeed |
| **Yaw error, simulator** | **About 5 % lower** at the same peak headspeed | |
| **Headspeed below the target** | Up to −5 % for a moment, with banking | Smaller dips |
| **Overspeed on the bench without blades** | **+37 %**, like master | +66 % |
| **Flown on a real heli?** | Yes | Not yet |

**The separate loop does not match PR #606, also with threshold and banking added.** The two features barely help it, and the PR is ahead even with its own new features switched off.

Both only change helis with a **motorised tail**. The separate TTA loop is used only in the **ELECTRIC** governor mode; its tail motor lead works in every mode, also with TTA off.

## What TTA is for

A motorised tail can push the nose against the main rotor torque, but it cannot pull the other way. To turn in the torque direction, it slows down and lets the torque do the work. Once the tail motor is at idle, it has nothing left to give.

TTA then speeds up the main motor for a moment. That creates more torque, so the heli turns faster or stops sooner. The price is extra headspeed.

## The difference

![Schematic of both approaches](tta-schematic.svg)

Think of the governor as cruise control.

- **PR #606** shows the cruise control a speed that is too low, so it accelerates. How hard it accelerates depends on how the cruise control is tuned.
- **The separate loop** puts a foot on the accelerator and pauses the cruise control. When the foot comes off, the cruise control takes over at the current speed and slowly returns to the set speed.

The schematic does not draw the banking of the separate loop.

## Settings

| Setting | What it does in the separate loop | Default |
|---|---|---|
| `gov_tta_gain` | How strongly TTA adds throttle. 0 turns TTA off | existing |
| `gov_tta_limit` | How far the headspeed may rise above the target, in % | existing |
| `gov_tta_filter` | Smooths the TTA demand | existing |
| `gov_tta_threshold` | Start TTA before the tail reaches idle | 0 (off) |
| `gov_use_tta_banking` | Hold the headspeed that TTA added | OFF |
| `gov_tta_bank_limit` | Most headspeed to hold, in % | 10 |
| `gov_tta_bank_rate` | How fast to give it back | 20 |
| `gov_tta_bank_release` | Tail demand at which to cut throttle and drop the bank | 50 |

The names and ranges are those of PR #606. PR #606 also has `tail_motor_lead`, which is fixed at 15 ms here.

The five new settings are in the CLI only, not yet in MSP or the configurator. They change the stored PID profile, so upgrading from a 4.7 development build **resets the configuration**.

`gov_tta_limit` now really limits the headspeed, so existing values must be checked. Start at 10.

## How threshold and banking work here

- **Threshold:** same meaning as in PR #606.
- **Bank:** only headspeed gained **while TTA adds throttle** is counted. The PR banks any headspeed above the requested value, so a very small TTA can create a full bank.
- **Wind-down:** as in the PR, the bank is held while yaw is commanded hard in the torque direction, and given back as the stick returns.
- **Release:** the governor is held, throttle is cut and the bank is dropped. Only headspeed above the requested value is given back. In the PR, the cut goes through the governor, where it can pull the headspeed below the target.

## Results

Simulator, Stratos 200 model at 3600 rpm, tail motor fitted to flight logs of an S2. `gov_tta_limit = 20`, threshold 110, banking on with default bank settings, tail lead 15 ms on both sides. *Yaw error* is the integral of the difference between commanded and actual yaw rate; lower is better.

| | Yaw error, moves | Yaw error, pirouettes and flicks | Peak headspeed | Lowest, pirouettes |
|---|---|---|---|---|
| Master | 1743° | 2744° | +22 % | −1.1 % |
| Separate loop, without the new features | 1690° | 2646° | +21 % | −0.7 % |
| Separate loop, threshold only | 1686° | 2622° | +21 % | −0.8 % |
| Separate loop, banking only | 1701° | 2632° | +21 % | −0.3 % |
| **Separate loop, both** | **1687°** | **2616°** | **+21 %** | −0.4 % |
| PR #606, new features off | 1611° | 2570° | +22 % | −0.7 % |
| PR #606, threshold only | 1603° | 2562° | +22 % | −0.6 % |
| PR #606, banking only | 1586° | 2470° | +33 % | −2.5 % |
| **PR #606, both** | **1571°** | **2457°** | **+33 %** | −2.1 % |

At the **same peak headspeed** (+30 %):

| | Yaw error, moves | Yaw error, pirouettes and flicks |
|---|---|---|
| Separate loop, limit 30 | 1649° | 2575° |
| PR #606, limit 20 | **1571°** | **2457°** |

With limit 40 the separate loop reaches +39 % and is still behind (1632°, 2553°).

**What threshold and banking bring:** 0.2 to 1.5 % in the separate loop, 2.5 to 4.5 % in PR #606.

**Ruled out as the reason:**

- A release up to 8 times stronger. It doubled the throttle cut and did not change the yaw error.
- Banking any headspeed above the requested value, as the PR does. No difference.

The likely reason is that in PR #606 the governor keeps working (P, FF and I) during TTA and the release, which the separate loop removes on purpose. **This is not proven.**

**Tail motor lead:** with the slow fitted tail, raising the PR's lead from 15 to 60 ms lowers its yaw error by another 3 to 4 %. The fixed 15 ms here is too small for such a tail and should become a setting.

## Headspeed

| | Master | PR #606, both features | Separate loop, both features |
|---|---|---|---|
| Fast collective pumping, peak | +16 % | +29 % | +20 % |
| Fast collective pumping, lowest | −2.0 % | −4.8 % | −2.0 % |
| Long full-stick yaw, peak | +24 % | +31 % | +21 % |
| Long full-stick yaw, lowest | −0.4 % | −2.6 % | −0.1 % |
| **Bench without blades, peak** | +37 % | +37 % | **+66 %** |
| Hover with vibration, peak | +0.3 % | +0.3 % | +0.3 % |

The bench overspeed is the main safety drawback of the separate loop. It was the same before threshold and banking were added.

## Pros and cons

### PR #606

**Pros**
- Better yaw in the simulator, at the same peak headspeed.
- Flown on real helis, with logs.
- Tail motor lead adjustable to the motor and ESC.
- Its settings can be read and written over MSP.
- Much lower overspeed on the bench.

**Cons**
- A very small TTA can create a full bank.
- The release can pull the headspeed below the target.
- A clamp-order bug lets the TTA demand exceed its maximum.
- Changing a governor gain also changes TTA.
- No real headspeed limit.

### Separate loop

**Pros**
- TTA and governor can be tuned separately.
- `gov_tta_limit` is close to the real peak in flight-like runs.
- Headspeed stays closer to the target.

**Cons**
- Never flown. All results come from one simulated heli.
- About 5 % more yaw error than PR #606.
- +66 % on the bench without blades.
- Existing TTA tunes must be checked again.
- The tail motor lead is fixed and changes every motorised tail, also without TTA.
- Some values are fixed in the code and were only tuned in the simulator.
- It changes how the governor hands over throttle. That needs very careful testing.

## Recommendation

**Do not pursue the separate loop as a replacement.** Support PR #606, with fixes for:

1. the order of the clamps on the TTA demand,
2. the full bank from a very small TTA,
3. the headspeed dips during the release.

If a separate TTA loop is still wanted, the price is weaker yaw and much higher bench overspeed. In return it gives a predictable headspeed limit and tuning that does not depend on the governor gains.

## What the simulator cannot tell

- It shows smaller banking gains than real flight logs do. Use the numbers to rank the versions, not to predict flight values.
- The tail model is fitted to one tail motor, the frame is a Stratos 200.
- The 12–17 Hz oscillation seen on a real bench does not appear.

## Earlier correction

An earlier version of this document said banking brings no gain and should be left out. That was based on trying only the release half of banking in the separate loop (`banking-experiment.patch`). In PR #606, banking does improve the simulated yaw error.

*Versions: PR #606 at `87af9302`, tested against its base `fab31f5b92`. Separate loop: branch `feature/tta-separate-loop`, based on master `05ae0de910`. Raw results of this comparison: `results-banking.txt`; `fit_` rows use the fitted tail, `lin_` rows the simulator's linear tail, `exp` rows temporary builds that are not in the branch. Earlier runs: `results.txt`, `results-prototype.txt` and `results-early-help.txt`. Experiment left out: `early-help-experiment.patch`.*
