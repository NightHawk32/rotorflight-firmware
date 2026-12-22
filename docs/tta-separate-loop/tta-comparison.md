# Tail Torque Assist: PR #606 and the separate loop compared

## In short

| | PR #606 | Prototype |
|---|---|---|
| **Concept** | TTA works **through the governor** | TTA is **a loop of its own** |
| **Who controls the main motor?** | Always the governor. TTA changes what it aims for | Either the governor or TTA, never both |
| **New parameters** | **6** | **None** |
| **Do governor gains change TTA?** | Yes | No |
| **What does `gov_tta_limit` limit?** | TTA's input to the governor | The headspeed |
| **Can headspeed drop below the target?** | Yes, with banking: up to −3.4 % for a moment | No: TTA only ever adds throttle |
| **Flown on a real heli?** | Yes | Not yet |

In the simulator, both improve yaw about equally **for the same extra headspeed**. With realistic stick speed, the PR stays about 1.5 % ahead.

Both only change helis with a **motorised tail**. The prototype's TTA loop is used only in the **ELECTRIC** governor mode; its tail motor lead works in every mode, also with TTA off.

## What TTA is for

A motorised tail can push the nose against the main rotor torque, but it cannot pull the other way. To turn in the torque direction, it slows down and lets the torque do the work. Once the tail motor is at idle, it has nothing left to give.

TTA then speeds up the main motor for a moment. That creates more torque, so the heli turns faster or stops sooner. The price is extra headspeed.

## The difference

![Schematic of both approaches](tta-schematic.svg)

Think of the governor as cruise control.

- **PR #606** shows the cruise control a speed that is too low, so it accelerates. How hard it accelerates depends on how the cruise control is tuned, and it keeps trying to get back to the set speed.
- **The prototype** puts a foot on the accelerator and pauses the cruise control. When the foot comes off, the cruise control takes over at the current speed and slowly returns to the set speed.

## Parameters: six new ones or none

**The prototype needs no new parameters.** It uses the TTA settings that already exist:

| Existing setting | What it does in the prototype |
|---|---|
| `gov_tta_gain` | How strongly TTA adds throttle. 0 turns TTA off |
| `gov_tta_limit` | How far the headspeed may rise above the target, in % |
| `gov_tta_filter` | Smooths the TTA demand, as before |

PR #606 keeps these three and adds six:

| New setting in PR #606 | What it is for | Why the prototype doesn't need it |
|---|---|---|
| `gov_tta_threshold` | Start TTA before the tail reaches idle | No measurable gain on its own in the simulator |
| `gov_use_tta_banking` | Hold the extra headspeed for a while | The governor is paused during TTA, so it doesn't fight the extra headspeed |
| `gov_tta_bank_limit` | Maximum headspeed to hold | `gov_tta_limit` already limits the headspeed |
| `gov_tta_bank_rate` | How fast to give it back | The governor returns at its normal tracking rate |
| `gov_tta_bank_release` | When to drop it to help the tail | Tried in the prototype: no gain, so left out |
| `tail_motor_lead` | Lower the tail motor command early | Built in with a fixed 15 ms |

So the pilot still tunes two values: strength and maximum headspeed. The CLI, the configurator, MSP and the stored settings stay as they are.

Two things to know:

- **No new parameters does not mean no retuning.** `gov_tta_limit` now really limits the headspeed, so existing values must be checked. Start at 10.
- **Some values are fixed in the code**, such as the 15 ms lead. They were tuned on one simulated heli. If flights show that they don't suit every heli, one of them may still have to become a setting.

## What happens during a fast turn

| | PR #606 | Prototype |
|---|---|---|
| **1. Start** | When the tail is asked to go below idle, or earlier with `gov_tta_threshold` | When the tail is asked to go below idle |
| **2. Assist** | Added to the governor's speed error. P turns it into throttle, and I also reacts to it | Added to the throttle directly. The governor is held |
| **3. Limit** | Limits the TTA part of the speed error, not the headspeed | Fades the assist out as the headspeed gets close to the limit. The peak can end up slightly above it |
| **4. End** | The governor pulls the headspeed back at once. With banking on, it is held and given back step by step | The governor continues from the current headspeed and returns it at the normal tracking rate |

In the prototype, the governor can always ask for more throttle than TTA. TTA can therefore never pull the headspeed below the target.

## How they compare

Simulator results on a Stratos 200 model at 3600 rpm with full-stick yaw moves and `gov_tta_limit = 20`. *Yaw error* adds up how far the heli is from the commanded yaw movement over all moves; lower is better.

| | Yaw error | Peak headspeed |
|---|---|---|
| TTA off | 776° | +0.3 % |
| Master today | 709° | +25 % |
| PR #606, new features off | 697° | +23 % |
| PR #606, new features on¹ | 649° | +34 % |
| **Prototype** | **678°** | **+21 %** |
| **Prototype, limit 40** | **643°** | **+39 %** |

¹ Threshold 110, banking on, tail lead 30 ms.

*These runs use instant stick steps and the prototype without the tail motor lead.*

With its new features on, the PR looks better than the prototype at the same setting, but it also uses more headspeed. At a similar peak the two are about level.

**Influence of the governor gain.** Only `gov_gain` was changed:

| `gov_gain` | PR #606, limit 60, new features on | Prototype, limit 20 |
|---|---|---|
| 25 | +61 % | +20.8 % |
| 50 | +50 % | +20.7 % |
| 100 | +40 % | +20.9 % |

The limits differ, so compare how much each column changes, not the two columns with each other.

**Where the prototype revs higher.** It uses the limit it is given, so a high limit has more effect than before. With `gov_tta_limit = 60`:

| Peak headspeed | Master | PR #606 | Prototype |
|---|---|---|---|
| Full-stick yaw moves | +30 % | +50 %¹ | +59 % |
| Fast collective pumping | +22 % | +29 %¹ | +54 % |
| Bench without blades, full yaw | +35 % | +33 %² | +64 % |

² New features off.

**Same as master in the simulator:** TTA off, pitch tails and DIRECT mode with the prototype, before the tail motor lead was added. With the lead, only pitch tails stay exactly as they were. Hover with vibration was steady too.

## Closing the early-help gap

PR #606 can start earlier and drives the tail motor ahead of time. Two ways to give the prototype the same were tried. These runs use stick moves of 0.2 s instead of instant steps, because instant steps leave no room to be early. Their yaw errors are therefore higher than in the table above and cannot be compared with it.

| | Yaw error | Peak headspeed |
|---|---|---|
| Prototype, limit 20 | 863° | +21 % |
| **With tail motor lead, 15 ms** | **845°** | **+21 %** |
| With prediction, 60 ms | 842° | +23 % |
| PR #606, limit 20, new features off | 869° | +22 % |
| PR #606, limit 20, only early start on | 870° | +22 % |
| | | |
| Prototype, limit 34 | 832° | +34 % |
| **With tail motor lead, limit 34** | **818°** | **+34 %** |
| PR #606, limit 20, all new features on | 807° | +33 % |

- **Tail motor lead: added.** The tail motor spins down more slowly than it spins up, so a fast falling command is lowered a little early. It gives about 2 % less yaw error at limit 20 without extra headspeed. Hover with vibration and the bench run did not change. One move got worse: the stop after a short flick in one direction has about 3 % more yaw error (146° to 152°).
- **Prediction: dropped.** Starting TTA when the tail is *about to* reach idle helped by 1 to 2 % at the same headspeed. But it started TTA for no reason in every hover with vibration, with up to 4 % extra headspeed.
- **Early start in PR #606** made no measurable difference on its own.

At the same peak headspeed, the gap to the full PR #606 shrinks from about 3 % to about 1.5 %.

The lead is a commit of its own and works without TTA too (949° to 927° with TTA off). It therefore changes **every** motorised tail, not only helis that use TTA.

## Headspeed below the target

PR #606 can pull the headspeed below the target, but only with banking on. When the tail needs more thrust, banking releases the extra headspeed by cutting main throttle, so the slowing rotor helps the tail. The cut is meant to stop at the target, but:

- **The cut bypasses the P limit.** It is added after the governor's P limit (`gov_p_limit`), so that limit doesn't bound it.
- **The I term keeps it going.** The governor's I term also integrates the cut, so some of it stays after the release ends.
- **The headspeed reading lags.** The governor only stops cutting once the measured headspeed has come down, which is too late.

Lowest headspeed below the target in the simulator:

| | Master | PR #606, banking off | PR #606, banking on | Prototype |
|---|---|---|---|---|
| Yaw moves | −1.0 % | −0.4 % | −1.4 % | −0.3 % |
| Long full-stick yaw, then reversed | −0.3 % | — | −2.5 % | −0.3 % |
| Same, `gov_gain` 100 | — | — | **−3.4 %** | — |
| Fast collective pumping | −3.8 % | — | −4.9 % | −2.0 % |

The drops last at most a tenth of a second, so the risk is probably low. It is largest with a stiff governor tune.

**The prototype can't do this.** TTA only ever adds throttle to what the governor wants, so it can't take the headspeed below the governor's target.

**Banking in the prototype was tried and left out.** The release was built the same way as TTA, but mirrored: the governor is held, throttle is cut while the tail demand is near full throttle, and only headspeed above the requested headspeed is given back. It needed no new setting, and it never took the headspeed below the target. But at every release point tried (95 %, 80 %, 65 % and 50 % tail throttle), yaw error stayed at 841–848°, against 845° without it. The prototype already keeps the extra headspeed after TTA and returns it slowly, which is the useful half of banking. The code is kept as `banking-experiment.patch`.

## Pros and cons

### PR #606

**Pros**
- Flown on real helis, with logs.
- Can start before the tail reaches idle. The simulator showed no measurable gain from this alone.
- Banking can use the slowing rotor to help the tail in the other direction. In the prototype, the same release gave no measurable gain.
- Tail motor lead, adjustable to the motor and ESC. The prototype has a fixed one.
- Its settings can already be read and written over MSP.

**Cons**
- Six new settings, and several of them affect each other.
- Changing a governor gain also changes TTA, so the two cannot be tuned separately.
- No real headspeed limit.
- At full yaw, the inertia precomp still gets into TTA with the wrong sign. This is a small fix.
- Changes the stored settings, so upgrading from a 4.7 development build resets the configuration.

### Prototype

**Pros**
- **No new parameters**: `gov_tta_gain` sets the strength and `gov_tta_limit` the maximum headspeed.
- TTA and governor can be tuned separately.
- The limit is close to the real peak: +21 % at 20, +39 % at 40, +59 % at 60.
- The inertia precomp problem is already fixed.
- No change to stored settings or MSP, so nothing is reset.

**Cons**
- Never flown. All results come from one simulated heli.
- Existing TTA tunes must be checked again. A limit of 60 gives much more headspeed than on master.
- No banking. With everything switched on, the PR is still about 1.5 % better in yaw at the same peak headspeed.
- The tail motor lead has a fixed 15 ms and changes every motorised tail, also without TTA.
- Three TTA values are fixed in the code and were only tuned in the simulator: how far it looks ahead, how fast it fades out, and how much demand it needs when the heli seems to be landed.
- It changes how the governor hands over throttle. That needs very careful testing.

## Recommendation

Continue with the separate loop and the tail motor lead taken from PR #606. The lead stays in the same branch as its own commit. It affects every motorised tail, so test it with TTA off as well. Leave banking out: in the prototype it brought no gain, and in PR #606 it is what lets the headspeed dip below the target.

Before anyone decides, the prototype has to fly:

1. Bench without blades, at low headspeed: first with TTA off to check the tail motor lead alone, then with `gov_tta_limit` at 10.
2. Hover and gentle yaw stops, first with TTA off, then with the limit at 10 to 20. Check the log for steps in throttle when TTA starts and ends.
3. Full-stick yaw moves, raising the limit in small steps and staying within the safe headspeed of blades and head.
4. The same flights with PR #606, on the same heli and with the same peak headspeed.

## What the simulator cannot tell

- The tail model was fitted in hover. Fast manoeuvres are less certain.
- The 12–17 Hz oscillation seen on a real bench does not appear in the simulator, with either version.
- Use the numbers to compare the versions, not to predict flight values.

*Versions: PR #606 at `87af9302`, tested against its base `fab31f5b92`. Prototype: branch `feature/tta-separate-loop`, based on master `05ae0de910`. Raw results: `results.txt`, `results-prototype.txt` and `results-early-help.txt`. Experiments that were left out: `banking-experiment.patch` and `early-help-experiment.patch`.*
