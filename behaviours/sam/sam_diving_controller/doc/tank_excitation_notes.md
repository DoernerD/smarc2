# Excitation runs with the real SAM in the KTH tank: notes

Written 2026-12-10 after running the same set in the Unity sim (handoff 04).
Tools: `scripts/excitation_runner.py` with `config/excitation_sam.yaml`, then
`python3 -m smarc_modelling.sysid.identify <run dir>`. Times below are the
sim's; expect the tank to take two to four times longer because every reset is
by hand.

## Before the session

1. **Signs.** `platform_sam.yaml` has every sign at 0. The runner refuses to
   start until they are set. Run `tv_sign_check.py` and
   `platform_sign_check.py` first (about 15 min).
2. **Frames and walls.**
   - `smarc/odom` and the TF `odom -> <world_prefix>mocap` must exist; the
     runner and the wall guard use them.
   - Check `walls` in `platform_sam.yaml` against the real tank.
   - The guard uses a 0.5 m margin in `excitation_sam.yaml`. In the sim it
     used 0.3 m.
3. **Trim.**
   - Find the VBS setting that holds depth and the LCG setting that holds
     level pitch.
   - Write them into `neutral_actuators` (platform file) and `neutral`
     (excitation file).
   - The static runs then centre on them.
4. **Dry run.** Run `excitation_runner.py config/excitation_sam.yaml --dry-run`.
   It prints every command and duration.

## What to record

The runner records both of these per manoeuvre (`<name>/bag`, `<name>/data.csv`):

- **The bag:** the topics in `bag_topics`.
- **The CSV:** commands, feedback, and the state in the mocap frame.

Add to `bag_topics`:

- **The mocap pose topic** of the tank system. It is the ground truth the fits
  use, through `smarc/odom` and the TF.
- **Any vehicle-side thruster or servo topic** that exists, even if it is not
  feedback.

Thruster and thrust-vector feedback do not exist on the vehicle. The fits
therefore use the **commanded** RPM and angles. Any lag in the real
propellers or servos will end up in the identified damping and thrust values.

By hand, per run: start time, anything that touched the vehicle (tether,
diver, wall), and whether the start was at rest. Video of the tank helps
explain odd runs later.

## Manoeuvres, durations, space

| Group | Runs (val.) | Sim time per run incl. reset | Space needed | What it identifies |
|---|---|---|---|---|
| Static VBS holds (VBS 0..100 at trim LCG) | 10 (2) | 76 s | water column 0.4 → 2.3 m (sinking) or 2.0 → surface (rising); 1.6–2 m vertical | neutral VBS, heave damping, pitch effect of VBS |
| Static LCG holds (0/25/50/75/100) | 8 (1) | 66 s | stationary, mid-depth | CG height, level-trim LCG |
| Surge steps (250/450/700 fwd, 250/500 rev) + coast | 8 (2) | 56 s | 6–7 m straight along x, plus 1.5 m to coast out | thrust divisors, surge damping |
| Rudder steps at speed (2/4/7 deg, both signs) | 10 (2) | 43 s | 2 m run-up along x, then a turning circle (sim: radius 2.4 m at 7 deg and 450 rpm; full rudder reached the side wall after about 130 deg of turn) | yaw and sway damping |
| Pivots from rest (full rudder; alternating fwd/rev) | 4 (1) | 53 s | about 4 m circle around the centre | yaw at low speed |
| Stern-plane steps at speed (3/7 deg, both signs) | 6 (2) | 40 s | 2 m run-up + 4 m, ±0.5 m depth | pitch damping, stern authority |
| Actuator steps (VBS, LCG, TV, RPM) | 4 | 44 s | stationary (RPM steps move ~1 m) | actuator rates and lags |

Sim total: 50 runs, 47 min. Of that, resets took about 15 s each.

## Order that minimises tank time

Group runs by where they start and end, so that one run's end is the next
run's start and the vehicle is repositioned as rarely as possible.

1. **Actuator steps, vehicle held or tethered at mid-depth.**
   - VBS and LCG steps first: they double as the check that the feedback
     works.
   - TV steps by eye: there is no feedback.
2. **LCG holds, at one spot at mid-depth.**
   - Each hold starts where the last ended.
   - Re-level by hand only if the vehicle drifts.
3. **VBS holds, alternating above and below neutral.**
   - A sinking run ends deep, which is the start of the next rising run, and
     the reverse.
   - Pair them: 60/40, 70/30, 85/20, 100/0.
   - This halves the repositioning.
4. **Surge, alternating forward and reverse.**
   - A forward run ends at the east end, which is the start of a reverse run.
   - Pair them: 450/500, 700/250, 250/350.
5. **Stern steps at speed.** They start at the west end, like the surge runs.
6. **Rudder steps at speed, then pivots.**
   - These leave the vehicle anywhere, so each needs a reposition.
   - Do them last, so that a short session still has the statics and surge.

## What must be supervised by hand

- **Every reset.** The runner prints the start pose and waits for Enter. The
  vehicle must be at the pose, at rest, with actuators at neutral. Nothing
  checks that in the tank.
- **The wall guard.** It relies on the pose estimate. Keep a hand on the stop
  (Ctrl-C ends the runner; the vehicle should zero the propellers when
  commands stop, so check its timeout behaviour first) and watch the tether.
- **VBS near the surface and near the floor.**
  - The depth limits are `guard.z_min` and `guard.z_max`; the hull ends are
    checked, not the centre.
  - Gravel and a sloping floor are not in the wall model.
- **Battery level.** Thrust per RPM drops with voltage. Note the voltage per
  run, or keep the session short.
- **Do not run the controller at the same time.** It publishes the same
  command topics.

## If time is short

Drop, in this order:

1. repeats (`repeat_levels`, `repeat_amplitudes`);
2. TV actuator steps (no feedback anyway);
3. rudder 2 deg (left the tank before turning much in the sim);
4. pitch 3 deg;
5. surge 250 forward;
6. VBS 40 and 60 (slow, about 110 s each).

Keep one validation run per group if at all possible. Without them, fit
quality cannot be judged.

Minimum useful set, about 20 runs:

- LCG 0/50/100;
- VBS 20/85;
- surge 450 forward, 700 forward, 500 reverse;
- rudder ±7 and ±4 at speed;
- alternating pivot, one side;
- stern ±7;
- VBS and LCG actuator steps;
- one validation run each: surge 350, rudder 5.5, VBS 55.

## Afterwards

```bash
python3 -m smarc_modelling.sysid.identify <run dir> --out <run dir>/identification
python3 -m smarc_modelling.sysid.report <run dir>/identification
cp <run dir>/identification/sam_identified.yaml \
   ~/dev/smarc_modelling/src/smarc_modelling/vehicles/params/sam_sam.yaml   # then platform_sam.yaml: model_params: sam
```
