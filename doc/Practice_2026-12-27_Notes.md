# Practice notes, 2026-12-27

From the driver hub video `26-27 Season\start1nocheckweak.mp4` (Match4Start1NoCheckWeak, Blue, park P3).
Telemetry was read every 0.2 s of video, so step times are good to about ±0.15 s.
Times are the match clock shown on the screen.

## 1. Step timing

| Step | What | Start (s) | Time used (s) |
|---|---|---|---|
| 1 | S1 shot (spin-up + gate) | 0.0 | 3.05 |
| 2 | S1 -> F2A | 3.05 | 2.8 |
| 3 | bar down wait | 5.85 | 0.5 |
| 4 | drive into Flower 2 (STALL at 933 ms) | 6.35 | 1.05 |
| 5 | back off | 7.4 | 0.25 |
| 6 | bar cycling | 7.65 | 1.55 |
| 8 | leave Flower 2 | 9.2 | 0.75 |
| 9 | -> V1 (Pinpoint dropout at 10.3-10.5) | 9.95 | 1.8 |
| 10 | V1 -> SHF1 | 11.75 | 1.5 |
| 11 | hive check | 13.25 | 0.25 |
| 12 | SHF1 shot | 13.5 | 2.3 |
| 16 | SHF1 -> F1A | 15.8 | 0.8 |
| 17 | bar down wait | 16.6 | 0.5 |
| 18 | drive into Flower 1 (STALL at 1057 ms) | 17.1 | 1.25 |
| 19 | back off | 18.35 | 0.3 |
| 20 | bar cycling | 18.65 | 1.5 |
| 21 | shot back-off | 20.15 | 0.3 |
| 22 | turn to 103.5 deg | 20.45 | 1.0 |
| 23 | hive check | 21.45 | 0.25 |
| 24 | after-gather shot (with camera turn) | 21.7 | 2.8 |
| 25 | leave Flower 1 | 24.5 | 0.5 |
| 40 | -> P3 park | 25.0 | 1.9 |
| 41 | parked, idle | 26.9 | 3.1 spare |

## 2. Waypoint accuracy (full stops)

| Point | Target | Actual | Position error | Heading error | Tolerance |
|---|---|---|---|---|---|
| S1 (start) | -9.5, -62, -90 | -9.50, -62.00, -90.01 | 0.0 in | 0.0 deg | - |
| F2A | -48, -22, 180 | -47.91, -22.07, -179.63 | 0.12 in | +0.37 deg | 0.5 in / 1.5 deg |
| SHF1 | -22, 56, 103.5 | -22.39, 55.77, 103.34 | 0.45 in | -0.16 deg | 1.0 in / 1.5 deg |
| F1A | -22, 47, 90 | -21.89, 47.15, 89.56 | 0.19 in | -0.44 deg | 0.5 in / 1.5 deg |
| P3 | -57.5, 51.5, 90 | -57.20, 51.60, 89.63 | 0.32 in | -0.37 deg | 1.0 in / 1.5 deg |

- SHF1 overshot to Y 56.40, then settled back.
- Flower 1 drive-in ended 1.6 deg off square (heading 91.6).
- Back-offs go farther than commanded (the robot coasts):
  - step 19: 0.25 in commanded, 0.9 in moved
  - step 21: 1.0 in commanded, 1.2 in moved, plus 0.45 in more during the turn (ended at Y 53.4)
- The after-gather shot spot (Y ~53.9) is ~2 in farther from Flower 1 than the SHF1 spot (Y 55.8).

## 3. Aiming

| Shot | Heading | Camera | Result |
|---|---|---|---|
| S1 | -90.01 | turn 1.7, 38.1 in (Pinpoint 36.3) | no turn (under the 2 deg minimum): shot 1.7 deg off |
| SHF1 | 103.31 | turn -1.7, 34.2 in (Pinpoint 31.2) | no turn: shot 1.7 deg off |
| After gather | 102.83 (preset turn 0.67 short) | turn -2.4, 32.0 in (Pinpoint 29.1) | turned to 101.08, 0.66 deg short of the camera target 100.42 |

- The camera reads 1.8 - 3.0 in longer than the Pinpoint at every spot (same gap as before).

## 4. Shots by sound

- After-gather volley: 4 launches within 0.75 s. The gate stayed open ~1.4 s after the last ball.
- Driver's ear: 4 balls within 1.5 s, gate takes 0.25 - 0.5 s to open.
- Gate open time changed 2250 -> 2000 ms.

## 5. Clock limits (watch timers)

Match4Start1NoCheckWeak / Match4Start1Weak: `LAST_SHOT_LATEST_SEC = 23.0` (Flower 1 gather done by this, or park with the pollen).

Measured from "gather done" to "parked" (steps 21-25, 40):
0.3 + 1.0 + 0.25 + 2.8 + 0.5 + 1.9 = **6.75 s** with the old gate time, **~6.5 s** with 2000 ms.

- Park P3: 23.0 + 6.5 = 29.5 s. Fits, 0.5 s margin. The 23.0 estimate matches the measurement.
- Park P2 (-57, 19, heading -90): longer drive and a 180 deg turn, not measured. Probably ~0.5 - 1 s more than P3,
  so 23.0 may not leave enough time with P2.
- Slow cases are not in this run: hive check up to 1.0 s, camera look up to 0.4 s, camera turn up to 1.5 s,
  RPM wait up to 1.0 s.
- In this run the gather was done at 20.15 s, so the limit was not close.

### Move-time model (from this run, about ±0.3 s)

- Driving: ~24 in/s, so move time ~ distance / 24.
- Full stop at the end: add ~0.6 s to settle.
- Check: S1 -> F2A (55.5 in) predicts 2.9 s, measured 2.8. The shorter moves predict 0.2 - 0.7 s more than
  measured, so the model is on the safe side.
- Fixed action times (measured):
  - later camera shot: 2.55 s (with the 2000 ms gate)
  - hive check: 0.25 s
  - bar down: 0.5 s
  - flower drive-in: 1.05 - 1.25 s
  - back-off: 0.3 s
  - bar cycling: 1.55 s
  - leave flower: 0.5 - 0.75 s
  - turn to the Flower 1 shot heading: 1.0 s

### Limits set 12-27: 30 s - 0.5 s margin - time still needed

| Auto | Limit | Was | Still needed | Now |
|---|---|---|---|---|
| Start1Weak, Start1NoCheckWeak | LAST_SHOT_LATEST_SEC_P3 | 23.0 | 6.5 s (measured) | 23.0 |
| Start1Weak, Start1NoCheckWeak | LAST_SHOT_LATEST_SEC_P2 (new) | 23.0 | ~7.2 s | 22.3 |
| Start1Strong | HIVE_WAIT_UNTIL_SEC | 23.0 | ~6.9 s (hive check, shot, P2P, park P2) | 22.6 |
| Start1Strong | FLOWER2_LATEST_START_SEC | 22.0 | ~8.6 s (F2A, Flower 2, leave, park P2) | 20.9 |
| Start1Strong | SECOND_SHOT_LATEST_SEC | 21.0 | ~9.6 s (leave, SH2, shot, P2P, park P2) | 20.0 |

- Start1Avg and Start3AvgStrong have no clock limits.
- Not measured yet: P2 park, garden moves, Start1Strong in general. Re-check from the next videos.
- The 0.5 s margin covers normal variation, not worst cases.

## 6. Possible time savings

1. 3.1 s unused at the end of this run.
2. Gate open time (done: 2250 -> 2000; maybe ~1700 later).
3. Turn to the Flower 1 shot heading (step 22): 1.0 s for ~13 deg.
4. Bar down waits (steps 3, 17): 0.5 s each; the bar could start down during the approach.
5. CAMERA_MIN_CORRECTION_DEGREES 2.0 -> ~1.5 would fix the two 1.7 deg shots (costs ~0.3 - 0.5 s each).

## 7. Code changes 12-27 (committed 12-27, not robot tested; 12-28 changes in section 10)

1. `shf1YInches` 53.5 -> 56.0 (intake end was ~4 in from Flower 1; now ~1.5 in).
2. `RPM_TOLERANCE` 20 -> 35 (launchers settle ~25 RPM high; TeleOp green LED rarely solid). Also used by the autos.
3. After the Flower 1 gather the intake keeps running until the gate opens (4th pollen wasn't over the wall).
   Start1Weak, Start1NoCheckWeak, Start3AvgStrong; `runShot` turns the intake off.
4. Auto telemetry rework: every line is live or names its step.
   - Live: RPM Distance (cam/pp), Tags NOW, RPM NOW (READY / not ready), Shot NOW (phase, and why camera pictures were not used)
   - History: Last hive check (LOOKING / UP / DOWN), Last flower drive-in, Shot 1..n (aim, gate RPM OK or TIMEOUT, distance used, RPM)
5. `SHOOT_GATE_OPEN_MS` 2250 -> 2000.
6. Clock limits recalculated (section 5): Start1Strong 22.6 / 20.9 / 20.0. Start1Weak and Start1NoCheckWeak now
   use a separate limit for each park choice (P3 23.0, P2 22.3).
7. RPM offsets raised for the Limelight fix (pollen 2346.53 -> 2355.86, nectar 2570 -> 2579.0). Only correct
   together with the Limelight Yaw 2.5 / Forward -0.1835 change and the tape removed:
   `26-27 Season\Limelight_Yaw_Distance_Fix_2026-12-27.md`.

## 8. Open items

- Pinpoint dropout at 10.3 s ("Error communicating with I2C device 'pinpoint'"): check the cable.
- Camera vs Pinpoint gap (~2 - 3 in): CAD fmap and new calibration test.
- P2 park timing vs LAST_SHOT_LATEST_SEC.

## 9. Shooter RPM: second video (Match4Start1Avg, earlier run, before the distance fix)

Steady RPM error, robot still (smoothed RPMActual vs RPMcommand):

| Run | Battery shown | Steady error |
|---|---|---|
| Start1Avg (earlier) | 12.2 V | about -3 (range -10 to +5) |
| Start1NoCheckWeak (later) | 11.9 - 12.1 V | about +15 (range -7 to +32) |

- Same P 300 / F 12.8, but ~18 RPM apart, and the higher-voltage run was the slower one, so this is
  not just F or battery voltage (motor temperature, friction, battery condition all vary run to run).
- Do NOT just lower F to 11: it would fix the later run and push a run like the earlier one to ~-15.
- Overshoot after a volley shows in both runs (+10 to +39 smoothed, probably more raw). It is the wheel
  surging when the ball load drops away, not F. An I term would likely make it worse.
- RPM_TOLERANCE 35 covers both runs. Keep it.

Idea for later (not coded, SHELVED 12-28): slow RPM trim in our own code. Only while the wheel is steady and no balls
are feeding, nudge the commanded velocity by the measured error, limited to about +/-40 RPM, frozen
during volleys. It is really a gated I term, and it needs a few seconds to learn, so it can't help the
S1 volley (see section 10).

Other things seen in the second video:
- Bad Pinpoint reading got through at 14.9 s: X -2.96, Y -19.5, heading -75 (robot was near -47, -20).
  Next frame was normal, dropouts stayed 0. The dropout check only catches all-zero readings. A jump
  check (reject a pose that moves more than ~6 in in one loop) would catch this.
- Camera vs geometry: S1 2.9 deg clockwise, 38.4 vs 36.3 in; SHF1 1.6 deg clockwise, 31.6 vs 28.8 in.
  Across both videos 1.6 - 3.4 deg and 1.8 - 3.0 in, so the 2.5 deg / 2.5 in Limelight fix still fits.
- Camera correction turns stop ~0.7 deg short in both runs (S1 -90 -> -88.47 vs -87.8 target).

## 10. Code changes 12-28 (not robot tested)

### 10.1 PASS_THROUGH_FAST switch (Match4AutoBase, next to PASS_THROUGH_AXIAL_KP)

```java
private static final boolean PASS_THROUGH_FAST = true;   // false = OLD, then redeploy
```

| Setting | Axial KP | Strafe KP | Full power until (axial) |
|---|---|---|---|
| `true` = FAST (now) | 0.054 | 0.1382 | ~18.5 in before the point |
| `false` = OLD (through 12-27) | 0.027 | 0.0691 | ~37 in before the point |

- Why: OLD pass-throughs slowed down earlier than a full-stop move brakes (full stop: KP 0.1609 + KD,
  braking starts ~15 in out at top speed). F2A -> V1 (51 in, with a 90 deg turn) estimated ~1.5 s OLD,
  ~1.25 s FAST.
- Both KPs x2 keeps their ratio, so the driving direction is the same while power is capped at 1.0.
- Affects every pass-through in all five autos: P2P, V1, F1A pass-through, GA, W3, and the diagonal part
  of every flower exit (leaveFlower).
- WATCH at practice:
  - Side-to-side weaving near the end of a leg. Strafe KP 0.1382 is above the full-stop strafe KP
    (0.0864) and pass-throughs have no D term.
  - SH1 -> P2P and V1 -> SHF1 staying clear of the hive corner (the robot reaches each point faster).
  - Time F2A -> V1 on video: start of step 9 to start of step 10.
- If it weaves or cuts a corner: set `PASS_THROUGH_FAST = false` and redeploy (exactly the old behavior).

### 10.2 First auto shot uses the same RPM rule as TeleOp

- All auto shots now open the gate on smoothed RPM within RPM_TOLERANCE (35) for RPM_OK_DWELL_MS (300 ms),
  the same rule as the TeleOp solid green LED. The RPM numbers are tuned in TeleOp, so auto shots should
  now leave the same kind of settled wheel.
- Removed: first shot opening on the first raw reading at or above the target (while still spinning up).
- Cost: S1 volley gate ~0.4 - 0.5 s later (estimate: ~1.6 - 1.7 s match time instead of ~1.2 s).
- The S1 volley often goes long (at least 2 of 4 pollen). The videos (corrected for the 0.2 s smoothing)
  show the wheel 30 - 95 RPM BELOW target while the balls fed, then a surge (+30 to +70 raw) at ~2.0 s, at
  the end of the volley. So the cause is not clear yet. If S1 still goes long with this change, test the
  RPM formula at S1 distance (volleys at the current RPM, ~-30, ~-60).

### 10.3 Telemetry fits the Driver Hub screen (~18 rows x ~48 characters)

- Auto: worst case 17 rows (11 one-row lines, Shot NOW up to 2, 3 shots x 2 rows). Status line has step and
  match time, Alliance line has park and LED, X/Y/heading on one Pose line (0.1 resolution).
- Shot history line now: `s1 CAM turn 1.7 (pp 36.3) | OK 1.6 s 38.1 in cam cmd 2487 avg 2470 raw 2495`
  - gate time = match clock when the gate opened (was time in the aim phase)
  - avg = smoothed RPM (what the gate checks), raw = that loop's unsmoothed reading (noisy, tens of RPM)
  - PRESET shots show only the camera count, e.g. `PRESET (cam 3/5)`; the reason shows live in Shot NOW.
- TeleOp: 15 rows, one row each (was ~18 - 20 at worst). Tags moved to the Target dist line, balls on their
  own line, shorter Pose / Reseed / LL offset / Loop / INIT status text.
- Check at practice: nothing cut off at the bottom of either screen.

### 10.4 Autos renamed (12-28)

Sections 1 - 9 above use the old names (they match the video file names).

| Old name | New name |
|---|---|
| Match4Start1Weak | Match4Start1Rabbit |
| Match4Start1NoCheckWeak | Match4Start1Capybara |
| Match4Start1Avg | Match4Start1Snake |
| Match4Start3AvgStrong | Match4Start3HoneyBadger |
| Match4Start1Strong | Match4Start1Hawk |

Only the names changed (file, class, Driver Hub name, comments). No code changes. After deploying, the old
names disappear from the Driver Hub auto list.

### 10.5 Checked, no change

- The 12-20 chassis tuning (c32af91) is still in all autos, unchanged since.
