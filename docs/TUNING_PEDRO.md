# Pedro tuning checklist (Pedro 3.0.2, Foresight, AutoTune)

Tuning runs in a browser through AutoTune (`com.pedropathing:tuning:1.0.3`). Connect a laptop to the robot's Wi-Fi and open **http://192.168.43.1:10158**. The four procedures are listed there, numbered in the order to run them. Each one starts its own temporary "Pedro Tuning" OpMode, so leave the Driver Station alone while a procedure runs, apart from Stop. On the Driver Station, the **Pedro Tuning (AutoTune)** OpMode (group "Pedro") shows the URL and whether the Foresight values are tuned.

Each procedure loads `tuning.json` when it starts. When it finishes, it saves its results to `tuning.json` and lists them under "tuning.json" on the results panel. Every OpMode loads that file at init. The panel also shows generated Java config code. You do not need to paste it, because `pedroPathing/Constants.kt` reads the saved keys (`pedro.*`, `frontLeft.reversed` and so on; every tuner key is listed in `opmode/tune/auto/common/TunerKeys.kt`).

Before you start:
- Use a fresh battery. Foresight has no voltage compensation, so its values are only valid at the voltage you tuned at. Tune and play matches on charged batteries.
- Use competition wheels on real tiles, with every mechanism mounted (final weight).
- Clear 6 ft in every direction. Keep a hand on Stop. If the robot drives away, AutoTune stops the step and names the cause.
- Keep the robot still while a step initializes. The Pinpoint resets for 500 ms.

Until step 3 has saved its results (`pedro.foresightTuned`), the Foresight numbers are another robot's. Every auto path is capped at half of top speed (`untunedMaxPathSpeed`). Do not run real autos before step 3.

1. **Mecanum.** Each wheel spins in turn. Answer whether it spun forward or reversed. The answers are saved as `frontLeft.reversed`, `frontRight.reversed`, `backLeft.reversed` and `backRight.reversed` (a motor picked under another name is not saved). These are the same keys the Motor Direction Wizard writes, so DirectMecanum and SafeLeavePark use them too.
2. **Pinpoint.** Keep the name `pinpoint` and the pod type **SWING_ARM**.
   - Push the robot forward, then stop. Push it left, then stop. This finds the pod directions.
   - Offsets: AUTOMATIC spins the robot in place for 5 s, and MANUAL means you turn it 180 deg by hand.
   - Check the saved offsets against CAD: `forwardPodY` about +2.52 and `strafePodX` about -5.69. Issue #185 was a tuner bug that reversed the strafe pod, so check the strafe sign carefully.
   - Then run **4. Tests > Odometry Test**: every line must say Good. Then run **Localization Test** and push the robot 96 in along a tape measure. If the distance reads off by a ratio, set `customEncoderResolutionTicksPerMm` in Constants.kt to `13.26291 * reported / actual`.
3. **Foresight** (15 to 25 min). The steps run in this order: heading braking, heading tuner, forward and strafe top speed, forward and strafe deceleration, forward and strafe braking, forward and strafe translational. Accept the default distances unless the space is short; braking needs at least 15 in. Run it 2 to 3 times and keep a typical run, because each run overwrites the saved values. This step sets `pedro.foresightTuned`.
4. **Tests.**
   - **Hold Test**: push the robot. Its push resistance is clamped to `maxBrakingPower`, 0.2 (PEDRO.md 8.2 item 4).
   - **Line Test**, 48 in, and **Curve Test**.
   - **Interpolation Test**: the 3.x heading-piecewise part is replaced with a linear heading (#207).
   - Then run the real autos 10 times from full speed and mark the landing spots with tape. The target is under 1 in and under 3 deg.
5. **Per-path polish**, in Constants.kt or Panels:
   - If stops overshoot, set `brakeAggression` slightly under 1.
   - If the robot fights hard at the end, raise `maxBrakingPower` with care, because it heats the hub.
   - The end constraints (velocity 2.0, translational 0.5, heading 0.03, timeout 100 ms) are already loosened. The auto gates on measured pose and speed (AutoTiming arrive*), not on `isBusy()`.
6. **Loop time.** Run **Loop Benchmark** (group Util). If the drive loop is over budget, set `motorCachingThreshold` back to 0.01.

Re-run step 3 after any change to mass, wheels or battery type, and before an event on a match-charged battery.

Panels note (issue #188): with `tuning` on the classpath, some teams saw Panels `@Configurable` edits stop applying. The first day on the robot, change one value in Panels, for example `drive.slowScale`, and confirm that it takes effect. If it does not, Panels edits cannot be trusted. Put values in tuning.json or Constants.kt instead. Alternatively, move tuning into a separate Quickstart project (PEDRO.md 8.5, option B).
