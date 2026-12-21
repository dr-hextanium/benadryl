# Pedro tuning checklist (Pedro 2.1.2, predictive braking)

All tuners are in the Driver Station OpMode **Pedro Tuning** (group "Pedro"). Pick the tuner with the dpad, then press start. Turn the auto timer off. Pressing A at the end of a tuner saves its result to `tuning.json`. Every OpMode loads that file at init, so you never copy numbers by hand. Every constant, with its tuning notes, is in `pedroPathing/Constants.kt`. You can edit them live in Panels during the Manual and Tests tuners.

Before you start, use a fresh battery and competition wheels on real tiles, with every mechanism mounted (final weight). Keep the robot still while a tuner initializes, because the Pinpoint resets for 300 ms.

1. **Motor directions.** Run **Motor Direction Wizard** (group Tune) with the wheels off the ground. Answer for fl, fr, bl and br. Pedro reads the saved `fl.reversed` and the other keys.
2. **Mass.** Weigh the robot in kg and set `massKg` in Constants.kt. It has no effect while centripetal scaling is 0, but keep it accurate.
3. **Pinpoint directions.** Run Localization > **Localization Test**. Push the robot forward, and x must go up. Push it left, and y must go up. If either is wrong, flip `forwardEncoderReversed` or `strafeEncoderReversed` in Constants.kt.
4. **Pod offsets.** Run Localization > **Offsets Tuner**. It zeroes the offsets on its own. Press start, turn the robot exactly 180 degrees in place, and press A. Check the result against CAD: strafePodX -5.69, forwardPodY +2.52.
5. **Verify localization.** In Localization Test, spin 10 times in place. x and y should drift by less than about 1 in. Then push the robot 96 in along a tape measure. If the reading is off by a ratio, set `customEncoderResolutionTicksPerMm` in Constants.kt to `old * reported / actual`. The Forward, Lateral and Turn tuners are optional on Pinpoint.
6. **Top speed.** Run Automatic > **Forward Velocity** and then **Lateral Velocity**, 3 times each, and save a typical value with A. The predictive braking follower does not use these values. They give you realistic path speeds and are needed for PIDF mode.
7. **Heading.** Run Manual > **Heading Tuner**. Twist the robot and raise `headingP` until it snaps back without oscillating. Then add `headingD` for damping. Keep `headingF` at or below 0.02. Leave the secondary heading PIDF off unless you tune it, and never set its P far below the primary's. Press A to save.
8. **Braking model.** Run Automatic > **Predictive Braking Tuner** with 4-5 ft clear in front and behind. Heading drift and the nose lifting are normal. Press A to save kLinear and kQuadratic.
9. **brakingKP.** Run Tests > **Line**. Raise `brakingKP` in Panels until the robot jitters at the stop, then back off about 20%. Typical values are 0.05 to 0.3. Press A to save.
10. **Hold.** At the end of Line, shove the robot. If the hold is weak, raise `holdPointTranslationalScaling` and `holdPointHeadingScaling` toward 1.0. If it jitters or the motors get hot, lower them. Press A in Line to save.
11. **Validate.** Run **Triangle** and then **Circle**. Then run the real autos and mark the landing spots with tape. If stops come up long or short when the battery is at match voltage, redo steps 8 and 9.
12. **Loop time.** Run **Loop Benchmark** (group Util). If the drive loop is over budget, set `motorCachingThreshold` back to 0.01.

Values set live in Panels are lost on restart unless you save them. Every tuner saves its own values with A. Steps 2, 3 and 5 are Kotlin edits. For any other value, put the final number into the Kotlin default in Constants.kt.

The Zero Power Acceleration, Translational, Drive and Centripetal tuners apply only if you switch `usePredictiveBraking` off (PIDF mode, docs/PEDRO.md 3.1).
