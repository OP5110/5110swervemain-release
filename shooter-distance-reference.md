# Shooter Distance Reference

`drivetrain.getPose()` itself is just a read. The thing that was disturbing driver control was vision fusion changing the pose estimate, which is why teleop currently keeps it off in `Robot.java`.

Given that constraint, the best shooting approach is:

- Keep teleop vision odometry off.
- Stop using raw `botpose_wpiblue` for shooter distance.
- Use a separate shooter-only Limelight measurement that does not feed the drivetrain pose estimator.
- Filter it, validate it, and fall back to odometry or a preset if vision is bad.

With your numbers, `botpose`-based distance looks wrong:

- Real distance: `2.3 m`
- Current shot distance used: `8.09 m`
- `avgTagDist`: `2.64 m`

That says the current pose-based branch in `RobotContainer.java` is not trustworthy for shooting right now. Practically, the better move is to switch shooter distance to a dedicated Limelight scalar and tune shots off that. The simplest version is `avgTagDist` or `ty`; the more correct version is tag-relative distance to the hub tags and then convert to hub-center distance. For this robot as it sits today, `avgTagDist` is already much closer to reality than `8.09`, so that is the fastest path to a useful result.

If needed later, patch `ShootFeedNoAlign` to ignore `botpose` and use a dedicated vision-only shot distance with a clear dashboard value like `Shooter/DistanceUsedForRPM`.
