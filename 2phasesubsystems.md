# Two-phase subsystems: read, then commands, then robot state, then outputs

## Context
The last change gave `SwerveDrive` an `odometryConsumer`. The user rejected it: the drive shouldn't drive robot-state logic, and robot state should update only after every subsystem has run. They also don't want a hand-registered subsystem. They pointed at 6328's 2026 code (github.com/Mechanical-Advantage/RobotCode2026Public). Its `Robot.robotPeriodic()` runs:
```java
VirtualSubsystem.runAllPeriodic();
CommandScheduler.getInstance().run();          // each subsystem's periodic(), then commands
VirtualSubsystem.runAllPeriodicAfterScheduler();
FullSubsystem.runAllPeriodicAfterScheduler();  // subsystems apply outputs
```
`FullSubsystem extends SubsystemBase` adds `periodicAfterScheduler()` and keeps a static list of instances. `periodic()` reads inputs, and `periodicAfterScheduler()` applies outputs.

The user chose to adapt this and move every subsystem's outputs. The new loop:
1. Phoenix refresh, then virtual subsystems (vision), as today.
2. `CommandScheduler.run()`: every subsystem's `periodic()` reads and logs its inputs, then commands set goals.
3. `robotContainer.updateRobotState()`: `RobotState.periodic(...)` runs with this loop's inputs from **every** subsystem.
4. `FullSubsystem.runAllPeriodicAfterScheduler()`: every subsystem turns this loop's goals and this loop's state into requests.
5. `robotContainer.robotPeriodic()`: Mechanism3D logging and the rest, as today.

Commands see last loop's pose. Every output (aiming, drive setpoints) uses this loop's.

## Changes

### 1. Undo the drive consumer
- `SwerveDrive`: remove the `odometryConsumer` field, constructor parameter, the `accept` call and its `@param`.
- `SwerveDriveTest`: remove the extra argument and the consumer assertions.
- All 12 container `new SwerveDrive(...)` calls: drop the `samples -> ...` argument.

### 2. GompeiLib: `FullSubsystem` (`lib/.../robot/subsystems/FullSubsystem.java`)
- An abstract class extending `SubsystemBase`. Its constructors (default and named) add the instance to a static list.
- `public void periodicAfterScheduler() {}`, with Javadoc: "turns this loop's goals into requests, after commands and robot state".
- `public static void runAllPeriodicAfterScheduler()`.
- A test-only reset, if the tests need one, like the `VirtualSubsystem` list. Add the mirrored `FullSubsystemTest` that the contract enforcer requires.

### 3. Mechanisms: split `MechanismCore.periodic()` (`lib/.../robot/common/core/`)
- `MechanismCore.periodic()` keeps: `motors.periodic(topic)`, Mode log, and every component's `periodic(topic)` (reads and logs).
- New `MechanismCore.periodicAfterScheduler()` sends the active request, or neutral when stopped. This moves the tail of today's `periodic()`.
- `Mechanism` interface: add `void periodicAfterScheduler()`. Each mechanism implements it with `@Trace` calling `core.periodicAfterScheduler()`, the same as `periodic()` (GenericFlywheel, GenericRoller, Arm, AbsoluteEncoderArm, HomingArm, Extension, HomingExtension, Turret, GenericHood, FourBarLinkage).
- Update the `MechanismCore` and mechanism tests that expect a request after `periodic()`: call `periodicAfterScheduler()` too.

### 4. SwerveDrive outputs (`lib/.../drive/swerve/SwerveDrive.java`)
- `extends FullSubsystem`.
- `runVelocity`, `runVelocityTorque`, `runCharacterization`, `stop` and `stopWithX` record what to run, like a mechanism's goal: one sealed setpoint holding the speeds, the forces, or the characterization request.
- `periodicAfterScheduler()` sends it to the modules. It also takes over the "stop when disabled" block from `periodic()`.
- `periodic()` keeps the reads, the odometry samples, and logging of measured states.
- The setpoint logs (`SwerveStates/Setpoints`, `.../SetpointsOptimized`) move to where the setpoint is applied.
- `SwerveDriveTest`: call `periodicAfterScheduler()` before verifying `setControl`.

### 5. Robot subsystems (13 total; e.g. `V3_HorseShooter`, `V2_TurnoverShooter`, `shared/.../Intake`, `Climber`, `Feeder`)
- Each one switches from `extends SubsystemBase` to `extends FullSubsystem`.
- Pattern: `periodic()` calls each mechanism's `periodic()` and logs measurements. `periodicAfterScheduler()` runs the goal logic (e.g. `applyGoal()`, which aims off `RobotState`), calls each mechanism's `periodicAfterScheduler()`, and logs goals.
- Example, `V3_HorseShooter`: `hood.periodic(); flywheel.periodic();` stay in `periodic()`. `applyGoal()`, `hood.periodicAfterScheduler(); flywheel.periodicAfterScheduler(); appliedGoal = shooterGoal;` and the goal logs move.

### 6. Loop and containers
- `lib/.../robot/RobotContainer.java`: add `default void updateRobotState() {}`.
- `src/main/java/first/robot/Robot.java` `robotPeriodic()`:
  ```java
  PhoenixUtil.refreshAll();
  VirtualSubsystem.periodicAll();
  CommandScheduler.getInstance().run();        // inputs, then commands
  robotContainer.updateRobotState();           // every subsystem's inputs are in
  FullSubsystem.runAllPeriodicAfterScheduler(); // outputs from this loop's goals and state
  robotContainer.robotPeriodic();
  ```
- Each container implements `updateRobotState()` by calling its `XRobotState.periodic(...)` with the same arguments the old helper passed (`drive.getYawVelocity(), drive.getOdometrySamples(), ...`). V2 keeps its turret and intake arguments.

### 7. Memory
Record the loop design: a subsystem's `periodic()` reads, then commands, then robot state, then `periodicAfterScheduler()` outputs, modeled on 6328's `FullSubsystem`. Robot state is never pushed from a subsystem.

## Verification
- `cd lib && ./gradlew test`: the full suite, including the contract enforcer, mechanism and drive tests.
- `./gradlew build` at the root (spotless and the robot build).
- `grep -rn "odometryConsumer\|updateStateAfterDrive\|extends SubsystemBase" src lib/src/main` should show only `FullSubsystem` itself.
- Briefly run V3_Horse_SIM: temporarily set `RobotConfig.ROBOT`, run `./gradlew run` with a timeout, then restore `RobotConfig`. Startup should complete with no new errors, and mechanisms should still get requests: `Mode` and setpoint logs should be present.
- Don't commit.
