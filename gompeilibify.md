# Move auto preview, localization, robot gradle config and vendordeps into GompeiLib

## Context
Every robot project (this repo, 2k26-Robot-Code, …) carries the same code in its own copy. Each copy has drifted:
- **Auto path preview**: V3 keeps a `Map<String, Pose2d[]>` and polls `/Autonomous Modes/selected`. V1 pushes a preview from Choreo prerun commands. V0 and V2 have no preview, and V2 only logs the PathPlanner active path. Every robot state publishes its own `DashboardField` table (robot pose plus trajectory).
- **Robot state localization**: V0–V3 `*RobotState` each repeat the same work. They build `FieldZone`s and a `Localization`, feed `OdometrySample`s through it, gate vision on yaw rate (with different hard-coded limits: 10, 20 and 120 deg/s), and pick the red or blue zone with a global fallback (`getHubZonePose`/`getTowerZonePose` are copy-paste). They also log the global pose and publish the DashboardField robot pose. `AllianceFlipUtil` lives in robot code, so gompeilib can't flip anything.
- **Gradle**: a ~300-line `build.gradle` per robot (deploy, eventDeploy, gversion, spotless, jacoco, lombok pin, aspectj, akit autolog). lib's own build repeats the spotless, lombok and jacoco blocks.
- **Vendordeps**: the JSONs in the robot's `vendordeps/` and `lib/gradle/libs.versions.toml` are kept in step by hand.

Every robot repo pulls `lib/` in-tree through the GompeiLib sync workflow. So anything placed under `lib/` (Java, gradle build-logic, vendordep JSONs) reaches every robot.

Constraints from memory: implement once, components expose everything and subsystems choose. No AdvantageKit overrides. No container build helpers. Never commit. lib requires **100% jacoco coverage**, so every new lib class needs tests.

## 1. AllianceFlipper → gompeilib
- New `lib/.../math/AllianceFlipper.java`. It is an **instance** class built from `org.wpilib.fields.Field` (or from length and width), with `apply`/`applyX`/`applyY`/`overrideApply*`/`shouldFlip`, the same behaviour as `first/robot/util/AllianceFlipUtil.java`. It is an instance rather than static config so the robot-state static initializers that flip during class init (e.g. `V3_HorseRobotState` `distanceToHub`) can't run before configuration.
- `FieldConstants` gets `public static final AllianceFlipper allianceFlipper = new AllianceFlipper(tagLayoutType.getLayout());`.
- Delete `first/robot/util/AllianceFlipUtil.java` and switch its ~34 call sites to `FieldConstants.allianceFlipper.apply(...)`.
- Test: `lib/src/test/.../math/AllianceFlipperTest.java` covers both alliances and no alliance (the existing tests already use mockStatic `MatchState`).

## 2. Localization in gompeilib
Extend `lib/.../localization/`:
- `AllianceFieldZone(FieldZone blue, FieldZone red)` record.
- `Localization.getEstimatedPose(AllianceFieldZone, FieldZone fallback)`: picks the zone from `MatchState.getAlliance()` and uses the fallback when no alliance is known. This replaces the copy-pasted hub and tower getters. `Localization` must register both members as regions, so the constructor takes the zones from a new `RobotLocalizer` config.
- `RobotLocalizer` (new), built from a config record: kinematics, global zone, extra zones, alliance zones, `maxVisionYawRate` (AngularVelocity), and a log key prefix.
  - `update(double yawVelocity, List<OdometrySample>)`: feeds odometry and logs `<prefix>Global Pose`.
  - `addVisionObservations(List<VisionPoseObservation>)`: yaw-rate gated. Robot states pass this method reference to the vision constructors where they pass `addLocalizerVisionMeasurement` today.
  - `resetPose`, `getHeading`, `getGlobalPose`, `getPose(FieldZone)`, `getPose(AllianceFieldZone)`.
- `DashboardField` (new, e.g. `lib/.../logging/DashboardField.java`): owns the `DashboardField` NT table (`.type`, `Robot`, `trajectory`), with `setRobotPose(Pose2d)` and `setTrajectory(Pose2d...)`. Robot states call `setRobotPose` in `periodic`, and the preview (§3) calls `setTrajectory`.
- Robot side: each `V*_RobotState` keeps its static facade (callers stay the same) but holds one `RobotLocalizer` and one `DashboardField` and delegates to them. The localization boilerplate, the DashboardField publishers and `setAutoTrajectory` overloads come out. Game logic (shot trees, aim angle, LEDs) stays in the robot.
- Tests: `RobotLocalizerTest`, `DashboardFieldTest`, plus new `LocalizationTest` cases for alliance zones. Reuse the fixtures in `lib/src/test/.../localization/LocalizationTest.java`.

## 3. AutoPreview helper (no chooser change)
- New `lib/.../auto/AutoPreview.java`. It works with any `LoggedNetworkChooser` because it reads its NT `selected` topic. Constructor: `(String chooserName, DashboardField field, AllianceFlipper flipper)`.
  - `add(String autoName, Supplier<Pose2d[]> preview)` is the generic form.
  - `addPathPlanner(String autoName, String... pathFiles)` loads `PathPlannerPath.fromPathFile(f).getPathPoses()`, concatenated, and is empty on failure. This replaces `V3_HorseAutoBackUpShoot.getTrajectory()` and `V3_HorseAutoDoubleDip.getTrajectory(...)`. PathPlanner is already `compileOnly` in lib. V3's mirrored paths use PathPlanner's own mirror; keep `getTrajectory`'s mirror flag by taking an optional `boolean mirror`.
  - `periodic()` republishes when the selection or alliance changes (the logic from V3 `robotPeriodic`), and clears the preview while autonomous is enabled.
  - `logActivePath()` installs the `PathPlannerLogging` active-path and target callbacks that V2 sets by hand.
- Robot side: V3 swaps its map, subscriber and last-published fields for `AutoPreview`. V2 adds previews for its PathPlanner autos and drops its hand-set callbacks. V1 (Choreo, being retired) can register `add(name, () -> traj poses)`. Its Choreo prerun `setAutoTrajectory` calls get removed, along with the `autonomous().negate()` clear, which the helper now handles. Each container calls `autoPreview.periodic()` in `robotPeriodic`. Construct it inline in each container, following the no-helpers rule.
- `BetterAutoChooser` is left untouched in this change. Removing it along with Choreo is a separate follow-up.
- Test: `AutoPreviewTest` covers selection changes, alliance flips, clearing during auto, and a missing path file.

## 4. Gradle convention plugins + vendordeps from lib
**Spike first** (step 0): confirm that a precompiled Groovy script plugin in an included build can apply `org.wpilib.GradleRIO` and use `wpi`, `deploy { targets { systemcore(getTargetTypeClass('SystemCore')) … } }` and `wpi.vendor.loadFrom(...)`, and that `./gradlew build simulateJava deploy --dry-run` still works. If the WPILib extension misbehaves, fall back to the **isolated script plugins** described below, and the robot keeps its own `plugins {}` and deploy block.

Layout: `lib/build-logic/` is an included build, wired in through the robot's `settings.gradle` `pluginManagement { includeBuild("lib/build-logic") }` and through lib's own settings. Its `build.gradle` declares the third-party plugins as `implementation` deps (GradleRIO from the frcHome maven, the Gradle portal for the rest), so **all plugin versions live in lib**.
Small, independent plugins that a robot turns on by applying them:
- `gompeilib.java-conventions`: Java 25, UTF-8, lombok 1.18.46 pin, spotless (java/gradle/json/misc), jacoco 0.8.15 plus the summary printer. lib's `build.gradle` uses this too.
- `gompeilib.robot`: applies GradleRIO, aspectj post-compile weaving, gversion (classPackage from an extension), the SystemCore deploy target, sim GUI/DS, `configureApplication`, test config, the akit-autolog annotation processor (version read from the vendordep JSON, as now), and the `:gompeilib` `implementation` + `aspect` deps. It calls `wpi.vendor.loadFrom(file("lib/vendordeps"))`. Extension: `gompeiRobot { mainClass = "first.robot.Main"; buildConstantsPackage = "first.robot" }`.
- `gompeilib.event-deploy`: the eventDeploy auto-commit task. Opt in.
- `gompeilib.backup-source`: puts the src/vendordeps backup in the jar. Opt in.

Each one is a single file and can be dropped without touching the others, which keeps them as small, isolated pieces.

Vendordeps:
- Move the shared JSONs (AdvantageKit, CommandsV2, LimelightLib, PathPlanner, Phoenix6, ChoreoLib) to `lib/vendordeps/`. The robot's `vendordeps/` keeps only robot-specific ones and ends up empty here. GradleRIO throws `DuplicateVendorDependencyException` if the same UUID is loaded twice, so they must be removed from the robot copy.
- New `lib/gradle/vendordep-versions.settings.gradle`, applied from both the robot's and lib's `settings.gradle`. It reads `lib/vendordeps/*.json` and overrides the catalog versions (`from(files(toml)); version("phoenix6", json.version)` …) for phoenix6, advantagekit, pathplanner, choreo, limelight and commands. The toml keeps those keys only as placeholders with a comment pointing to the JSONs, so they can't drift.
- Also flag a pre-existing inconsistency: `frcYear '2027_alpha7'` sits beside GradleRIO `alpha-8`. Make `frcYear` one value in build-logic.

Resulting robot `build.gradle` ≈ `plugins { id 'gompeilib.robot'; id 'gompeilib.event-deploy'; id 'gompeilib.backup-source' }` + `gompeiRobot { … }` + robot-only deps (jackson).

## Critical files
- lib: `math/AllianceFlipper.java` (new), `localization/{Localization,AllianceFieldZone,RobotLocalizer}.java`, `logging/DashboardField.java`, `auto/AutoPreview.java`, `build-logic/**` (new), `vendordeps/*.json` (moved), `gradle/vendordep-versions.settings.gradle`, `gradle/libs.versions.toml`, `build.gradle`, `settings.gradle`, plus matching tests.
- robot: `settings.gradle`, `build.gradle`, `vendordeps/`, `FieldConstants.java`, `util/AllianceFlipUtil.java` (deleted), `v*/V*_RobotState.java`, `v*/V*_RobotContainer.java`, `v3_Horse/commands/autonomous/V3_Horse{AutoBackUpShoot,AutoDoubleDip}.java` (drop `getTrajectory`), V1 auto routines (drop `setAutoTrajectory`).

## Verification
- `./gradlew :gompeilib:test :gompeilib:jacocoTestCoverageVerification`: new classes at 100%.
- `./gradlew build` at the root (spotless, compile, robot tests) and `cd lib && ./gradlew build` standalone, which checks that lib's own settings apply the vendordep-versions script and the build-logic.
- `./gradlew simulateJava`, then in AdvantageScope/Elastic: select autos for V2 and V3 while disabled and check that the `DashboardField/trajectory` preview appears, flips when the alliance switches to red, and clears in auto. Check that the global, hub and tower poses still log under the same keys.
- `./gradlew deploy --dry-run` (or `tasks --all | grep deploy`) checks that the SystemCore target and artifacts still register through the convention plugin. Also check that `wpi.vendor` sees all six vendordeps (`./gradlew dependencies --configuration runtimeClasspath | grep -E 'phoenix6|pathplanner|akit'`).
- Nothing is committed. The user commits.
