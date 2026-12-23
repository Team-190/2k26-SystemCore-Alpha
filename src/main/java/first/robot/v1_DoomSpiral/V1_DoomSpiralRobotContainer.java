package first.robot.v1_DoomSpiral;

import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightFieldMap;
import edu.wpi.team190.gompeilib.io.encoder.phoenix.AbsoluteEncoderIOCANcoder;
import edu.wpi.team190.gompeilib.io.gamepad.XKeysInput;
import edu.wpi.team190.gompeilib.io.gamepad.XboxElite2Input;
import edu.wpi.team190.gompeilib.io.gyro.interfaces.GyroIO;
import edu.wpi.team190.gompeilib.io.gyro.phoenix.GyroIOPigeon2;
import edu.wpi.team190.gompeilib.io.led.interfaces.LEDIO;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRequest;
import edu.wpi.team190.gompeilib.io.led.phoenix.LEDIOCANdle;
import edu.wpi.team190.gompeilib.io.led.sim.LEDIOSim;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIO;
import edu.wpi.team190.gompeilib.io.motor.phoenix.MotorIOTalonFX;
import edu.wpi.team190.gompeilib.io.motor.sim.MotorIOSim;
import edu.wpi.team190.gompeilib.robot.RobotContainer;
import edu.wpi.team190.gompeilib.robot.RobotMode;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.Arm;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheel;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkage;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveModuleHardware;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveBehaviors;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveSticks;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.SwerveDriveCommands;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.phoenix.SwerveModuleHardwareTalonFX;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.Vision;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessor;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight.VisionCoprocessorHardwareLimelight4;
import first.robot.Constants;
import first.robot.FieldConstants;
import first.robot.RobotConfig;
import first.robot.shared.commands.AdjustPathCommand.PathAdjustmentMode;
import first.robot.shared.commands.DriveCommands;
import first.robot.shared.commands.SharedCompositeCommands;
import first.robot.shared.subsystems.climber.Climber;
import first.robot.shared.subsystems.intake.Intake;
import first.robot.util.AllianceFlipUtil;
import first.robot.v1_DoomSpiral.commands.V1_DoomSpiralCompositeCommands;
import first.robot.v1_DoomSpiral.commands.autonomous.*;
import first.robot.v1_DoomSpiral.subsystems.climber.V1_DoomSpiralClimberConstants;
import first.robot.v1_DoomSpiral.subsystems.intake.V1_DoomSpiralIntakeConstants;
import first.robot.v1_DoomSpiral.subsystems.leds.V1_DoomSpiralCANdle;
import first.robot.v1_DoomSpiral.subsystems.leds.V1_DoomSpiralCANdleConstants;
import first.robot.v1_DoomSpiral.subsystems.shooter.V1_DoomSpiralShooter;
import first.robot.v1_DoomSpiral.subsystems.shooter.V1_DoomSpiralShooterConstants;
import first.robot.v1_DoomSpiral.subsystems.spindexer.V1_DoomSpiralSpindexer;
import first.robot.v1_DoomSpiral.subsystems.spindexer.V1_DoomSpiralSpindexerConstants;
import first.robot.v1_DoomSpiral.subsystems.swank.V1_DoomSpiralSwank;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringSubscriber;

public class V1_DoomSpiralRobotContainer implements RobotContainer {
  private SwerveDrive drive;

  @SuppressWarnings("unused")
  private V1_DoomSpiralSwank swank;

  private Climber climber;
  private Intake intake;
  private V1_DoomSpiralSpindexer spindexer;

  @SuppressWarnings("unused")
  private Vision vision;

  @SuppressWarnings("unused")
  private V1_DoomSpiralCANdle leds;

  private V1_DoomSpiralShooter shooter;

  private final XboxElite2Input driver = new XboxElite2Input(0);
  private final XKeysInput xkeys = new XKeysInput(1);
  private final CommandNiDsXboxController operator = new CommandNiDsXboxController(2);

  private final LoggedNetworkChooser<Command> autoChooser;

  private final StringSubscriber selectedAutoName =
      NetworkTableInstance.getDefault()
          .getStringTopic("/Autonomous Modes/selected/value")
          .subscribe("");

  private final Map<String, Pose2d[]> autoTrajectories =
      Map.ofEntries(
          Map.entry("Left Trench Simple", V1_DoomSpiralAutoTrenchSimple.getTrajectory(false)),
          Map.entry(
              "Left Trench Anti Bucks",
              V1_DoomSpiralAutoTrench.getTrajectory("V1_LEFT_TRENCH_ANTI_BUCKS")),
          Map.entry("Right Trench Simple", V1_DoomSpiralAutoTrenchSimple.getTrajectory(true)),
          Map.entry(
              "Right Trench Anti Bucks",
              V1_DoomSpiralAutoTrench.getTrajectory("V1_RIGHT_TRENCH_ANTI_BUCKS")),
          Map.entry("Depot And Back Hub", V1_DoomSpiralAutoDepotAndBackHub.getTrajectory()),
          Map.entry("Climb", V1_DoomSpiralAutoClimb.getTrajectory()),
          Map.entry(
              "Left Trench Simple Crosses",
              V1_DoomSpiralAutoTrench.getTrajectory("V1_LEFT_TRENCH_SIMPLE_CROSSES")),
          Map.entry(
              "Right Trench Simple Crosses",
              V1_DoomSpiralAutoTrench.getTrajectory("V1_RIGHT_TRENCH_SIMPLE_CROSSES")),
          Map.entry(
              "Left Trench Anti Bucks Crosses",
              V1_DoomSpiralAutoTrench.getTrajectory("V1_LEFT_TRENCH_ANTI_BUCKS_CROSSES")),
          Map.entry(
              "Right Trench Anti Bucks Crosses",
              V1_DoomSpiralAutoTrench.getTrajectory("V1_RIGHT_TRENCH_ANTI_BUCKS_CROSSES")));

  private String lastPublishedAuto = null;
  private boolean lastPublishedFlipped = false;
  private final LoggedNetworkBoolean returnToMidChooser;

  private final NetworkTable pathAdjustmentTable =
      NetworkTableInstance.getDefault().getTable("PathAdjustmentModes");

  private final BooleanEntry leftBumpEntry =
      pathAdjustmentTable.getBooleanTopic("Left Bump").getEntry(false);
  private final BooleanEntry rightBumpEntry =
      pathAdjustmentTable.getBooleanTopic("Right Bump").getEntry(false);
  private final BooleanEntry leftTrenchEntry =
      pathAdjustmentTable.getBooleanTopic("Left Trench").getEntry(false);
  private final BooleanEntry rightTrenchEntry =
      pathAdjustmentTable.getBooleanTopic("Right Trench").getEntry(false);

  public V1_DoomSpiralRobotContainer() {
    Intake.IntakeStateSetter intakeStateSetter =
        new Intake.IntakeStateSetter(
            V1_DoomSpiralRobotState.getLedStates()::setIntakeIn,
            V1_DoomSpiralRobotState.getLedStates()::setIntakeCollecting,
            V1_DoomSpiralRobotState.getLedStates()::setSpitting,
            s -> {});

    if (Constants.getMode() != RobotMode.REPLAY) {
      switch (RobotConfig.ROBOT) {
        case V1_DOOMSPIRAL:
          drive =
              new SwerveDrive(
                  V1_DoomSpiralConstants.DRIVE_CONSTANTS,
                  new GyroIOPigeon2(
                      V1_DoomSpiralConstants.DRIVE_CONSTANTS.gyroConfig(),
                      V1_DoomSpiralRobotState::setHeadingUpdateTimestamp),
                  SwerveModuleHardwareTalonFX.create(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.frontLeft()),
                  SwerveModuleHardwareTalonFX.create(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.frontRight()),
                  SwerveModuleHardwareTalonFX.create(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.backLeft()),
                  SwerveModuleHardwareTalonFX.create(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.backRight()),
                  V1_DoomSpiralRobotState::getGlobalPose,
                  V1_DoomSpiralRobotState::resetPose);
          updateStateAfterDrive();
          // The swank wasn't wired on the real robot; it falls back to the replay IO below
          climber =
              new Climber(MotorIOTalonFX.FACTORY, V1_DoomSpiralClimberConstants.CLIMBER_CONSTANTS);
          intake =
              new Intake(
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  Optional.of(
                      new AbsoluteEncoderIOCANcoder(V1_DoomSpiralIntakeConstants.LINKAGE_ENCODER)),
                  V1_DoomSpiralIntakeConstants.INTAKE_CONSTANTS,
                  driver.leftBumper(),
                  intakeStateSetter);
          spindexer =
              new V1_DoomSpiralSpindexer(
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  "Kicker",
                  "Feeder");
          shooter = new V1_DoomSpiralShooter(MotorIOTalonFX.FACTORY, MotorIOTalonFX.FACTORY);
          vision =
              new Vision(
                  VisionConfig.DEFAULT,
                  () -> FieldConstants.tagLayoutType.getLayout(),
                  V1_DoomSpiralRobotState::getHeading,
                  drive::getMeasuredChassisVelocities,
                  V1_DoomSpiralRobotState::addLocalizerVisionMeasurement,
                  new VisionCoprocessor(
                      V1_DoomSpiralConstants.LIMELIGHT_SHOOTER,
                      VisionCoprocessorHardwareLimelight4.create()),
                  new VisionCoprocessor(
                      V1_DoomSpiralConstants.LIMELIGHT_CLIMBER,
                      VisionCoprocessorHardwareLimelight4.create()));
          leds = new V1_DoomSpiralCANdle(new LEDIOCANdle(V1_DoomSpiralCANdleConstants.LED_CONFIG));
          break;

        case V1_DOOMSPIRAL_SIM:
          drive =
              new SwerveDrive(
                  V1_DoomSpiralConstants.DRIVE_CONSTANTS,
                  new GyroIO() {},
                  SwerveModuleHardware.sim(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.frontLeft(),
                      V1_DoomSpiralConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.frontRight(),
                      V1_DoomSpiralConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.backLeft(),
                      V1_DoomSpiralConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V1_DoomSpiralConstants.DRIVE_CONFIG.backRight(),
                      V1_DoomSpiralConstants.DRIVE_CONFIG),
                  V1_DoomSpiralRobotState::getGlobalPose,
                  V1_DoomSpiralRobotState::resetPose);
          updateStateAfterDrive();
          climber =
              new Climber(
                  MotorIOSim.factory(
                      Climber.simMechanism(V1_DoomSpiralClimberConstants.CLIMBER_CONSTANTS)),
                  V1_DoomSpiralClimberConstants.CLIMBER_CONSTANTS);
          intake =
              new Intake(
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V1_DoomSpiralIntakeConstants.INTAKE_ROLLER_CONSTANTS)),
                  MotorIOSim.factory(
                      FourBarLinkage.simMechanism(V1_DoomSpiralIntakeConstants.LINKAGE_CONSTANTS)),
                  Optional.empty(),
                  V1_DoomSpiralIntakeConstants.INTAKE_CONSTANTS,
                  driver.leftBumper(),
                  intakeStateSetter);
          spindexer =
              new V1_DoomSpiralSpindexer(
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V1_DoomSpiralSpindexerConstants.SPINDEXER_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V1_DoomSpiralSpindexerConstants.KICKER_ROLLER_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V1_DoomSpiralSpindexerConstants.FEEDER_ROLLER_CONSTANTS)),
                  "Kicker",
                  "Feeder");
          shooter =
              new V1_DoomSpiralShooter(
                  MotorIOSim.factory(
                      GenericFlywheel.simMechanism(V1_DoomSpiralShooterConstants.SHOOT_CONSTANTS)),
                  MotorIOSim.factory(
                      Arm.simMechanism(V1_DoomSpiralShooterConstants.HOOD_CONSTANTS)));
          leds = new V1_DoomSpiralCANdle(new LEDIOSim(V1_DoomSpiralCANdleConstants.LED_COUNT));
          vision =
              new Vision(
                  VisionConfig.DEFAULT,
                  () -> FieldConstants.tagLayoutType.getLayout(),
                  V1_DoomSpiralRobotState::getHeading,
                  drive::getMeasuredChassisVelocities,
                  V1_DoomSpiralRobotState::addLocalizerVisionMeasurement,
                  new VisionCoprocessor(
                      V1_DoomSpiralConstants.LIMELIGHT_SHOOTER,
                      VisionCoprocessorHardwareLimelight4.sim(
                          LimelightFieldMap.fromField(FieldConstants.tagLayoutType.getLayout()),
                          () -> new Pose3d(V1_DoomSpiralRobotState.getGlobalPose()))),
                  new VisionCoprocessor(
                      V1_DoomSpiralConstants.LIMELIGHT_CLIMBER,
                      VisionCoprocessorHardwareLimelight4.sim(
                          LimelightFieldMap.fromField(FieldConstants.tagLayoutType.getLayout()),
                          () -> new Pose3d(V1_DoomSpiralRobotState.getGlobalPose()))));
          break;

        default:
          break;
      }
    }

    // Fall back to no-op IOs (e.g. in replay) so every subsystem always exists
    if (drive == null) {
      drive =
          new SwerveDrive(
              V1_DoomSpiralConstants.DRIVE_CONSTANTS,
              new GyroIO() {},
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              V1_DoomSpiralRobotState::getGlobalPose,
              V1_DoomSpiralRobotState::resetPose);
      updateStateAfterDrive();
    }

    if (swank == null) {
      swank = new V1_DoomSpiralSwank(MotorIO.REPLAY_FACTORY);
    }

    if (climber == null) {
      climber =
          new Climber(MotorIO.REPLAY_FACTORY, V1_DoomSpiralClimberConstants.CLIMBER_CONSTANTS);
    }

    if (intake == null) {
      intake =
          new Intake(
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              Optional.empty(),
              V1_DoomSpiralIntakeConstants.INTAKE_CONSTANTS,
              driver.leftBumper(),
              intakeStateSetter);
    }

    if (spindexer == null) {
      spindexer =
          new V1_DoomSpiralSpindexer(
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              "Kicker",
              "Feeder");
    }

    if (shooter == null) {
      shooter = new V1_DoomSpiralShooter(MotorIO.REPLAY_FACTORY, MotorIO.REPLAY_FACTORY);
    }

    if (vision == null) {
      vision =
          new Vision(
              VisionConfig.DEFAULT,
              () -> FieldConstants.tagLayoutType.getLayout(),
              V1_DoomSpiralRobotState::getHeading,
              drive::getMeasuredChassisVelocities,
              V1_DoomSpiralRobotState::addLocalizerVisionMeasurement,
              new VisionCoprocessor(
                  V1_DoomSpiralConstants.LIMELIGHT_SHOOTER,
                  VisionCoprocessorHardwareLimelight4.replay()),
              new VisionCoprocessor(
                  V1_DoomSpiralConstants.LIMELIGHT_CLIMBER,
                  VisionCoprocessorHardwareLimelight4.replay()));
    }

    if (leds == null) {
      leds =
          new V1_DoomSpiralCANdle(
              new LEDIO() {
                @Override
                public void setControl(LEDRequest request) {}
              });
    }

    autoChooser = new LoggedNetworkChooser<>("Autonomous Modes");
    returnToMidChooser = new LoggedNetworkBoolean("ReturnToNeutralZone", true);

    leftBumpEntry.set(false);
    rightBumpEntry.set(false);
    leftTrenchEntry.set(false);
    rightTrenchEntry.set(false);

    configureButtonBindings();
    configureAutos();
  }

  /** Updates the robot state from the drive every loop, right after the drive's own periodic. */
  private void updateStateAfterDrive() {
    CommandScheduler.getInstance()
        .registerSubsystem(
            new Subsystem() {
              @Override
              public void periodic() {
                V1_DoomSpiralRobotState.periodic(drive.getYawVelocity(), drive.getOdometrySample());
              }
            });
  }

  public Supplier<PathAdjustmentMode[]> getAdjustmentModeSupplier() {
    return () -> {
      List<PathAdjustmentMode> modes = new ArrayList<>();
      if (leftBumpEntry.get()) modes.add(PathAdjustmentMode.LEFT_BUMP);
      if (rightBumpEntry.get()) modes.add(PathAdjustmentMode.RIGHT_BUMP);
      if (leftTrenchEntry.get()) modes.add(PathAdjustmentMode.LEFT_TRENCH);
      if (rightTrenchEntry.get()) modes.add(PathAdjustmentMode.RIGHT_TRENCH);
      if (modes.isEmpty()) modes.add(PathAdjustmentMode.USE_ANY_AVAILABLE);
      return modes.toArray(new PathAdjustmentMode[0]);
    };
  }

  private void configureButtonBindings() {

    drive.setDefaultCommand(
        SwerveDriveCommands.joystickDrive(
                drive,
                V1_DoomSpiralConstants.DRIVE_CONSTANTS,
                new DriveSticks(
                    () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()),
                V1_DoomSpiralRobotState::getHeading)
            .withDriverPerspective(() -> AllianceFlipUtil.apply(Rotation2d.ZERO))
            // Aim at the hub
            .with(
                driver.rightTrigger(),
                DriveBehaviors.faceHeading(
                    V1_DoomSpiralConstants.DRIVE_CONSTANTS,
                    V1_DoomSpiralRobotState::getRobotToHubAngle))
            .with(
                driver.leftTrigger().or(driver.faceLeft()),
                DriveBehaviors.faceHeading(
                    V1_DoomSpiralConstants.DRIVE_CONSTANTS, DriveCommands::getCardinalDirection))
            // Slow while deploying the climber
            .with(driver.faceLeft(), DriveBehaviors.scale(() -> 0.1))
            .build()
            .withName("joystickDriveRotationLock"));

    // Picked once per press, so a hit can't change it
    driver
        .faceLeft()
        .or(driver.leftTrigger())
        .onTrue(
            Commands.runOnce(() -> DriveCommands.pickCardinal(V1_DoomSpiralRobotState.getHeading()))
                .ignoringDisable(true)
                .withName("cardinal-direction-set"));

    driver
        .dpadDown()
        .onTrue(
            SharedCompositeCommands.resetHeading(
                    drive,
                    V1_DoomSpiralRobotState::resetPose,
                    () -> V1_DoomSpiralRobotState.getGlobalPose().getTranslation())
                .withName("driver-povDown-true"));

    driver.dpadUp().onTrue(drive.runOnce(drive::stopWithX).withName("driver-povUp"));

    driver.leftBumper().onTrue(intake.collect().withName("driver-leftBumper-true"));

    driver.faceDown().onTrue(intake.stopCollect().withName("driver-a-true"));

    driver.rightBumper().whileTrue(intake.agitate().withName("driver-rightBumper-while"));

    driver
        .faceRight()
        .whileTrue(
            V1_DoomSpiralCompositeCommands.feedCommand(shooter, spindexer)
                .withName("driver-b-while"))
        .onFalse(
            V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer)
                .withName("driver-b-false"));

    driver
        .faceLeft()
        .onTrue(
            V1_DoomSpiralCompositeCommands.deployClimber(intake, climber)
                .withName("driver-x-true"));

    driver
        .faceUp()
        .whileTrue(climber.climbSequenceL3().withName("driver-y-while"))
        .onFalse(climber.stop().withName("driver-y-false"));

    driver
        .rightTrigger()
        .whileTrue(
            V1_DoomSpiralCompositeCommands.scoreCommand(shooter, intake, spindexer)
                .withName("driver-rightTrigger-while"))
        .onFalse(
            V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer)
                .withName("driver-rightTrigger-false"));

    driver
        .topLeftPaddle()
        .whileTrue(
            V1_DoomSpiralCompositeCommands.fixedShotCommand(
                    drive,
                    shooter,
                    spindexer,
                    intake,
                    V1_DoomSpiralRobotState.FixedShots.LEFT_TRENCH.getParameters())
                .withName("driver-topLeftPaddle-while"))
        .onFalse(
            V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer)
                .withName("driver-topLeftPaddle-false"));

    driver
        .topRightPaddle()
        .whileTrue(
            V1_DoomSpiralCompositeCommands.fixedShotCommand(
                    drive,
                    shooter,
                    spindexer,
                    intake,
                    V1_DoomSpiralRobotState.FixedShots.RIGHT_TRENCH.getParameters())
                .withName("driver-topRightPaddle-while"))
        .onFalse(
            V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer)
                .withName("driver-topRightPaddle-false"));

    driver
        .bottomLeftPaddle()
        .whileTrue(
            V1_DoomSpiralCompositeCommands.fixedShotCommand(
                    drive,
                    shooter,
                    spindexer,
                    intake,
                    V1_DoomSpiralRobotState.FixedShots.HUB.getParameters())
                .withName("driver-bottomLeftPaddle-while"))
        .onFalse(
            V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer)
                .withName("driver-bottomLeftPaddle-false"));

    driver
        .bottomRightPaddle()
        .whileTrue(
            V1_DoomSpiralCompositeCommands.fixedShotCommand(
                    drive,
                    shooter,
                    spindexer,
                    intake,
                    V1_DoomSpiralRobotState.FixedShots.TOWER.getParameters())
                .withName("driver-bottomRightPaddle-while"))
        .onFalse(
            V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer)
                .withName("driver-bottomRightPaddle-false"));

    xkeys.f4().onTrue(shooter.incrementFlywheelVelocity().withName("xkeys-f4-true"));
    xkeys.f5().onTrue(shooter.decrementFlywheelVelocity().withName("xkeys-f5-true"));
    xkeys.f6().onTrue(shooter.incrementHoodAngle().withName("xkeys-f6-true"));
    xkeys.f7().onTrue(shooter.decrementHoodAngle().withName("xkeys-f7-true"));

    xkeys.d8().onTrue(climber.setPositionDefault().withName("xkeys-d8-true"));
    xkeys.d9().onTrue(climber.setPositionL1().withName("xkeys-d9-true"));
    xkeys.d10().onTrue(climber.climbSequenceL3().withName("xkeys-d10-true"));

    xkeys
        .e9()
        .whileTrue(climber.clockwiseSlow().withName("xkeys-e9-while"))
        .onFalse(climber.setVoltage(0).withName("xkeys-e9-false"));

    xkeys
        .e8()
        .whileTrue(climber.counterClockwiseSlow().withName("xkeys-e8-while"))
        .onFalse(climber.setVoltage(0).withName("xkeys-e8-false"));

    xkeys
        .e10()
        .onTrue(
            V1_DoomSpiralCompositeCommands.unClimbPostAuto(intake, climber)
                .withName("xkeys-e10-true"));

    xkeys
        .b4()
        .whileTrue(
            spindexer
                .setVoltage(V1_DoomSpiralSpindexerConstants.SPINDEXER_SLOW_VOLTAGE)
                .withName("xkeys-b4-while"))
        .onFalse(spindexer.setVoltage(0).withName("xkeys-b4-false"));

    xkeys
        .b5()
        .whileTrue(
            spindexer
                .setVoltage(-V1_DoomSpiralSpindexerConstants.SPINDEXER_SLOW_VOLTAGE)
                .withName("xkeys-b5-while"))
        .onFalse(spindexer.setVoltage(0).withName("xkeys-b5-false"));

    xkeys.b6().onTrue(spindexer.increaseSpindexerVoltage().withName("xkeys-b6-true"));
    xkeys.b7().onTrue(spindexer.decreaseSpindexerVoltage().withName("xkeys-b7-true"));
    xkeys.c6().onTrue(spindexer.increaseFeederVoltage().withName("xkeys-c6-true"));
    xkeys.c7().onTrue(spindexer.decreaseFeederVoltage().withName("xkeys-c7-true"));

    xkeys.h8().onTrue(climber.resetClimberZero().withName("xkeys-h8-true"));
    xkeys.h9().onTrue(intake.resetIntakeZero().withName("xkeys-h9-true"));
    xkeys.h10().whileTrue(shooter.zeroHood().withName("xkeys-h10-while"));

    xkeys.g8().whileTrue(drive.run(drive::stopWithX).withName("xkeys-g8"));

    xkeys
        .b10()
        .whileTrue(
            SharedCompositeCommands.resetHeading(
                    drive,
                    V1_DoomSpiralRobotState::resetPose,
                    () -> V1_DoomSpiralRobotState.getGlobalPose().getTranslation())
                .withName("xkeys-b10-while"));

    xkeys
        .b1()
        .onTrue(intake.stopRollerOverride().alongWith(intake.stow()).withName("xkeys-b1-true"));
    xkeys.b3().onTrue(intake.decrementStowOffset().withName("xkeys-b3-true"));
    xkeys.b2().onTrue(intake.incrementStowOffset().withName("xkeys-b2-true"));

    xkeys
        .c1()
        .onTrue(intake.deploy().alongWith(intake.stopRollerOverride()).withName("xkeys-c1-true"));
    xkeys.c3().onTrue(intake.decrementCollectOffset().withName("xkeys-c3-true"));
    xkeys.c2().onTrue(intake.incrementCollectOffset().withName("xkeys-c2-true"));

    xkeys
        .d1()
        .whileTrue(
            intake
                .setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.INTAKE_VOLTAGE)
                .withName("xkeys-d1-while"))
        .onFalse(intake.stopRollerOverride().withName("xkeys-d1-false"));

    xkeys
        .d2()
        .whileTrue(
            intake
                .setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.EXTAKE_VOLTAGE)
                .withName("xkeys-d2-while"))
        .onFalse(intake.stopRollerOverride().withName("xkeys-d2-false"));

    xkeys.e1().onTrue(intake.increaseSpeedOffset().withName("xkeys-e1-true"));
    xkeys.e2().onTrue(intake.decreaseSpeedOffset().withName("xkeys-e2-true"));

    xkeys
        .f1()
        .whileTrue(
            intake
                .setLinkageVoltage(-V1_DoomSpiralIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("xkeys-f1-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("xkeys-f1-false"));

    xkeys
        .f2()
        .whileTrue(
            intake
                .setLinkageVoltage(V1_DoomSpiralIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("xkeys-f2-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("xkeys-f2-false"));

    xkeys
        .g1()
        .or(xkeys.g2().or(xkeys.g3()))
        .whileTrue(intake.agitate().withName("xkeys-g1-g2-g3-while"));

    operator
        .leftTrigger()
        .onTrue(intake.stopRollerOverride().alongWith(intake.stow()).withName("op-lt"));
    operator
        .rightTrigger()
        .onTrue(intake.deploy().alongWith(intake.stopRollerOverride()).withName("op-rt"));
    operator
        .leftBumper()
        .whileTrue(
            intake
                .setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.INTAKE_VOLTAGE)
                .withName("op-lb-while"))
        .onFalse(intake.stopRollerOverride().withName("op-lb-false"));
    operator
        .rightBumper()
        .whileTrue(
            intake
                .setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.EXTAKE_VOLTAGE)
                .withName("op-rb-while"))
        .onFalse(intake.stopRollerOverride().withName("op-rb-false"));

    operator.getHID().povUp().onTrue(climber.setPositionDefault().withName("op-povUp"));
    operator.getHID().povDown().onTrue(climber.resetClimberZero().withName("op-povDown"));

    operator
        .getHID()
        .povRight()
        .whileTrue(climber.clockwiseSlow().withName("op-povRight-while"))
        .onFalse(climber.setVoltage(0).withName("op-povRight-false"));

    operator
        .getHID()
        .povLeft()
        .whileTrue(climber.counterClockwiseSlow().withName("op-povLeft-while"))
        .onFalse(climber.setVoltage(0).withName("op-povLeft-false"));

    operator.y().onTrue(shooter.incrementFlywheelVelocity().withName("op-y-true"));
    operator.x().onTrue(shooter.decrementFlywheelVelocity().withName("op-x-true"));
    operator.b().onTrue(shooter.incrementHoodAngle().withName("op-b-true"));
    operator.a().onTrue(shooter.decrementHoodAngle().withName("op-a-true"));

    operator
        .leftStick()
        .whileTrue(
            intake
                .setLinkageVoltage(-V1_DoomSpiralIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("op-ls-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("op-ls-false"));

    operator
        .rightStick()
        .whileTrue(
            intake
                .setLinkageVoltage(V1_DoomSpiralIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("op-rs-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("op-rs-false"));

    operator.start().onTrue(intake.resetIntakeZero().withName("op-start"));

    operator
        .back()
        .whileTrue(
            spindexer
                .setVoltage(-V1_DoomSpiralSpindexerConstants.SPINDEXER_SLOW_VOLTAGE)
                .withName("op-back-while"))
        .onFalse(spindexer.setVoltage(0).withName("op-back-false"));
  }

  private void configureAutos() {
    autoChooser.addDefault("Nothing", Commands.none());

    autoChooser.add("Characterize: Hood", shooter.characterizeHood());
    autoChooser.add("Characterize: Flywheel", shooter.characterizeFlywheel());
    autoChooser.add("Characterize: Intake Linkage", intake.characterizeLinkage());
    autoChooser.add("Characterize: Climber", climber.characterize());

    autoChooser.add(
        "Left Trench Simple",
        V1_DoomSpiralAutoTrenchSimple.getAutoRoutine(
            drive, intake, shooter, spindexer, returnToMidChooser, false));
    autoChooser.add(
        "Left Trench Anti Bucks",
        V1_DoomSpiralAutoTrench.getAutoRoutine(
            drive,
            intake,
            shooter,
            spindexer,
            returnToMidChooser,
            getAdjustmentModeSupplier(),
            "V1_LEFT_TRENCH_ANTI_BUCKS",
            false));
    autoChooser.add(
        "Right Trench Simple",
        V1_DoomSpiralAutoTrenchSimple.getAutoRoutine(
            drive, intake, shooter, spindexer, returnToMidChooser, true));
    autoChooser.add(
        "Right Trench Anti Bucks",
        V1_DoomSpiralAutoTrench.getAutoRoutine(
            drive,
            intake,
            shooter,
            spindexer,
            returnToMidChooser,
            getAdjustmentModeSupplier(),
            "V1_RIGHT_TRENCH_ANTI_BUCKS",
            true));
    autoChooser.add(
        "Depot And Back Hub",
        V1_DoomSpiralAutoDepotAndBackHub.getAutoRoutine(drive, intake, shooter, spindexer));
    autoChooser.add(
        "Climb", V1_DoomSpiralAutoClimb.getAutoRoutine(drive, intake, shooter, spindexer, climber));
    autoChooser.add(
        "Left Trench Simple Crosses",
        V1_DoomSpiralAutoTrench.getAutoRoutine(
            drive,
            intake,
            shooter,
            spindexer,
            returnToMidChooser,
            getAdjustmentModeSupplier(),
            "V1_LEFT_TRENCH_SIMPLE_CROSSES",
            false));
    autoChooser.add(
        "Right Trench Simple Crosses",
        V1_DoomSpiralAutoTrench.getAutoRoutine(
            drive,
            intake,
            shooter,
            spindexer,
            returnToMidChooser,
            getAdjustmentModeSupplier(),
            "V1_RIGHT_TRENCH_SIMPLE_CROSSES",
            true));
    autoChooser.add(
        "Left Trench Anti Bucks Crosses",
        V1_DoomSpiralAutoTrench.getAutoRoutine(
            drive,
            intake,
            shooter,
            spindexer,
            returnToMidChooser,
            getAdjustmentModeSupplier(),
            "V1_LEFT_TRENCH_ANTI_BUCKS_CROSSES",
            false));
    autoChooser.add(
        "Right Trench Anti Bucks Crosses",
        V1_DoomSpiralAutoTrench.getAutoRoutine(
            drive,
            intake,
            shooter,
            spindexer,
            returnToMidChooser,
            getAdjustmentModeSupplier(),
            "V1_RIGHT_TRENCH_ANTI_BUCKS_CROSSES",
            true));
  }

  @Override
  public void robotPeriodic() {
    Logger.recordOutput(
        "Mechanism 3d",
        V1_DoomSpiralMechanism3d.getPoses(
            spindexer.getSpindexerPosition(), climber.getArmPosition(), intake));

    String autoName = selectedAutoName.get();
    boolean flipped = AllianceFlipUtil.shouldFlip();

    if (!autoName.equals(lastPublishedAuto) || flipped != lastPublishedFlipped) {
      Pose2d[] trajectory = autoTrajectories.getOrDefault(autoName, new Pose2d[0]);
      if (flipped) {
        trajectory = Arrays.stream(trajectory).map(AllianceFlipUtil::apply).toArray(Pose2d[]::new);
      }
      V1_DoomSpiralRobotState.setAutoTrajectory(trajectory);

      lastPublishedAuto = autoName;
      lastPublishedFlipped = flipped;
    }
  }

  @Override
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
