package first.robot.v2_Turnover;

import static org.wpilib.units.Units.Radians;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.team190.gompeilib.command.ContinuousConditionalCommand;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightFieldMap;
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
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixOdometryThread;
import edu.wpi.team190.gompeilib.robot.RobotContainer;
import edu.wpi.team190.gompeilib.robot.RobotMode;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheel;
import edu.wpi.team190.gompeilib.robot.mechanisms.hood.GenericHood;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkage;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import edu.wpi.team190.gompeilib.robot.mechanisms.turret.Turret;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveModuleHardware;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveBehaviors;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveSticks;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.JoystickDrive;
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
import first.robot.shared.subsystems.intake.Intake;
import first.robot.shared.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.util.AllianceFlipUtil;
import first.robot.util.FuelSimulator;
import first.robot.v2_Turnover.commands.V2_TurnoverCompositeCommands;
import first.robot.v2_Turnover.commands.autonomous.*;
import first.robot.v2_Turnover.subsystems.clopper.V2_TurnoverClopper;
import first.robot.v2_Turnover.subsystems.clopper.V2_TurnoverClopperConstants;
import first.robot.v2_Turnover.subsystems.intake.V2_TurnoverIntakeConstants;
import first.robot.v2_Turnover.subsystems.leds.V2_TurnoverCANdle;
import first.robot.v2_Turnover.subsystems.leds.V2_TurnoverCANdleConstants;
import first.robot.v2_Turnover.subsystems.shooter.V2_TurnoverShooter;
import first.robot.v2_Turnover.subsystems.shooter.V2_TurnoverShooterConstants;
import first.robot.v2_Turnover.subsystems.shooter.V2_TurnoverSimFuelCount;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;

public class V2_TurnoverRobotContainer implements RobotContainer {
  private SwerveDrive drive;
  private V2_TurnoverClopper clopper;

  @SuppressWarnings("unused")
  private Vision vision;

  @SuppressWarnings("unused")
  private V2_TurnoverCANdle leds;

  private V2_TurnoverShooter shooter;
  private Intake intake;
  private FuelSimulator fuelSimulator;
  private V2_TurnoverSimFuelCount simFuelCount;

  private boolean staticShooter = false;

  private final LoggedNetworkChooser<Command> autoChooser;

  private final XboxElite2Input driver = new XboxElite2Input(0);
  private final XKeysInput xkeys = new XKeysInput(1);

  private final Map<LoggedNetworkBoolean, PathAdjustmentMode> pathAdjustmentModeMap;

  public V2_TurnoverRobotContainer() {
    Intake.IntakeStateSetter intakeStateSetter =
        new Intake.IntakeStateSetter(
            V2_TurnoverRobotState.getLedStates()::setIntakeIn,
            V2_TurnoverRobotState.getLedStates()::setIntakeCollecting,
            s -> {},
            V2_TurnoverRobotState.getLedStates()::setIntakeSlowRolling);

    if (Constants.getMode() != RobotMode.REPLAY) {
      switch (RobotConfig.ROBOT) {
        case V2_Turnover:
          PhoenixOdometryThread odometryThread =
              PhoenixOdometryThread.getInstance(V2_TurnoverConstants.DRIVE_CONSTANTS);
          drive =
              new SwerveDrive(
                  V2_TurnoverConstants.DRIVE_CONSTANTS,
                  new GyroIOPigeon2(
                      V2_TurnoverConstants.DRIVE_CONSTANTS.gyroConfig(),
                      odometryThread,
                      V2_TurnoverRobotState::setHeadingUpdateTimestamp),
                  SwerveModuleHardwareTalonFX.create(
                      V2_TurnoverConstants.DRIVE_CONFIG.frontLeft(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V2_TurnoverConstants.DRIVE_CONFIG.frontRight(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V2_TurnoverConstants.DRIVE_CONFIG.backLeft(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V2_TurnoverConstants.DRIVE_CONFIG.backRight(), odometryThread),
                  V2_TurnoverRobotState::getGlobalPose,
                  V2_TurnoverRobotState::resetPose);
          intake =
              new Intake(
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  Optional.empty(),
                  V2_TurnoverIntakeConstants.INTAKE_CONSTANTS,
                  driver.leftBumper(),
                  intakeStateSetter);
          clopper =
              new V2_TurnoverClopper(
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY);
          shooter =
              new V2_TurnoverShooter(
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  MotorIOTalonFX.FACTORY,
                  drive::getMeasuredChassisVelocities,
                  () -> staticShooter);
          vision =
              new Vision(
                  VisionConfig.DEFAULT,
                  () -> FieldConstants.tagLayoutType.getLayout(),
                  V2_TurnoverRobotState::getHeading,
                  drive::getMeasuredChassisVelocities,
                  V2_TurnoverRobotState::addLocalizerVisionMeasurement,
                  new VisionCoprocessor(
                      V2_TurnoverConstants.LIMELIGHT_INTAKE,
                      VisionCoprocessorHardwareLimelight4.create()),
                  new VisionCoprocessor(
                      V2_TurnoverConstants.LIMELIGHT_LEFT,
                      VisionCoprocessorHardwareLimelight4.create()),
                  new VisionCoprocessor(
                      V2_TurnoverConstants.LIMELIGHT_RIGHT,
                      VisionCoprocessorHardwareLimelight4.create()));
          leds = new V2_TurnoverCANdle(new LEDIOCANdle(V2_TurnoverCANdleConstants.LED_CONFIG));
          break;

        case V2_Turnover_SIM:
          drive =
              new SwerveDrive(
                  V2_TurnoverConstants.DRIVE_CONSTANTS,
                  new GyroIO() {},
                  SwerveModuleHardware.sim(
                      V2_TurnoverConstants.DRIVE_CONFIG.frontLeft(),
                      V2_TurnoverConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V2_TurnoverConstants.DRIVE_CONFIG.frontRight(),
                      V2_TurnoverConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V2_TurnoverConstants.DRIVE_CONFIG.backLeft(),
                      V2_TurnoverConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V2_TurnoverConstants.DRIVE_CONFIG.backRight(),
                      V2_TurnoverConstants.DRIVE_CONFIG),
                  V2_TurnoverRobotState::getGlobalPose,
                  V2_TurnoverRobotState::resetPose);
          intake =
              new Intake(
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V2_TurnoverIntakeConstants.INTAKE_ROLLER_CONSTANTS)),
                  MotorIOSim.factory(
                      FourBarLinkage.simMechanism(V2_TurnoverIntakeConstants.LINKAGE_CONSTANTS)),
                  Optional.empty(),
                  V2_TurnoverIntakeConstants.INTAKE_CONSTANTS,
                  driver.leftBumper(),
                  intakeStateSetter);
          clopper =
              new V2_TurnoverClopper(
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V2_TurnoverClopperConstants.ROLLER_FLOOR_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V2_TurnoverClopperConstants.BALL_TUNNEL_TOP_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V2_TurnoverClopperConstants.BALL_TUNNEL_BOTTOM_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V2_TurnoverClopperConstants.BALLS_TO_THE_WALL_CONSTANTS)));
          shooter =
              new V2_TurnoverShooter(
                  MotorIOSim.factory(
                      Turret.simMechanism(V2_TurnoverShooterConstants.TURRET_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericHood.simMechanism(V2_TurnoverShooterConstants.HOOD_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericFlywheel.simMechanism(V2_TurnoverShooterConstants.SHOOT_CONSTANTS)),
                  drive::getMeasuredChassisVelocities,
                  () -> staticShooter);
          leds = new V2_TurnoverCANdle(new LEDIOSim(V2_TurnoverCANdleConstants.LED_COUNT));
          vision =
              new Vision(
                  VisionConfig.DEFAULT,
                  () -> FieldConstants.tagLayoutType.getLayout(),
                  V2_TurnoverRobotState::getHeading,
                  drive::getMeasuredChassisVelocities,
                  V2_TurnoverRobotState::addLocalizerVisionMeasurement,
                  new VisionCoprocessor(
                      V2_TurnoverConstants.LIMELIGHT_INTAKE,
                      VisionCoprocessorHardwareLimelight4.sim(
                          LimelightFieldMap.fromField(FieldConstants.tagLayoutType.getLayout()),
                          () -> new Pose3d(V2_TurnoverRobotState.getGlobalPose()))),
                  new VisionCoprocessor(
                      V2_TurnoverConstants.LIMELIGHT_LEFT,
                      VisionCoprocessorHardwareLimelight4.sim(
                          LimelightFieldMap.fromField(FieldConstants.tagLayoutType.getLayout()),
                          () -> new Pose3d(V2_TurnoverRobotState.getGlobalPose()))),
                  new VisionCoprocessor(
                      V2_TurnoverConstants.LIMELIGHT_RIGHT,
                      VisionCoprocessorHardwareLimelight4.sim(
                          LimelightFieldMap.fromField(FieldConstants.tagLayoutType.getLayout()),
                          () -> new Pose3d(V2_TurnoverRobotState.getGlobalPose()))));
          break;

        default:
          break;
      }
    }

    // Fall back to no-op IOs (e.g. in replay) so every subsystem always exists
    if (drive == null) {
      drive =
          new SwerveDrive(
              V2_TurnoverConstants.DRIVE_CONSTANTS,
              new GyroIO() {},
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              V2_TurnoverRobotState::getGlobalPose,
              V2_TurnoverRobotState::resetPose);
    }
    updateStateAfterDrive();

    if (intake == null) {
      intake =
          new Intake(
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              Optional.empty(),
              V2_TurnoverIntakeConstants.INTAKE_CONSTANTS,
              driver.leftBumper(),
              intakeStateSetter);
    }
    if (clopper == null) {
      clopper =
          new V2_TurnoverClopper(
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY);
    }
    if (shooter == null) {
      shooter =
          new V2_TurnoverShooter(
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              MotorIO.REPLAY_FACTORY,
              drive::getMeasuredChassisVelocities,
              () -> staticShooter);
    }
    if (vision == null) {
      vision =
          new Vision(
              VisionConfig.DEFAULT,
              () -> FieldConstants.tagLayoutType.getLayout(),
              V2_TurnoverRobotState::getHeading,
              drive::getMeasuredChassisVelocities,
              V2_TurnoverRobotState::addLocalizerVisionMeasurement,
              new VisionCoprocessor(
                  V2_TurnoverConstants.LIMELIGHT_INTAKE,
                  VisionCoprocessorHardwareLimelight4.replay()),
              new VisionCoprocessor(
                  V2_TurnoverConstants.LIMELIGHT_LEFT,
                  VisionCoprocessorHardwareLimelight4.replay()),
              new VisionCoprocessor(
                  V2_TurnoverConstants.LIMELIGHT_RIGHT,
                  VisionCoprocessorHardwareLimelight4.replay()));
    }
    if (leds == null) {
      leds =
          new V2_TurnoverCANdle(
              new LEDIO() {
                @Override
                public void setControl(LEDRequest request) {}
              });
    }

    pathAdjustmentModeMap = new HashMap<>();
    pathAdjustmentModeMap.put(
        new LoggedNetworkBoolean("PathAdjustmentMode/Left Bump", false),
        PathAdjustmentMode.LEFT_BUMP);
    pathAdjustmentModeMap.put(
        new LoggedNetworkBoolean("PathAdjustmentMode/Right Bump", false),
        PathAdjustmentMode.RIGHT_BUMP);
    pathAdjustmentModeMap.put(
        new LoggedNetworkBoolean("PathAdjustmentMode/Left Trench", false),
        PathAdjustmentMode.LEFT_TRENCH);
    pathAdjustmentModeMap.put(
        new LoggedNetworkBoolean("PathAdjustmentMode/Right Trench", false),
        PathAdjustmentMode.RIGHT_TRENCH);

    autoChooser = new LoggedNetworkChooser<>("Autonomous Modes");
    configureButtonBindings();
    configureAutos();
    configureFuelSim();
  }

  /** Updates the robot state from the drive every loop, right after the drive's own periodic. */
  private void updateStateAfterDrive() {
    CommandScheduler.getInstance()
        .registerSubsystem(
            new Subsystem() {
              @Override
              public void periodic() {
                V2_TurnoverRobotState.periodic(
                    drive.getYawVelocity(),
                    drive.getOdometrySamples(),
                    shooter.getTurretRotation(),
                    shooter.isTurretWrapping(),
                    drive.getMeasuredChassisVelocities(),
                    intake.isIntakeAtStow(),
                    driver.rightBumper().getAsBoolean());
              }
            });
  }

  private JoystickDrive.Builder joystickDrive() {
    return SwerveDriveCommands.joystickDrive(
            drive,
            V2_TurnoverConstants.DRIVE_CONSTANTS,
            new DriveSticks(
                () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()),
            V2_TurnoverRobotState::getHeading)
        .withDriverPerspective(() -> AllianceFlipUtil.apply(Rotation2d.ZERO));
  }

  /**
   * The robot heading that points the static turret at the hub, or at the feed target outside the
   * alliance zone.
   */
  private Rotation2d staticShooterHeading() {
    Pose2d robotPose = V2_TurnoverRobotState.getShootLookaheadPose();
    var robotToTurret = V2_TurnoverShooterConstants.TURRET_CONSTANTS.robotToTurretTransform;
    return (V2_TurnoverRobotState.isInAllianceZone()
            ? AllianceFlipUtil.apply(FieldConstants.Hub.topCenterPoint.toTranslation2d())
            : V2_TurnoverRobotState.getFeedTranslation())
        .minus(
            robotPose
                .transformBy(
                    new Transform2d(robotToTurret.getX(), robotToTurret.getY(), Rotation2d.ZERO))
                .getTranslation())
        .getAngle()
        .orElse(robotPose.getRotation())
        .minus(shooter.getTurretRotation().plus(robotToTurret.getRotation().toRotation2d()));
  }

  private void configureFuelSim() {

    fuelSimulator = new FuelSimulator("FuelSim");
    if (Constants.getMode() == RobotMode.SIM) {
      simFuelCount = new V2_TurnoverSimFuelCount(8);

      fuelSimulator.registerRobot(
          V2_TurnoverConstants.DRIVE_CONFIG.bumperWidth(),
          V2_TurnoverConstants.DRIVE_CONFIG.bumperLength(),
          Units.inchesToMeters(6.0),
          V2_TurnoverRobotState::getGlobalPose,
          () ->
              new ChassisVelocities(
                  drive.getFieldRelativeVelocity().getX(),
                  drive.getFieldRelativeVelocity().getY(),
                  drive.getMeasuredChassisVelocities().omega));

      fuelSimulator.registerIntake(
          V2_TurnoverIntakeConstants.LINKAGE_OFFSET.getX() - Units.inchesToMeters(4),
          V2_TurnoverIntakeConstants.LINKAGE_OFFSET.getX(),
          -V2_TurnoverConstants.DRIVE_CONFIG.bumperWidth() / 2,
          V2_TurnoverConstants.DRIVE_CONFIG.bumperWidth() / 2,
          () ->
              intake.getIntakeState().equals(IntakeState.INTAKE)
                  && intake.atGoal()
                  && simFuelCount.getFuelStored() < V2_TurnoverSimFuelCount.getCapacity(),
          () ->
              simFuelCount.setFuelStored(
                  Math.min(
                      simFuelCount.getFuelStored() + 1, V2_TurnoverSimFuelCount.getCapacity())));

      fuelSimulator.registerShooter(
          () -> simFuelCount.getFuelStored() > 0 && !V2_TurnoverRobotState.isProhibitShot(),
          () -> simFuelCount.setFuelStored(simFuelCount.getFuelStored() - 1),
          shooter::getHoodAngle,
          shooter::getTurretPosition,
          shooter::getFlywheelVelocity,
          V2_TurnoverConstants.ROBOT_TO_SHOOTER_TRANSFORM.getMeasureZ());

      fuelSimulator.setSubticks(1);
      fuelSimulator.start();
      fuelSimulator.spawnStartingFuel();
      fuelSimulator.enableAirResistance();

      fuelSimulator.start();
      RobotModeTriggers.autonomous()
          .onTrue(
              Commands.runOnce(
                  () -> {
                    fuelSimulator.clearFuel();
                    fuelSimulator.spawnStartingFuel();
                    simFuelCount.setFuelStored(8);
                  }));
    } else {
      fuelSimulator.stop();
    }
  }

  public Supplier<PathAdjustmentMode[]> getAdjustmentModeSupplier() {
    return () ->
        pathAdjustmentModeMap.entrySet().stream()
            .filter(entry -> entry.getKey().get())
            .map(Map.Entry::getValue)
            .collect(
                Collectors.collectingAndThen(
                    Collectors.<PathAdjustmentMode>toList(),
                    (List<PathAdjustmentMode> list) -> {
                      if (list.isEmpty()) {
                        list.add(PathAdjustmentMode.USE_ANY_AVAILABLE);
                      }
                      return list;
                    }))
            .toArray(PathAdjustmentMode[]::new);
  }

  private void configureAutos() {
    // Named commands that are used during the paths
    NamedCommands.registerCommand(
        "SCORE_OR_FEED",
        V2_TurnoverCompositeCommands.scoreOrFeedCommand(shooter, clopper, () -> false));

    NamedCommands.registerCommand(
        "SCORE_NO_ROLLER",
        V2_TurnoverCompositeCommands.scoreOrFeedCommand(shooter, clopper, () -> false)
            .alongWith(intake.setOverrideRollerVoltage(0)));

    NamedCommands.registerCommand("STOP_OVERRIDE_ROLLER", intake.stopRollerOverride());

    NamedCommands.registerCommand(
        "SCORE_AGITATE_OP_1",
        shooter
            .setGoal(V2_TurnoverShooterConstants.ShooterGoal.SCORE)
            .alongWith(
                clopper.intake(),
                Commands.sequence(
                    Commands.waitSeconds(0.25),
                    intake
                        .setLinkageVoltage(-V2_TurnoverIntakeConstants.LINKAGE_SLOW_VOLTAGE / 2)
                        .alongWith(intake.stopRollerOverride()),
                    Commands.waitSeconds(5),
                    intake.deploy())));

    NamedCommands.registerCommand(
        "SCORE_AGITATE_OP_2",
        V2_TurnoverCompositeCommands.scoreOrFeedCommand(shooter, clopper, () -> false)
            .alongWith(
                Commands.sequence(
                    intake.stopRollerOverride(),
                    Commands.waitSeconds(.25),
                    intake
                        .setLinkageVoltage(-V2_TurnoverIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                        .alongWith(intake.stopRollerOverride()),
                    Commands.waitSeconds(1.5),
                    intake.deploy())));

    NamedCommands.registerCommand("HOLD", V2_TurnoverCompositeCommands.hold(clopper, shooter));

    NamedCommands.registerCommand(
        "HOLD_WHILE_INTAKE",
        V2_TurnoverCompositeCommands.hold(clopper, shooter)
            .alongWith(intake.setOverrideRollerVoltage(V2_TurnoverIntakeConstants.INTAKE_VOLTAGE))
            .withName("HOLD_WHILE_INTAKE"));

    NamedCommands.registerCommand(
        "DEPLOY",
        intake
            .deploy()
            .alongWith(intake.setOverrideRollerVoltage(V2_TurnoverIntakeConstants.INTAKE_VOLTAGE)));

    NamedCommands.registerCommand("STOP_ROLLER", intake.setOverrideRollerVoltage(0));

    CommandScheduler.getInstance()
        .schedule(
            FollowPathCommand.warmupCommand(),
            PathfindingCommand.warmupCommand(),
            intake.deploy().ignoringDisable(true));

    autoChooser.addDefault("Do Nothing", Commands.none());

    // Characterizations of the closed-loop mechanisms print each one's plant and gains when they
    // finish
    autoChooser.add(
        "Characterize: Drive",
        SwerveDriveCommands.feedforwardCharacterization(
            drive, V2_TurnoverConstants.DRIVE_CHARACTERIZATION));
    autoChooser.add(
        "Wheel Radius Characterization",
        SwerveDriveCommands.wheelRadiusCharacterization(
            drive, V2_TurnoverConstants.DRIVE_CONSTANTS));
    autoChooser.add("Characterize: Intake Linkage", intake.characterizeLinkage());
    autoChooser.add("Characterize: Hood", shooter.characterizeHood());
    autoChooser.add("Characterize: Flywheel", shooter.characterizeFlywheel());
    autoChooser.add("Characterize: Turret", shooter.characterizeTurret());
    autoChooser.add(
        "Intake Agitate",
        intake
            .deploy()
            .andThen(intake.waitUntilIntakeAtGoal(), intake.stow(), intake.waitUntilIntakeAtGoal())
            .repeatedly());
    autoChooser.add(
        "Shooter Hood Agitate",
        Commands.sequence(
                shooter.setHoodAngle(V2_TurnoverShooterConstants.HOOD_MIN_ANGLE),
                shooter.waitUntilHoodAtGoal(),
                shooter.setHoodAngle(V2_TurnoverShooterConstants.HOOD_MAX_ANGLE),
                shooter.waitUntilHoodAtGoal())
            .repeatedly());
    autoChooser.add(
        "Shooter Turret Agitate",
        shooter
            .setTurretGoal(V2_TurnoverShooterConstants.TURRET_MAX_ANGLE)
            .andThen(
                shooter.waitUntilTurretAtGoal(),
                shooter.setTurretGoal(V2_TurnoverShooterConstants.TURRET_MIN_ANGLE),
                shooter.waitUntilTurretAtGoal())
            .repeatedly());

    autoChooser.add(
        "Left OP",
        V2_TurnoverAutoLeftOP.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Right OP",
        V2_TurnoverAutoRightOP.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Right OP Bucks",
        V2_TurnoverAutoRightOPBucks.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Left OP Bucks",
        V2_TurnoverAutoLeftOPBucks.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Left Half",
        V2_TurnoverAutoLeftHalf.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Right Half",
        V2_TurnoverAutoRightHalf.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add("Depot", V2_TurnoverAutoDepot.getAutoRoutine(drive, intake, clopper, shooter));
    autoChooser.add(
        "Feed Full Right",
        V2_TurnoverAutoFollowFeedFullRight.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Feed Full Left",
        V2_TurnoverAutoFollowFeedFullLeft.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Feed Middle Right",
        V2_TurnoverAutoFollowFeedMiddleRight.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Feed Middle Left",
        V2_TurnoverAutoFollowFeedMiddleLeft.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Follow Depot",
        V2_TurnoverAutoFollowDepot.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));
    autoChooser.add(
        "Follow Depot BC",
        V2_TurnoverAutoFollowDepotBC.getAutoRoutine(
            drive, intake, clopper, shooter, getAdjustmentModeSupplier()));

    PathPlannerLogging.setLogActivePathCallback(
        l -> Logger.recordOutput("Auto/PathPlanner/Path", l.toArray(Pose2d[]::new)));
    PathPlannerLogging.setLogTargetPoseCallback(
        p -> Logger.recordOutput("Auto/PathPlanner/Target", p));
  }

  private void configureButtonBindings() {
    Trigger invertScoreLocation = driver.dpadRight();
    driver.dpadUp().onTrue(drive.runOnce(drive::stopWithX).withName("driver-povUp"));

    xkeys.g8().whileTrue(drive.run(drive::stopWithX).withName("xkeys-g8"));

    drive.setDefaultCommand(
        new ContinuousConditionalCommand(
                joystickDrive()
                    // Turn the robot so the static turret faces the target, unless shooting
                    .with(
                        driver.rightBumper().negate(),
                        DriveBehaviors.faceHeading(
                            V2_TurnoverConstants.DRIVE_CONSTANTS,
                            this::staticShooterHeading,
                            V2_TurnoverRobotState::getTurretVelocity))
                    .with(
                        driver.leftTrigger(),
                        DriveBehaviors.faceHeading(
                            V2_TurnoverConstants.DRIVE_CONSTANTS,
                            DriveCommands::getCardinalDirection))
                    .with(driver.rightTrigger(), DriveBehaviors.scale(DriveCommands::getSlowFactor))
                    .build(),
                joystickDrive()
                    .with(
                        driver.leftTrigger(),
                        DriveBehaviors.faceHeading(
                            V2_TurnoverConstants.DRIVE_CONSTANTS,
                            DriveCommands::getCardinalDirection))
                    .with(driver.rightTrigger(), DriveBehaviors.scale(DriveCommands::getSlowFactor))
                    .build(),
                () -> staticShooter)
            .withName("joystick-drive"));

    // Picked once per press, so a hit can't change it
    driver
        .leftTrigger()
        .onTrue(
            Commands.runOnce(() -> DriveCommands.pickCardinal(V2_TurnoverRobotState.getHeading()))
                .ignoringDisable(true)
                .withName("cardinal-direction-set"));

    xkeys.b9().onTrue(DriveCommands.decrementSlowFactor().withName("xkeys-b10-true"));

    driver
        .dpadDown()
        .onTrue(
            SharedCompositeCommands.resetHeading(
                    drive,
                    V2_TurnoverRobotState::resetPose,
                    () -> V2_TurnoverRobotState.getGlobalPose().getTranslation())
                .withName("driver-povDown-true"));

    driver.leftBumper().onTrue(intake.collect().withName("driver-leftBumper-true"));

    driver
        .rightBumper()
        .whileTrue(
            V2_TurnoverCompositeCommands.scoreOrFeedCommand(shooter, clopper, invertScoreLocation)
                .withName("driver-rightBumper-while"))
        .onFalse(
            V2_TurnoverCompositeCommands.hold(clopper, shooter)
                .withName("driver-rightBumper-false"));
    xkeys
        .b8()
        .whileTrue(
            V2_TurnoverCompositeCommands.scoreOrFeedCommand(shooter, clopper, invertScoreLocation)
                .withName("xkeys-b8-while"))
        .onFalse(V2_TurnoverCompositeCommands.hold(clopper, shooter).withName("xkeys-b8-false"));

    xkeys
        .b10()
        .onTrue(
            V2_TurnoverCompositeCommands.holdAndIntake(clopper, shooter, intake)
                .withName("xkeys-b10-true"));

    driver
        .topLeftPaddle()
        .whileTrue(
            V2_TurnoverCompositeCommands.fixedShotCommand(
                    shooter, clopper, V2_TurnoverRobotState.FixedShots.LEFT_TRENCH)
                .withName("driver-topLeftPaddle-while"))
        .onFalse(
            V2_TurnoverCompositeCommands.hold(clopper, shooter)
                .withName("driver-topLeftPaddle-false"));

    driver
        .topRightPaddle()
        .whileTrue(
            V2_TurnoverCompositeCommands.fixedShotCommand(
                    shooter, clopper, V2_TurnoverRobotState.FixedShots.RIGHT_TRENCH)
                .withName("driver-topRightPaddle-while"))
        .onFalse(
            V2_TurnoverCompositeCommands.hold(clopper, shooter)
                .withName("driver-topRightPaddle-false"));

    driver
        .bottomLeftPaddle()
        .whileTrue(
            V2_TurnoverCompositeCommands.fixedShotCommand(
                    shooter, clopper, V2_TurnoverRobotState.FixedShots.LEFT_CORNER)
                .withName("driver-topLeftPaddle-while"))
        .onFalse(
            V2_TurnoverCompositeCommands.hold(clopper, shooter)
                .withName("driver-topLeftPaddle-false"));

    driver
        .bottomRightPaddle()
        .whileTrue(
            V2_TurnoverCompositeCommands.fixedShotCommand(
                    shooter, clopper, V2_TurnoverRobotState.FixedShots.RIGHT_CORNER)
                .withName("driver-topRightPaddle-while"))
        .onFalse(
            V2_TurnoverCompositeCommands.hold(clopper, shooter)
                .withName("driver-topRightPaddle-false"));

    driver
        .faceDown()
        .whileTrue(
            intake
                .setOverrideRollerVoltage(-V2_TurnoverIntakeConstants.INTAKE_VOLTAGE)
                .withName("driver-a-while"))
        .onFalse(intake.stopRollerOverride().withName("driver-a-false"));

    driver
        .faceRight()
        .whileTrue(
            V2_TurnoverCompositeCommands.fixedShotCommand(
                    shooter, clopper, V2_TurnoverRobotState.FixedShots.TOWER)
                .withName("driver-bottomRightPaddle-while"))
        .onFalse(
            V2_TurnoverCompositeCommands.hold(clopper, shooter)
                .withName("driver-bottomRightPaddle-false"));

    driver
        .faceLeft()
        .whileTrue(
            intake
                .setLinkageVoltage(-V2_TurnoverIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("xkeys-f1-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("xkeys-f1-false"));

    xkeys
        .b1()
        .onTrue(intake.stopRollerOverride().alongWith(intake.stow()).withName("xkeys-b1-true"));
    xkeys.b2().onTrue(intake.decrementStowOffset().withName("xkeys-b2-true"));
    xkeys.b3().onTrue(intake.incrementStowOffset().withName("xkeys-b3-true"));

    xkeys
        .b4()
        .whileTrue(
            clopper
                .setOverrideRollerFloorVoltage(
                    V2_TurnoverClopperConstants.ROLLER_FLOOR_FEED_VOLTAGE_SLOW)
                .withName("xkeys-b5-while"));

    xkeys
        .b5()
        .whileTrue(
            clopper
                .setOverrideRollerFloorVoltage(
                    V2_TurnoverClopperConstants.ROLLER_FLOOR_FEED_VOLTAGE_SLOW.unaryMinus())
                .withName("xkeys-b6-true"));

    xkeys
        .c4()
        .whileTrue(
            clopper
                .setOverrideBallTunnelVoltage(V2_TurnoverClopperConstants.BALL_TUNNEL_FEED_VOLTAGE)
                .withName("xkeys-c4-true"));
    xkeys
        .c5()
        .whileTrue(
            clopper
                .setOverrideBallTunnelVoltage(
                    V2_TurnoverClopperConstants.BALL_TUNNEL_FEED_VOLTAGE.unaryMinus())
                .withName("xkeys-c5-true"));

    xkeys.d3().whileTrue(clopper.marcusCommand()).onFalse(clopper.stopBallTunnel());

    xkeys
        .d4()
        .whileTrue(
            clopper
                .setOverrideBallsToWallVoltage(
                    V2_TurnoverClopperConstants.BALLS_TO_THE_WALL_FORWARD_VOLTAGE)
                .withName("xkeys-d4-true"));

    xkeys
        .d5()
        .whileTrue(
            clopper
                .setOverrideBallsToWallVoltage(
                    V2_TurnoverClopperConstants.BALLS_TO_THE_WALL_FORWARD_VOLTAGE.unaryMinus())
                .withName("xkeys-d5-true"));

    // xkeys
    // .b10()
    // .onTrue(
    // SharedCompositeCommands.resetHeading(
    // drive,
    // V2_TurnoverRobotState::resetPose,
    // V2_TurnoverRobotState.getGlobalPose()::getTranslation)
    // .withName("xkeys-b10-true"));

    xkeys
        .c1()
        .onTrue(intake.deploy().alongWith(intake.stopRollerOverride()).withName("xkeys-c1-true"));
    xkeys.c2().onTrue(intake.decrementCollectOffset().withName("xkeys-c2-true"));
    xkeys.c3().onTrue(intake.incrementCollectOffset().withName("xkeys-c3-true"));

    xkeys.b6().onTrue(clopper.incrementRollerFloorVelocity().withName("xkeys-b6-true"));
    xkeys.b7().onTrue(clopper.decrementRollerFloorVelocity().withName("xkeys-b7-true"));

    xkeys.c6().onTrue(clopper.incrementBallTunnelVelocity().withName("xkeys-c6-true"));
    xkeys.c7().onTrue(clopper.decrementBallTunnelVelocity().withName("xkeys-c7-true"));

    xkeys.d6().onTrue(clopper.incrementBallsToWallVelocity().withName("xkeys-d6-true"));
    xkeys.d7().onTrue(clopper.decrementBallsToWallVelocity().withName("xkeys-d7-true"));

    xkeys
        .d1()
        .whileTrue(
            intake
                .setOverrideRollerVoltage(V2_TurnoverIntakeConstants.INTAKE_VOLTAGE)
                .withName("xkeys-d1-while"))
        .onFalse(intake.stopRollerOverride().withName("xkeys-d1-false"));

    xkeys
        .d2()
        .or(driver.faceUp())
        .whileTrue(
            Commands.parallel(
                    intake.setOverrideRollerVoltage(-V2_TurnoverIntakeConstants.INTAKE_VOLTAGE),
                    clopper.setOverrideRollerFloorVoltage(
                        V2_TurnoverClopperConstants.ROLLER_FLOOR_FEED_VOLTAGE.times(-1)))
                .withName("xkeys-d2-while"))
        .onFalse(
            intake
                .stopRollerOverride()
                .alongWith(clopper.stopRollerFloor())
                .withName("xkeys-d2-false"));
    driver
        .faceUp()
        .whileTrue(
            intake
                .setLinkageVoltage(-V2_TurnoverIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("driver-y-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("driver-y-false"));
    xkeys.h5().onTrue(shooter.decrementFlywheelVelocityThreshold().withName("xkeys-h5-true"));
    xkeys.h4().onTrue(shooter.incrementFlywheelVelocityThreshold().withName("xkeys-h4-true"));

    xkeys.e1().onTrue(intake.increaseSpeedOffset().withName("xkeys-e1-true"));
    xkeys.e2().onTrue(intake.decreaseSpeedOffset().withName("xkeys-e2-true"));

    xkeys
        .f1()
        .whileTrue(
            intake
                .setLinkageVoltage(-V2_TurnoverIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("xkeys-f1-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("xkeys-f1-false"));

    xkeys
        .f2()
        .whileTrue(
            intake
                .setLinkageVoltage(V2_TurnoverIntakeConstants.LINKAGE_SLOW_VOLTAGE)
                .withName("xkeys-f2-while"))
        .onFalse(intake.setLinkageVoltage(0).withName("xkeys-f2-false"));

    xkeys.f4().onTrue(shooter.incrementFlywheelVelocity().withName("xkeys-f4-true"));
    xkeys.f5().onTrue(shooter.decrementFlywheelVelocity().withName("xkeys-f5-true"));
    xkeys.f6().onTrue(shooter.incrementHoodAngle().withName("xkeys-f6-true"));
    xkeys.f7().onTrue(shooter.decrementHoodAngle().withName("xkeys-f7-true"));

    xkeys
        .g1()
        .or(xkeys.g2().or(xkeys.g3()))
        .whileTrue(intake.agitate().withName("xkeys-g1-g2-g3-while"));

    xkeys
        .g4()
        .onTrue(
            shooter
                .setGoal(V2_TurnoverShooterConstants.ShooterGoal.STOW)
                .withName("xkeys-g4-true"));

    xkeys
        .g5()
        .onTrue(Commands.runOnce(() -> staticShooter = !staticShooter).withName("xkeys-g5-true"));
    xkeys.g6().onTrue(shooter.incrementTurretZero().withName("xkeys-g6-true"));
    xkeys.g7().onTrue(shooter.decrementTurretZero().withName("xkeys-g7-true"));

    xkeys.g9().onTrue(shooter.zero().withName("xkeys-g9"));
    xkeys
        .f3()
        .whileTrue(
            clopper
                .feedShooterBallTunnel()
                .alongWith(clopper.feedShooterRollerFloor())
                .withName("xkeys-f3-while"))
        .onFalse(
            clopper
                .stopBallTunnel()
                .alongWith(clopper.stopRollerFloor())
                .withName("xkeys-f3-false"));

    xkeys.g10().onTrue(shooter.resetTurretZero().withName("xkeys-g10-true"));

    xkeys
        .h1()
        .or(xkeys.h2().or(xkeys.h3()))
        .whileTrue(
            shooter
                .setGoal(V2_TurnoverShooterConstants.ShooterGoal.SCORE)
                .alongWith(clopper.intake())
                .withName("xkeys-h1-h2-h3-while"))
        .onFalse(
            V2_TurnoverCompositeCommands.hold(clopper, shooter).withName("xkeys-h1-h2-h3-false"));

    // xkeys.h4().onTrue(); SLOW WRAP MODE
    // xkeys.h5().onTrue(); FAST WRAP MODE

    xkeys
        .h6()
        .whileTrue(shooter.clockwiseSlow().withName("xkeys-h6-while"))
        .onFalse(shooter.stopTurret().withName("xkeys-h6-false"));
    xkeys
        .h7()
        .whileTrue(shooter.counterClockwiseSlow().withName("xkeys-h7-while"))
        .onFalse(shooter.stopTurret().withName("xkeys-h7-false"));

    xkeys.h9().onTrue(intake.resetIntakeZero().withName("xkeys-h9-true"));

    xkeys
        .h10()
        .whileTrue(shooter.resetHoodZero().withName("xkeys-h10-while"))
        .onFalse(
            shooter
                .setGoal(() -> V2_TurnoverShooterConstants.ShooterGoal.IDLE)
                .withName("xkeys-h10-false"));
  }

  @Override
  public void robotPeriodic() {
    fuelSimulator.updateSim();
    Logger.recordOutput(
        "Mechanism 3d", V2_TurnoverMechanism3d.getPoses(Radians.zero(), intake, shooter));
  }

  @Override
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
