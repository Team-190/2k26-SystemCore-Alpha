package first.robot.v0_Funky;

import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightFieldMap;
import edu.wpi.team190.gompeilib.io.gamepad.XKeysInput;
import edu.wpi.team190.gompeilib.io.gyro.interfaces.GyroIO;
import edu.wpi.team190.gompeilib.io.gyro.phoenix.GyroIOPigeon2;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIO;
import edu.wpi.team190.gompeilib.io.motor.phoenix.MotorIOTalonFX;
import edu.wpi.team190.gompeilib.io.motor.sim.MotorIOSim;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixOdometryThread;
import edu.wpi.team190.gompeilib.robot.RobotContainer;
import edu.wpi.team190.gompeilib.robot.RobotMode;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheel;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import edu.wpi.team190.gompeilib.robot.mechanisms.turret.Turret;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveModuleHardware;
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
import first.robot.shared.commands.SharedCompositeCommands;
import first.robot.util.AllianceFlipUtil;
import first.robot.v0_Funky.subsystems.feeder.Feeder;
import first.robot.v0_Funky.subsystems.feeder.FeederConstants;
import first.robot.v0_Funky.subsystems.shooter.V0_FunkyShooter;
import first.robot.v0_Funky.subsystems.shooter.V0_FunkyShooterConstants;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

public class V0_FunkyRobotContainer implements RobotContainer {
  private SwerveDrive drive;
  private V0_FunkyShooter shooter;
  private Feeder feeder;

  @SuppressWarnings("unused")
  private Vision vision;

  private final CommandNiDsXboxController driver = new CommandNiDsXboxController(0);

  private final LoggedNetworkChooser<Command> autoChooser =
      new LoggedNetworkChooser<>("Autonomous Modes");

  private final XKeysInput xkeys = new XKeysInput(1);

  public V0_FunkyRobotContainer() {
    if (Constants.getMode() != RobotMode.REPLAY) {
      switch (RobotConfig.ROBOT) {
        case V0_Funky:
          PhoenixOdometryThread odometryThread =
              PhoenixOdometryThread.getInstance(V0_FunkyConstants.DRIVE_CONSTANTS);
          drive =
              new SwerveDrive(
                  V0_FunkyConstants.DRIVE_CONSTANTS,
                  new GyroIOPigeon2(
                      V0_FunkyConstants.DRIVE_CONSTANTS.gyroConfig(),
                      odometryThread,
                      V0_FunkyRobotState::setHeadingUpdateTimestamp),
                  SwerveModuleHardwareTalonFX.create(
                      V0_FunkyConstants.DRIVE_CONFIG.frontLeft(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V0_FunkyConstants.DRIVE_CONFIG.frontRight(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V0_FunkyConstants.DRIVE_CONFIG.backLeft(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V0_FunkyConstants.DRIVE_CONFIG.backRight(), odometryThread),
                  V0_FunkyRobotState::getGlobalPose,
                  V0_FunkyRobotState::resetPose);
          updateStateAfterDrive();
          shooter = new V0_FunkyShooter(MotorIOTalonFX.FACTORY, MotorIOTalonFX.FACTORY);
          // The feeder wasn't wired on the real robot; it falls back to the replay IO below
          vision =
              new Vision(
                  VisionConfig.DEFAULT,
                  () -> FieldConstants.tagLayoutType.getLayout(),
                  V0_FunkyRobotState::getHeading,
                  drive::getMeasuredChassisVelocities,
                  V0_FunkyRobotState::addFieldLocalizerVisionMeasurement,
                  new VisionCoprocessor(
                      V0_FunkyConstants.LIMELIGHT, VisionCoprocessorHardwareLimelight4.create()));
          break;

        case V0_Funky_SIM:
          drive =
              new SwerveDrive(
                  V0_FunkyConstants.DRIVE_CONSTANTS,
                  new GyroIO() {},
                  SwerveModuleHardware.sim(
                      V0_FunkyConstants.DRIVE_CONFIG.frontLeft(), V0_FunkyConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V0_FunkyConstants.DRIVE_CONFIG.frontRight(), V0_FunkyConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V0_FunkyConstants.DRIVE_CONFIG.backLeft(), V0_FunkyConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V0_FunkyConstants.DRIVE_CONFIG.backRight(), V0_FunkyConstants.DRIVE_CONFIG),
                  V0_FunkyRobotState::getGlobalPose,
                  V0_FunkyRobotState::resetPose);
          updateStateAfterDrive();
          shooter =
              new V0_FunkyShooter(
                  MotorIOSim.factory(
                      GenericFlywheel.simMechanism(V0_FunkyShooterConstants.SHOOT_CONSTANTS)),
                  MotorIOSim.factory(
                      Turret.simMechanism(V0_FunkyShooterConstants.TURRET_CONSTANTS)));
          feeder =
              new Feeder(
                  MotorIOSim.factory(GenericRoller.simMechanism(FeederConstants.FEEDER_CONSTANTS)));
          vision =
              new Vision(
                  VisionConfig.DEFAULT,
                  () -> FieldConstants.tagLayoutType.getLayout(),
                  V0_FunkyRobotState::getHeading,
                  drive::getMeasuredChassisVelocities,
                  V0_FunkyRobotState::addFieldLocalizerVisionMeasurement,
                  new VisionCoprocessor(
                      V0_FunkyConstants.LIMELIGHT,
                      VisionCoprocessorHardwareLimelight4.sim(
                          LimelightFieldMap.fromField(FieldConstants.tagLayoutType.getLayout()),
                          () -> new Pose3d(V0_FunkyRobotState.getGlobalPose()))));
          break;

        default:
          break;
      }
    }

    // Fall back to no-op IOs (e.g. in replay) so every subsystem always exists
    if (drive == null) {
      drive =
          new SwerveDrive(
              V0_FunkyConstants.DRIVE_CONSTANTS,
              new GyroIO() {},
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              V0_FunkyRobotState::getGlobalPose,
              V0_FunkyRobotState::resetPose);
      updateStateAfterDrive();
    }

    if (shooter == null) {
      shooter = new V0_FunkyShooter(MotorIO.REPLAY_FACTORY, MotorIO.REPLAY_FACTORY);
    }

    if (feeder == null) {
      feeder = new Feeder(MotorIO.REPLAY_FACTORY);
    }

    if (vision == null) {
      vision =
          new Vision(
              VisionConfig.DEFAULT,
              () -> FieldConstants.tagLayoutType.getLayout(),
              V0_FunkyRobotState::getHeading,
              drive::getMeasuredChassisVelocities,
              V0_FunkyRobotState::addFieldLocalizerVisionMeasurement,
              new VisionCoprocessor(
                  V0_FunkyConstants.LIMELIGHT, VisionCoprocessorHardwareLimelight4.replay()));
    }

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
                V0_FunkyRobotState.periodic(
                    drive.getYawVelocity(),
                    drive.getOdometrySamples(),
                    drive.getMeasuredChassisVelocities());
              }
            });
  }

  private void configureButtonBindings() {
    drive.setDefaultCommand(
        SwerveDriveCommands.joystickDrive(
                drive,
                V0_FunkyConstants.DRIVE_CONSTANTS,
                new DriveSticks(
                    () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()),
                V0_FunkyRobotState::getHeading)
            .withDriverPerspective(() -> AllianceFlipUtil.apply(Rotation2d.ZERO))
            .build()
            .withName("joystickDrive"));

    driver
        .getHID()
        .povDown()
        .onTrue(
            SharedCompositeCommands.resetHeading(
                drive,
                V0_FunkyRobotState::resetPose,
                () -> V0_FunkyRobotState.getGlobalPose().getTranslation()));
    driver
        .x()
        .onTrue(shooter.setTurretGoal(() -> V0_FunkyRobotState.getHeading()))
        .onFalse(shooter.setTurretVoltage(Volts.zero()));

    driver
        .y()
        .whileTrue(
            shooter.setTurretGoalPose(
                () -> AllianceFlipUtil.apply(FieldConstants.Hub.topCenterPoint.toTranslation2d())))
        .onFalse(shooter.setTurretVoltage(Volts.zero()));

    xkeys
        .a1()
        .or(xkeys.a2())
        .or(xkeys.a3())
        .or(xkeys.a4())
        .onTrue(
            SharedCompositeCommands.resetHeading(
                drive,
                V0_FunkyRobotState::resetPose,
                () -> V0_FunkyRobotState.getGlobalPose().getTranslation()));

    xkeys
        .c8()
        .or(xkeys.c9())
        .or(xkeys.c10())
        .whileTrue(Commands.run(() -> feeder.setVoltage(V0_FunkyConstants.FEEDER_VOLTAGE)))
        .whileFalse(Commands.runOnce(() -> feeder.setVoltage(0)));
  }

  private void configureAutos() {
    autoChooser.addDefault("Do Nothing", Commands.none());
    autoChooser.add("Characterize: Turret", shooter.characterizeTurret());
  }

  @Override
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
