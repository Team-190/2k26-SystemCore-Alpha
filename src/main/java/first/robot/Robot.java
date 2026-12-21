// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import choreo.Choreo;
import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.pathfinding.Pathfinding;
import edu.wpi.team190.gompeilib.GompeiLib;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixUtil;
import edu.wpi.team190.gompeilib.logging.LoopWatchdogs;
import edu.wpi.team190.gompeilib.robot.RobotContainer;
import edu.wpi.team190.gompeilib.robot.RobotIdentity;
import edu.wpi.team190.gompeilib.robot.subsystems.VirtualSubsystem;
import first.robot.util.Elastic;
import first.robot.util.HubActivePeriod;
import first.robot.util.LocalADStarAK;
import first.robot.v0_Funky.V0_FunkyRobotContainer;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotContainer;
import first.robot.v2_Turnover.V2_TurnoverRobotContainer;
import first.robot.v3_Horse.V3_HorseRobotContainer;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Method;
import java.nio.file.Files;
import java.nio.file.Path;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

public class Robot extends LoggedRobot {
  private static double startupTimestamp = Double.NEGATIVE_INFINITY;

  private static final Alert wrongRobotAlert = new Alert("WrongRobot", "", Alert.Level.HIGH);

  private Command autonomousCommand;

  private final RobotContainer robotContainer;

  public Robot() {
    super(Constants.LOOP_PERIOD_SECONDS);
    // Overrun prints run inside the late cycle and make the next overrun likelier; loop timing is
    // already in the log (LoggedRobot/FullCycleMS and Tracer/*).
    LoopWatchdogs.silence(this);

    // Set up data receivers & replay source
    switch (Constants.getMode()) {
      case REAL:
        // Running on a real robot, log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs"));
        Logger.addDataReceiver(new NT4Publisher());
        SignalLogger.enableAutoLogging(false);
        break;

      case SIM:
        // Running a physics simulator, log to NT
        // setUseTiming(false);
        Logger.addDataReceiver(new NT4Publisher());
        // setting up maple sim field
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    Logger.recordMetadata("Robot", RobotConfig.ROBOT.name());
    if (RobotBase.isReal()) {
      checkRobotIdentity();
    }

    // Start AdvantageKit logger
    Logger.start();
    GompeiLib.init(Constants.getMode(), Constants.TUNING_MODE, Constants.LOOP_PERIOD_SECONDS);
    Pathfinding.setPathfinder(new LocalADStarAK());
    setChoreoDirectory();
    robotContainer =
        switch (RobotConfig.ROBOT) {
          case V0_FUNKY, V0_FUNKY_SIM -> new V0_FunkyRobotContainer();
          case V1_DOOMSPIRAL, V1_DOOMSPIRAL_SIM -> new V1_DoomSpiralRobotContainer();
          case V2_TURNOVER, V2_TURNOVER_SIM -> new V2_TurnoverRobotContainer();
          case V3_HORSE, V3_HORSE_SIM -> new V3_HorseRobotContainer();
        };

    startupTimestamp = Timer.getTimestamp();
  }

  /**
   * Logs the controller's serial number, and alerts if it is not on the robot built for. Reads the
   * serial number directly because WPILib alpha 8's RobotController does not read SystemCore's.
   */
  private static void checkRobotIdentity() {
    String serialNumber;
    try {
      serialNumber =
          Files.readString(Path.of("/sys/firmware/devicetree/base/serial-number")).trim();
    } catch (IOException e) {
      serialNumber = "";
    }
    Logger.recordMetadata("SerialNumber", serialNumber);
    RobotIdentity.findProblem(RobotConfig.ROBOT, serialNumber)
        .ifPresent(
            problem -> {
              wrongRobotAlert.setText(problem);
              wrongRobotAlert.set(true);
            });
  }

  /** Whether the robot started under 45 s ago, so the JIT may still be warming up. */
  public static boolean isJitting() {
    return Timer.getTimestamp() - startupTimestamp <= 45.0;
  }

  /**
   * Points Choreo at this robot's trajectories, in {@code deploy/<robot>/choreo}. ChoreoLib only
   * reads {@code deploy/choreo}, and its setter is package-private.
   */
  private static void setChoreoDirectory() {
    File directory =
        new File(Filesystem.getDeployDirectory(), RobotConfig.ROBOT.deployDirectory() + "/choreo");
    try {
      Method setChoreoDir = Choreo.class.getDeclaredMethod("setChoreoDir", File.class);
      setChoreoDir.setAccessible(true);
      setChoreoDir.invoke(null, directory);
    } catch (ReflectiveOperationException e) {
      throw new RuntimeException("Failed to set the Choreo directory", e);
    }
  }

  @Override
  public void robotPeriodic() {
    // Refresh all registered CTRE status signals before any subsystem reads its inputs
    PhoenixUtil.refreshAll();
    VirtualSubsystem.periodicAll();
    robotContainer.robotPeriodic();
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    Elastic.selectTab("Autonomous");
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    Elastic.selectTab("Autonomous");
    autonomousCommand = robotContainer.getAutonomousCommand();

    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    Elastic.selectTab("Teleoperated");
    HubActivePeriod.initialize();
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void utilityInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void utilityPeriodic() {}

  @Override
  public void utilityExit() {}
}
