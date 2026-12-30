package first.robot;

import edu.wpi.team190.gompeilib.robot.RobotMode;
import org.wpilib.framework.RobotBase;

public final class Constants {
  public static final boolean TUNING_MODE = false;
  public static final double LOOP_PERIOD_SECONDS = 0.005;

  public static RobotMode getMode() {
    if (RobotConfig.ROBOT.isSim()) {
      return RobotMode.SIM;
    }
    return RobotBase.isReal() ? RobotMode.REAL : RobotMode.REPLAY;
  }

  public static void main(String... args) {
    if (getMode().equals(RobotMode.SIM)) {
      System.err.println("Cannot deploy, invalid mode selected: " + RobotConfig.ROBOT);
      System.exit(1);
    }
  }
}
