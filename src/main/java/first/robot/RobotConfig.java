package first.robot;

import edu.wpi.team190.gompeilib.robot.RobotIdentity;
import java.util.List;

public final class RobotConfig {
  /** The robot to build for. A deploy is refused if the connected controller is not one of its. */
  public static final RobotType ROBOT = RobotType.V3_HORSE;

  public enum RobotType implements RobotIdentity {
    V0_FUNKY,
    V0_FUNKY_SIM,
    V1_DOOMSPIRAL,
    V1_DOOMSPIRAL_SIM,
    V2_TURNOVER,
    V2_TURNOVER_SIM,
    V3_HORSE("f6a5ad3f27a890be"),
    V3_HORSE_SIM;

    private final List<String> serialNumbers;

    /**
     * @param serialNumbers the serial numbers of the robot's SystemCores, spares included, from
     *     {@code /sys/firmware/devicetree/base/serial-number}
     */
    RobotType(String... serialNumbers) {
      this.serialNumbers = List.of(serialNumbers);
    }

    @Override
    public List<String> serialNumbers() {
      return serialNumbers;
    }

    /** Whether this is a simulated robot. */
    @Override
    public boolean isSim() {
      return name().endsWith("_SIM");
    }

    /**
     * The robot's deploy subdirectory (for its Choreo trajectories and dashboard layout), shared by
     * the real robot and its sim.
     */
    public String deployDirectory() {
      return name().toLowerCase().replaceFirst("_sim$", "");
    }
  }
}
