package first.robot;

public final class RobotConfig {
  public static final RobotType ROBOT = RobotType.V3_Horse;

  public enum RobotType {
    V0_Funky,
    V0_Funky_SIM,
    V1_DoomSpiral,
    V1_DoomSpiral_SIM,
    V2_Turnover,
    V2_Turnover_SIM,
    V3_Horse,
    V3_Horse_SIM;

    RobotType() {}

    /** Whether this is a simulated robot. */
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
