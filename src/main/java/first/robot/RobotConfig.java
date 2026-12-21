package first.robot;

public final class RobotConfig {
  public static final RobotType ROBOT = RobotType.V3_HORSE;

  public enum RobotType {
    V0_FUNKY,
    V0_FUNKY_SIM,
    V1_DOOMSPIRAL,
    V1_DOOMSPIRAL_SIM,
    V2_TURNOVER,
    V2_TURNOVER_SIM,
    V3_HORSE,
    V3_HORSE_SIM;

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
