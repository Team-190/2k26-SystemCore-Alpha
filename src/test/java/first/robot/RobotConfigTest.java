package first.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.RobotConfig.RobotType;
import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.Test;

public class RobotConfigTest {
  @Test
  public void testSerialNumbersAreUnique() {
    Set<String> seen = new HashSet<>();
    for (RobotType robot : RobotType.values()) {
      for (String serial : robot.serialNumbers()) {
        assertTrue(seen.add(serial.toLowerCase()), serial + " is listed twice");
      }
    }
  }

  @Test
  public void testSimsHaveNoSerialNumbers() {
    for (RobotType robot : RobotType.values()) {
      assertTrue(!robot.isSim() || robot.serialNumbers().isEmpty(), robot + " is a sim");
    }
  }
}
