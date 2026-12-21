package edu.wpi.team190.gompeilib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;

public class RobotIdentityTest {
  private enum Robot implements RobotIdentity {
    COMP("aa11", "aa22"),
    PRACTICE("bb11"),
    UNLISTED,
    COMP_SIM;

    private final List<String> serialNumbers;

    Robot(String... serialNumbers) {
      this.serialNumbers = List.of(serialNumbers);
    }

    @Override
    public List<String> serialNumbers() {
      return serialNumbers;
    }

    @Override
    public boolean isSim() {
      return this == COMP_SIM;
    }
  }

  private enum Duplicated implements RobotIdentity {
    FIRST,
    SECOND;

    @Override
    public List<String> serialNumbers() {
      return List.of("cc11");
    }

    @Override
    public boolean isSim() {
      return false;
    }
  }

  @Test
  public void testAcceptsEveryControllerOfTheRobot() {
    assertEquals(Optional.empty(), RobotIdentity.findProblem(Robot.COMP, "aa11"));
    assertEquals(Optional.empty(), RobotIdentity.findProblem(Robot.COMP, "AA22\0\n"));
  }

  @Test
  public void testNamesTheConnectedRobot() {
    assertEquals(
        Optional.of("Connected to PRACTICE, but this build is for COMP."),
        RobotIdentity.findProblem(Robot.COMP, "bb11"));
  }

  @Test
  public void testUnknownControllerSaysWhatToAdd() {
    assertEquals(
        Optional.of(
            "Connected to an unknown controller, serial number dd11. If it is on COMP, list it"
                + " there: COMP(\"aa11\", \"aa22\", \"dd11\")"),
        RobotIdentity.findProblem(Robot.COMP, "dd11"));
    assertEquals(
        Optional.of(
            "Connected to an unknown controller, serial number dd11. If it is on UNLISTED, list it"
                + " there: UNLISTED(\"dd11\")"),
        RobotIdentity.findProblem(Robot.UNLISTED, "dd11"));
  }

  @Test
  public void testRefusesSim() {
    assertEquals(
        Optional.of("This build is for COMP_SIM, which is a sim, not a real robot."),
        RobotIdentity.findProblem(Robot.COMP_SIM, "aa11"));
  }

  @Test
  public void testRefusesMissingSerialNumber() {
    assertEquals(
        Optional.of("The connected controller did not report a serial number."),
        RobotIdentity.findProblem(Robot.COMP, " \n"));
  }

  @Test
  public void testNamesBothRobotsSharingASerialNumber() {
    assertEquals(
        Optional.of("Serial number cc11 is listed twice: FIRST and SECOND."),
        RobotIdentity.findProblem(Duplicated.FIRST, "cc11"));
  }
}
