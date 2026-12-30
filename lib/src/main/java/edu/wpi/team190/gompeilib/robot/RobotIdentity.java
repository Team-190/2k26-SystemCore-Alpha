package edu.wpi.team190.gompeilib.robot;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.stream.Collectors;

/** A robot a program can be built for, implemented by the robot project's enum of robots. */
public interface RobotIdentity {
  /** The serial numbers of the robot's controllers, spares included; empty for a sim. */
  List<String> serialNumbers();

  /** Whether this is a simulated robot, which has no controller to deploy to. */
  boolean isSim();

  /**
   * Finds why a controller is not one of the selected robot's. {@code gradle/robot-identity.gradle}
   * runs this before a deploy, by name, so keep the two in step.
   *
   * @param selected the robot the program is built for
   * @param serialNumber the connected controller's serial number
   * @return what is wrong, or empty if the controller belongs to the selected robot
   */
  static <E extends Enum<E> & RobotIdentity> Optional<String> findProblem(
      E selected, String serialNumber) {
    String serial = serialNumber.trim();
    Map<String, E> owners = new HashMap<>();
    for (E robot : selected.getDeclaringClass().getEnumConstants()) {
      for (String owned : robot.serialNumbers()) {
        E other = owners.put(owned.toLowerCase(), robot);
        if (other != null) {
          return Optional.of(
              "Serial number " + owned + " is listed twice: " + other + " and " + robot + ".");
        }
      }
    }

    if (selected.isSim()) {
      return Optional.of("This build is for " + selected + ", which is a sim, not a real robot.");
    }
    if (serial.isEmpty()) {
      return Optional.of("The connected controller did not report a serial number.");
    }

    E connected = owners.get(serial.toLowerCase());
    if (connected == null) {
      List<String> serials = new ArrayList<>(selected.serialNumbers());
      serials.add(serial);
      return Optional.of(
          "Connected to an unknown controller, serial number "
              + serial
              + ". If it is on "
              + selected
              + ", list it there: "
              + selected.name()
              + serials.stream()
                  .map(s -> "\"" + s + "\"")
                  .collect(Collectors.joining(", ", "(", ")")));
    }
    if (connected != selected) {
      return Optional.of("Connected to " + connected + ", but this build is for " + selected + ".");
    }
    return Optional.empty();
  }
}
