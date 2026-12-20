package edu.wpi.team190.gompeilib.io.base;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;

import org.junit.jupiter.api.Test;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

public class RobotOrientationConsumerIOTest {
  @Test
  public void testDefaultIgnoresTheOrientation() {
    RobotOrientationConsumerIO io = new RobotOrientationConsumerIO() {};
    assertDoesNotThrow(() -> io.setRobotOrientation(Degrees.of(90), DegreesPerSecond.of(10)));
  }

  @Test
  public void testImplementationsReceiveYawAndRate() {
    double[] received = new double[2];
    RobotOrientationConsumerIO io =
        new RobotOrientationConsumerIO() {
          @Override
          public void setRobotOrientation(Angle yaw, AngularVelocity yawRate) {
            received[0] = yaw.in(Degrees);
            received[1] = yawRate.in(DegreesPerSecond);
          }
        };
    io.setRobotOrientation(Degrees.of(45), DegreesPerSecond.of(-5));
    assertArrayEquals(new double[] {45, -5}, received, 1e-9);
  }
}
