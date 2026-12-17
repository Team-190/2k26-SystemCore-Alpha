package edu.wpi.team190.gompeilib.control;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import org.junit.jupiter.api.*;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
class SetpointTest {

  @Test
  @Order(1)
  public void testApplyZero() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(0.1);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s);
    assertEquals(d, setpoint.getNewSetpoint());
  }

  @Test
  @Order(2)
  public void testApplyIncrement() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(0.1);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s);
    setpoint.increment();

    assertEquals(d.plus(s), setpoint.getNewSetpoint());
  }

  @Test
  @Order(3)
  public void testApplyDecrement() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(0.1);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s);
    setpoint.decrement();

    assertEquals(d.minus(s), setpoint.getNewSetpoint());
  }

  @Test
  @Order(4)
  public void testApplyOffsetRepeatedly() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(0.1);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s);

    setpoint.decrement();
    setpoint.decrement();
    setpoint.decrement();
    setpoint.decrement();
    setpoint.increment();
    setpoint.decrement();
    setpoint.increment();

    assertEquals(d.minus(s).minus(s).minus(s), setpoint.getNewSetpoint());
  }

  @Test
  @Order(5)
  public void testResetOffset() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(0.1);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s);
    setpoint.decrement();
    setpoint.reset();

    assertEquals(d, setpoint.getNewSetpoint());
  }

  @Test
  @Order(6)
  public void testSpecificIncrement() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(0.1);
    Distance a = Inches.of(4);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s);
    setpoint.increment(a);

    assertEquals(d.plus(a), setpoint.getNewSetpoint());
  }

  @Test
  @Order(7)
  public void testSpecificDecrement() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(0.1);
    Distance a = Inches.of(4);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s);
    setpoint.decrement(a);

    assertEquals(d.minus(a), setpoint.getNewSetpoint());
  }

  @Test
  @Order(8)
  public void testApplyGhostOffsetMaximum() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(1);
    Distance min = Meters.of(0);
    Distance max = Meters.of(2);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s, min, max);

    setpoint.increment();
    setpoint.increment();
    setpoint.increment();

    assertEquals(max, setpoint.getNewSetpoint());
  }

  @Test
  @Order(9)
  public void testApplyGhostOffsetMinimum() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(1);
    Distance min = Meters.of(0);
    Distance max = Meters.of(2);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s, min, max);

    setpoint.decrement();
    setpoint.decrement();
    setpoint.decrement();

    assertEquals(min, setpoint.getNewSetpoint());
  }

  @Test
  @Order(10)
  public void testApplyGhostOffsetMaximumOverride() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(1);
    Distance min = Meters.of(0);
    Distance max = Meters.of(2);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s, min, max);

    setpoint.increment(s);
    setpoint.increment(s);
    setpoint.increment(s);

    assertEquals(max, setpoint.getNewSetpoint());
  }

  @Test
  @Order(11)
  public void testApplyGhostOffsetMinimumOverride() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(1);
    Distance min = Meters.of(0);
    Distance max = Meters.of(2);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s, min, max);

    setpoint.decrement(s);
    setpoint.decrement(s);
    setpoint.decrement(s);

    assertEquals(min, setpoint.getNewSetpoint());
  }

  @Test
  @Order(12)
  public void testOffsetGetter() {
    Distance d = Meters.of(1);
    Distance s = Meters.of(1);
    Distance min = Meters.of(0);
    Distance max = Meters.of(2);

    Setpoint<DistanceUnit> setpoint = new Setpoint<>(d, s, min, max);
    setpoint.increment(s);

    assertEquals(Meters.of(1.0), setpoint.getOffset());
  }

  @Test
  @Order(13)
  public void testGhostOffsetMax() {
    Voltage v = Volts.of(11);
    Voltage s = Volts.of(1);
    Voltage min = Volts.of(-12);
    Voltage max = Volts.of(12);

    Setpoint<VoltageUnit> setpoint = new Setpoint<>(v, s, min, max);

    setpoint.increment();
    assertEquals(Volts.of(1.0), setpoint.getOffset());

    setpoint.increment();

    Voltage a = (Voltage) setpoint.getNewSetpoint();
    assertEquals(Volts.of(12.0), a);
  }

  @Test
  @Order(14)
  public void testMatches() {
    Setpoint<DistanceUnit> setpoint = new Setpoint<>(Meters.of(10.0), Meters.of(1.0));

    assertTrue(setpoint.matches(Meters.of(10.0)));
    assertTrue(setpoint.matches(Millimeters.of(10000.0)));
    assertFalse(setpoint.matches(Meters.of(5.0)));
  }

  private static Setpoint<VoltageUnit> volts(double setpoint, double min, double max) {
    return new Setpoint<>(Volts.of(setpoint), Volts.of(1), Volts.of(min), Volts.of(max));
  }

  private static double goal(Setpoint<VoltageUnit> setpoint) {
    return setpoint.getNewSetpoint().in(Volts);
  }

  @Test
  public void testNegativeSetpointStaysInItsLimits() {
    Setpoint<VoltageUnit> setpoint = volts(-10, -12, 12);
    for (int i = 0; i < 5; i++) {
      setpoint.increment();
    }
    assertEquals(-12, goal(setpoint), 1e-9);

    setpoint.decrement();
    assertEquals(-11, goal(setpoint), 1e-9);
  }

  @Test
  public void testNegativeSetpointStopsAtItsHighestLimit() {
    Setpoint<VoltageUnit> setpoint = volts(-10, -12, -8);
    for (int i = 0; i < 5; i++) {
      setpoint.decrement();
    }
    assertEquals(-8, goal(setpoint), 1e-9);
  }

  @Test
  public void testSetpointAtItsNegativeLimitCanBeDecremented() {
    Setpoint<VoltageUnit> setpoint = volts(-12, -12, 12);
    setpoint.increment();
    assertEquals(-12, goal(setpoint), 1e-9);
    setpoint.decrement();
    assertEquals(-11, goal(setpoint), 1e-9);
  }

  @Test
  public void testLimitsTheSetpointItself() {
    Setpoint<VoltageUnit> setpoint = volts(20, -12, 12);
    assertEquals(12, goal(setpoint), 1e-9);
    assertEquals(Volts.of(20), setpoint.getSetpoint());

    setpoint.setSetpoint(Volts.of(-20));
    assertEquals(-12, goal(setpoint), 1e-9);
    setpoint.reset();
    assertEquals(-12, goal(setpoint), 1e-9);
  }

  @Test
  public void testChangingTheSetpointKeepsTheOffsetWithinTheLimits() {
    Setpoint<VoltageUnit> setpoint = volts(5, -12, 12);
    setpoint.increment(Volts.of(5));
    assertEquals(10, goal(setpoint), 1e-9);

    setpoint.setSetpoint(Volts.of(10));
    assertEquals(12, goal(setpoint), 1e-9);
    setpoint.setSetpoint(Volts.of(0));
    assertEquals(0, goal(setpoint), 1e-9);
    setpoint.setSetpoint(Volts.of(-10));
    assertEquals(-12, goal(setpoint), 1e-9);
    setpoint.setSetpoint(Volts.of(5));
    assertEquals(10, goal(setpoint), 1e-9);
  }

  @Test
  public void testEveryPressCountsAfterTheOffsetIsLimited() {
    Setpoint<VoltageUnit> setpoint = volts(5, -12, 12);
    setpoint.increment(Volts.of(5));
    setpoint.setSetpoint(Volts.of(10));
    setpoint.decrement();
    assertEquals(11, goal(setpoint), 1e-9);
  }

  @Test
  public void testStopsAtZeroWithoutExtraPressesToComeBack() {
    for (double sign : new double[] {1, -1}) {
      Setpoint<VoltageUnit> limited = volts(2 * sign, -12, 12);
      Setpoint<VoltageUnit> unlimited = new Setpoint<>(Volts.of(2 * sign), Volts.of(1));
      for (int i = 0; i < 6; i++) {
        limited.decrement();
        unlimited.decrement();
      }
      assertEquals(0, goal(limited), 1e-9);
      assertEquals(0, goal(unlimited), 1e-9);
      limited.increment();
      unlimited.increment();
      assertEquals(sign, goal(limited), 1e-9);
      assertEquals(sign, goal(unlimited), 1e-9);
    }
  }
}
