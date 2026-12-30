package edu.wpi.team190.gompeilib.control;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.robot.RobotMode;
import edu.wpi.team190.gompeilib.tuning.GompeiTunables;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;
import org.wpilib.units.MultUnit;
import org.wpilib.units.Unit;
import org.wpilib.units.VoltageUnit;

public class GainsTest extends GompeiLibTestBase {
  private static final double EPSILON = 1e-9;

  private MockTunableBackend backend;

  private void configureTuning(boolean isTuning) {
    if (isTuning) {
      reinitGompeiLib(RobotMode.SIM, true, 0.02);
    }
    TunableRegistry.reset();
    backend = new MockTunableBackend();
    TunableRegistry.registerBackend("", backend);
  }

  @AfterEach
  public void tearDown() {
    TunableRegistry.reset();
  }

  /** Hood-style gains, tuned per rotation in Phoenix Tuner. */
  private static Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> perRotation(String prefix) {
    return Gains.angularPosition(Volts)
        .withPrefix(prefix)
        .withKP(VoltsPerRotation.ofNative(1.0))
        .withKI(VoltsPerRotationSecond.ofNative(2.0))
        .withKD(VoltsPerRotationPerSecond.ofNative(3.0))
        .withKS(Volts.of(4.0))
        .withKV(VoltsPerRotationPerSecond.ofNative(5.0))
        .withKA(VoltsPerRotationPerSecondSquared.ofNative(6.0))
        .withKG(Volts.of(7.0))
        .build();
  }

  @Test
  public void shouldReadBackInTheDeclaredUnit() {
    configureTuning(true);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains = perRotation("Test");

    assertEquals(1.0, gains.getKP(VoltsPerRotation), EPSILON);
    assertEquals(2.0, gains.getKI(VoltsPerRotationSecond), EPSILON);
    assertEquals(3.0, gains.getKD(VoltsPerRotationPerSecond), EPSILON);
    assertEquals(4.0, gains.getKS(Volts), EPSILON);
    assertEquals(5.0, gains.getKV(VoltsPerRotationPerSecond), EPSILON);
    assertEquals(6.0, gains.getKA(VoltsPerRotationPerSecondSquared), EPSILON);
    assertEquals(7.0, gains.getKG(Volts), EPSILON);
  }

  @Test
  public void shouldConvertEveryGainBetweenRotationsAndRadians() {
    configureTuning(false);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains = perRotation(null);
    double radiansPerRotation = 2.0 * Math.PI;

    assertEquals(1.0 / radiansPerRotation, gains.getKP(VoltsPerRadian), EPSILON);
    assertEquals(2.0 / radiansPerRotation, gains.getKI(VoltsPerRadianSecond), EPSILON);
    assertEquals(3.0 / radiansPerRotation, gains.getKD(VoltsPerRadianPerSecond), EPSILON);
    assertEquals(5.0 / radiansPerRotation, gains.getKV(VoltsPerRadianPerSecond), EPSILON);
    assertEquals(6.0 / radiansPerRotation, gains.getKA(VoltsPerRadianPerSecondSquared), EPSILON);
    // kS and kG are plain output, so the controlled unit doesn't scale them
    assertEquals(4.0, gains.getKS(Volts), EPSILON);
    assertEquals(7.0, gains.getKG(Volts), EPSILON);
  }

  @Test
  public void shouldConvertEveryGainBetweenOutputUnits() {
    configureTuning(false);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains = perRotation(null);

    assertEquals(1000.0, gains.getKP(Millivolts.per(Rotations)), 1e-6);
    assertEquals(2000.0, gains.getKI(Millivolts.per(MultUnit.combine(Rotations, Seconds))), 1e-6);
    assertEquals(3000.0, gains.getKD(Millivolts.per(RotationsPerSecond)), 1e-6);
    assertEquals(4000.0, gains.getKS(Millivolts), 1e-6);
    assertEquals(5000.0, gains.getKV(Millivolts.per(RotationsPerSecond)), 1e-6);
    assertEquals(6000.0, gains.getKA(Millivolts.per(RotationsPerSecondPerSecond)), 1e-6);
    assertEquals(7000.0, gains.getKG(Millivolts), 1e-6);
  }

  @Test
  public void shouldConvertLinearGains() {
    configureTuning(false);
    Gains<VoltageUnit, DistanceUnit, LinearVelocityUnit> gains =
        Gains.linearPosition(Volts)
            .withKP(VoltsPerMeter.ofNative(10.0))
            .withKV(VoltsPerMeterPerSecond.ofNative(2.0))
            .build();

    assertEquals(0.1, gains.getKP(Volts.per(Centimeters)), EPSILON);
    assertEquals(0.02, gains.getKV(Volts.per(Centimeters.per(Second))), EPSILON);
  }

  @Test
  public void shouldDefaultUnsetGainsToZeroInTheDefaultUnit() {
    configureTuning(true);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains =
        Gains.angularPosition(Volts).withPrefix("Unset").build();

    assertEquals(0.0, gains.getKP(VoltsPerRadian));
    assertEquals(0.0, gains.getKI(VoltsPerRadianSecond));
    assertEquals(0.0, gains.getKD(VoltsPerRadianPerSecond));
    assertEquals(0.0, gains.getKS(Volts));
    assertEquals(0.0, gains.getKV(VoltsPerRadianPerSecond));
    assertEquals(0.0, gains.getKA(VoltsPerRadianPerSecondSquared));
    assertEquals(0.0, gains.getKG(Volts));

    // Unset gains are published in the builder's default unit: volts per rotation
    assertUnit("/Unset/Gains/kP (V per R)", Volts.per(Rotations));
    assertUnit("/Unset/Gains/kI (V per R*s)", Volts.per(MultUnit.combine(Rotations, Seconds)));
    assertUnit("/Unset/Gains/kD (V per R per s)", Volts.per(Rotations.per(Second)));
    assertUnit("/Unset/Gains/kS (V)", Volts);
    assertUnit("/Unset/Gains/kV (V per R per s)", Volts.per(RotationsPerSecond));
    assertUnit("/Unset/Gains/kA (V per R per s per s)", Volts.per(RotationsPerSecond.per(Second)));
    assertUnit("/Unset/Gains/kG (V)", Volts);
    assertEquals(0.0, backend.getDouble("/Unset/Gains/kP (V per R)"));
    assertEquals(0.0, backend.getDouble("/Unset/Gains/kA (V per R per s per s)"));
  }

  @Test
  public void shouldPublishEachGainInItsDeclaredUnit() {
    configureTuning(true);
    perRotation("Hood");

    // The number shown is the one tuned in Phoenix Tuner, not a per-radian conversion
    assertEquals(1.0, backend.getDouble("/Hood/Gains/kP (V per R)"));
    assertEquals(3.0, backend.getDouble("/Hood/Gains/kD (V per R per s)"));
    assertEquals(5.0, backend.getDouble("/Hood/Gains/kV (V per R per s)"));
    assertUnit("/Hood/Gains/kP (V per R)", Volts.per(Rotations));
    assertUnit("/Hood/Gains/kI (V per R*s)", Volts.per(MultUnit.combine(Rotations, Seconds)));
    assertUnit("/Hood/Gains/kD (V per R per s)", Volts.per(RotationsPerSecond));
    assertUnit("/Hood/Gains/kS (V)", Volts);
    assertUnit("/Hood/Gains/kV (V per R per s)", Volts.per(RotationsPerSecond));
    assertUnit("/Hood/Gains/kA (V per R per s per s)", Volts.per(RotationsPerSecondPerSecond));
    assertUnit("/Hood/Gains/kG (V)", Volts);
  }

  @Test
  public void shouldPublishMixedDeclaredUnits() {
    configureTuning(true);
    Gains.angularPosition(Volts)
        .withPrefix("Mixed")
        .withKP(Millivolts.per(Degrees).ofNative(5.0))
        .withKV(Volts.per(RadiansPerSecond).ofNative(0.5))
        .build();

    assertEquals(5.0, backend.getDouble("/Mixed/Gains/kP (mV per °)"));
    assertEquals(0.5, backend.getDouble("/Mixed/Gains/kV (V per rad per s)"));
    assertUnit("/Mixed/Gains/kP (mV per °)", Millivolts.per(Degrees));
    assertUnit("/Mixed/Gains/kV (V per rad per s)", Volts.per(RadiansPerSecond));
  }

  @Test
  public void shouldReadDashboardEditsInTheDeclaredUnit() {
    configureTuning(true);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains = perRotation("Edit");

    backend.setDouble("/Edit/Gains/kP (V per R)", 2.0);
    backend.setDouble("/Edit/Gains/kA (V per R per s per s)", 1.0);
    TunableRegistry.update();

    assertEquals(2.0, gains.getKP(VoltsPerRotation), EPSILON);
    assertEquals(2.0 / (2.0 * Math.PI), gains.getKP(VoltsPerRadian), EPSILON);
    assertEquals(1.0, gains.getKA(VoltsPerRotationPerSecondSquared), EPSILON);
  }

  @Test
  public void shouldViewGainsInOtherControlledUnits() {
    configureTuning(true);
    Gains<VoltageUnit, DistanceUnit, LinearVelocityUnit> perMeter =
        Gains.linearPosition(Volts)
            .withPrefix("Drum")
            .withKP(VoltsPerMeter.ofNative(10.0))
            .withKS(Volts.of(0.5))
            .withKV(VoltsPerMeterPerSecond.ofNative(4.0))
            .build();
    // A drum of radius 0.05 m: one radian moves 0.05 m
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> perRadian =
        perMeter.view(Radians, RadiansPerSecond, 0.05);

    assertEquals(0.5, perRadian.getKP(VoltsPerRadian), EPSILON);
    assertEquals(0.5, perRadian.getKS(Volts), EPSILON);
    assertEquals(0.2, perRadian.getKV(VoltsPerRadianPerSecond), EPSILON);
    assertSame(Radians, perRadian.controlledUnit());
    assertSame(RadiansPerSecond, perRadian.derivativeUnit());
    assertSame(Volts, perRadian.outputUnit());

    // The view follows edits to the declared gains and notifies with itself
    AtomicInteger counter = new AtomicInteger(0);
    perRadian.onChange(
        g -> {
          assertSame(perRadian, g);
          counter.incrementAndGet();
        });
    backend.setDouble("/Drum/Gains/kP (V per m)", 20.0);
    TunableRegistry.update();
    assertEquals(1, counter.get());
    assertEquals(1.0, perRadian.getKP(VoltsPerRadian), EPSILON);
  }

  @Test
  public void shouldRejectBadViewRatios() {
    configureTuning(false);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains = perRotation(null);
    assertThrows(IllegalArgumentException.class, () -> gains.view(Radians, RadiansPerSecond, 0.0));
    assertThrows(IllegalArgumentException.class, () -> gains.view(Radians, RadiansPerSecond, -1.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> gains.view(Radians, RadiansPerSecond, Double.POSITIVE_INFINITY));
    assertThrows(
        IllegalArgumentException.class, () -> gains.view(Radians, RadiansPerSecond, Double.NaN));
  }

  @Test
  public void shouldExposeDefaultUnits() {
    configureTuning(false);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> position =
        Gains.angularPosition(Volts).build();
    assertSame(Volts, position.outputUnit());
    assertSame(Rotations, position.controlledUnit());
    assertSame(RotationsPerSecond, position.derivativeUnit());
    assertSame(Volts, Gains.angularPosition(Millivolts).build().baseOutputUnit());

    var velocity = Gains.angularVelocity(Amps).build();
    assertSame(RotationsPerSecond, velocity.controlledUnit());
    var linear = Gains.linearPosition(Volts).build();
    assertSame(Meters, linear.controlledUnit());
    assertSame(MetersPerSecond, linear.derivativeUnit());
    var linearVelocity = Gains.linearVelocity(Volts).build();
    assertSame(MetersPerSecond, linearVelocity.controlledUnit());
  }

  @Test
  public void shouldRejectNullUnitsAndGains() {
    assertThrows(
        NullPointerException.class, () -> Gains.builder(null, Rotations, RotationsPerSecond));
    assertThrows(NullPointerException.class, () -> Gains.builder(Volts, null, RotationsPerSecond));
    assertThrows(NullPointerException.class, () -> Gains.builder(Volts, Rotations, null));
    assertThrows(NullPointerException.class, () -> Gains.angularPosition(Volts).withKP(null));
  }

  @Test
  public void testRemoteEditNotifiesOncePerBatch() {
    configureTuning(true);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains =
        Gains.angularPosition(Volts)
            .withPrefix("Tuned")
            .withKP(VoltsPerRotation.ofNative(1.0))
            .withKD(VoltsPerRotationPerSecond.ofNative(0.1))
            .build();
    AtomicInteger counter = new AtomicInteger(0);
    gains.onChange(g -> counter.incrementAndGet());

    // No edits, no notification
    TunableRegistry.update();
    assertEquals(0, counter.get());

    // Two gains edited in the same loop produce one notification with both new values
    backend.setDouble("/Tuned/Gains/kP (V per R)", 2.0);
    backend.setDouble("/Tuned/Gains/kD (V per R per s)", 0.2);
    TunableRegistry.update();
    assertEquals(1, counter.get());
    assertEquals(2.0, gains.getKP(VoltsPerRotation), EPSILON);
    assertEquals(0.2, gains.getKD(VoltsPerRotationPerSecond), EPSILON);

    // Setting the same value again is not a change
    backend.setDouble("/Tuned/Gains/kP (V per R)", 2.0);
    TunableRegistry.update();
    assertEquals(1, counter.get());
  }

  @Test
  public void testImmutableWhenNotTuning() {
    configureTuning(false);
    Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains =
        Gains.angularPosition(Volts)
            .withPrefix("Locked")
            .withKP(VoltsPerRotation.ofNative(1.0))
            .build();
    AtomicInteger counter = new AtomicInteger(0);
    gains.onChange(g -> counter.incrementAndGet());

    backend.setDouble("/Locked/Gains/kP (V per R)", 5.0);
    TunableRegistry.update();
    assertEquals(1.0, gains.getKP(VoltsPerRotation), EPSILON);
    assertEquals(0, counter.get());
  }

  private void assertUnit(String path, Unit unit) {
    String properties = backend.getTunable(path).getConfig().getProperties();
    assertTrue(
        properties.contains("\"" + GompeiTunables.UNIT_PROPERTY + "\":\"" + unit.symbol() + "\""),
        path + " properties " + properties);
  }
}
