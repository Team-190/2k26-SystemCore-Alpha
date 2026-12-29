package edu.wpi.team190.gompeilib.robot.common.characterization;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.characterization.CharacterizationRoutine;
import edu.wpi.team190.gompeilib.io.motor.config.GravityType;
import edu.wpi.team190.gompeilib.io.motor.outputs.OpenLoopRequest;
import edu.wpi.team190.gompeilib.io.motor.outputs.RequestOptions;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismCore;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismTestSupport.TestMechanism;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismTestSupport.TestMotors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.MockedStatic;
import org.wpilib.command2.Command;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.VoltageUnit;

public class CharacterizableTest extends GompeiLibTestBase {
  private MockedStatic<Logger> logger;
  private TestMotors motors;
  private TestMechanism mechanism;

  @BeforeEach
  public void setUp() {
    logger = mockStatic(Logger.class);
    motors = new TestMotors();
    mechanism = new TestMechanism(motors);
  }

  @AfterEach
  public void tearDown() {
    logger.close();
  }

  @Test
  public void testIsUnconstrainedByDefault() {
    assertTrue(mechanism.characterizationConstraint().isEmpty());
    assertEquals(GravityType.NONE, mechanism.characterizationGravity());
    assertTrue(mechanism.characterizationDistancePerRadian().isEmpty());
  }

  @Test
  public void testCharacterizesInTorqueCurrent() {
    CharacterizationConfig<CurrentUnit> config =
        CharacterizationConfig.current()
            .withRampRate(AmpsPerSecond.ofNative(2))
            .withStepOutput(Amps.of(20))
            .withQuasistaticTimeout(Seconds.of(3))
            .withDynamicTimeout(Seconds.of(3))
            .build();

    CharacterizationRoutine.MechanismTarget<CurrentUnit> target =
        (CharacterizationRoutine.MechanismTarget<CurrentUnit>)
            mechanism.characterizationTarget(
                config, mechanism.voltageControl(), mechanism.currentControl());
    assertEquals(
        mechanism.currentControl().request(Amps.of(5)), target.request().apply(Amps.of(5)));

    Command command =
        mechanism.characterize(config, mechanism.voltageControl(), mechanism.currentControl());
    command.initialize();
    command.execute();
    command.execute();
    verify(motors.motor, atLeastOnce()).setControl(isA(OpenLoopRequest.CurrentOutput.class));
  }

  @Test
  public void testTargetDrivesThroughTheCore() {
    CharacterizationRoutine.MechanismTarget<VoltageUnit> target =
        (CharacterizationRoutine.MechanismTarget<VoltageUnit>)
            mechanism.<VoltageUnit>characterizationTarget(mechanism.voltageControl()::request);
    assertSame(mechanism.core(), target.core());
    assertTrue(target.constraint().isEmpty());
    assertEquals(GravityType.NONE, target.gravity());
    assertTrue(target.distancePerRadian().isEmpty());
    assertEquals(
        new OpenLoopRequest.VoltageOutput(Volts.of(1.5), true, RequestOptions.DEFAULT),
        target.request().apply(Volts.of(1.5)));
  }

  @Test
  public void testCharacterizeIdlesAndDrivesTheMechanism() {
    mechanism.setVoltageGoal(Volts.of(4));
    Command command =
        mechanism.characterize(
            CharacterizationConfig.voltage()
                .withRampRate(VoltsPerSecond.ofNative(1))
                .withStepOutput(Volts.of(3))
                .withQuasistaticTimeout(Seconds.of(3))
                .withDynamicTimeout(Seconds.of(3))
                .build(),
            mechanism.voltageControl()::request);
    assertTrue(command.getRequirements().contains(motors.subsystem));

    command.initialize();
    command.execute(); // idles and zeroes the output
    command.execute(); // sees the mechanism is stopped
    command.execute();
    assertEquals(MechanismCore.IDLE, mechanism.getMode());
    verify(motors.motor, atLeastOnce()).setControl(isA(OpenLoopRequest.VoltageOutput.class));
    logger.verify(
        () -> Logger.recordOutput("Test/Mechanism/Characterization/State", "quasistatic-forward"),
        atLeastOnce());
  }
}
