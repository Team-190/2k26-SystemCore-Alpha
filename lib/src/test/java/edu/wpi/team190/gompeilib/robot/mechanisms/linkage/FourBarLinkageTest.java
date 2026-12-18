package edu.wpi.team190.gompeilib.robot.mechanisms.linkage;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.encoder.interfaces.AbsoluteEncoderIO;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.GravityType;
import edu.wpi.team190.gompeilib.io.motor.config.MotionProfileConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.inputs.MotorTelemetry;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIO;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.motor.outputs.MotorRequest;
import edu.wpi.team190.gompeilib.io.motor.outputs.OpenLoopRequest;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.io.physics.PlantMechanismSim;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.AbsoluteEncoderArm;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkageConstants.LinkageState;
import java.util.List;
import java.util.Optional;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.ArgumentCaptor;
import org.mockito.MockedStatic;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

public class FourBarLinkageTest extends GompeiLibTestBase {
  private static final double AB = Units.inchesToMeters(6.5);
  private static final double BC = Units.inchesToMeters(8.945053);
  private static final double CD = Units.inchesToMeters(7.5);
  private static final double DA = Units.inchesToMeters(6.823672);

  private MockedStatic<Logger> logger;
  private MotorIO motor;
  private MotorIOFactory factory;
  private Consumer<MotorTelemetry> reading = t -> {};
  private Subsystem subsystem;

  @BeforeEach
  public void setUp() {
    logger = mockStatic(Logger.class);
    motor = mock(MotorIO.class);
    doAnswer(
            invocation -> {
              reading.accept(invocation.getArgument(0));
              return null;
            })
        .when(motor)
        .updateInputs(any());
    factory = mock(MotorIOFactory.class);
    when(factory.family()).thenReturn("Mock");
    when(factory.create(any())).thenReturn(motor);
    subsystem = mock(Subsystem.class, CALLS_REAL_METHODS);
    when(subsystem.getName()).thenReturn("Intake");
  }

  @AfterEach
  public void tearDown() {
    logger.close();
  }

  private static FourBarLinkageConstants constants() {
    ArmConstants arm =
        ArmConstants.builder()
            .withMotor(
                MotorConfig.builder()
                    .withCanId(40)
                    .withBus(CANBusId.named("rio"))
                    .withCurrentLimits(new CurrentLimits(40, 30))
                    .build())
            .withArmParameters(
                ArmConstants.ArmParameters.builder()
                    .withArmGearbox(DCMotor.getKrakenX60Foc(1))
                    .withMinAngle(Degrees.of(30.838927))
                    .withMaxAngle(Degrees.of(168.912511))
                    .withPlant(
                        PlantCharacterization.ofInertia(
                                DCMotor.getKrakenX60Foc(1), 60.0, KilogramSquareMeters.of(0.004))
                            .build())
                    .build())
            .withConstraints(AngularPositionConstraints.builder().build())
            .withVoltageOffsetStep(Volts.of(0.5))
            .withPositionOffsetStep(Degrees.of(1))
            .withCharacterization(
                CharacterizationConfig.voltage()
                    .withRampRate(VoltsPerSecond.ofNative(1))
                    .withStepOutput(Volts.of(3))
                    .withQuasistaticTimeout(Seconds.of(3))
                    .withDynamicTimeout(Seconds.of(3))
                    .build())
            .build();
    return FourBarLinkageConstants.builder()
        .withArm(arm)
        .withStartAngle(Degrees.of(168.912511))
        .withIntakeAngleOffset(Rotation2d.fromDegrees(-30.838927))
        .withZeroOffset(Rotation2d.fromRadians(Math.PI))
        .withLinkLengths(new FourBarLinkageConstants.LinkLengths(AB, BC, CD, DA))
        .withLinkBounds(new FourBarLinkageConstants.LinkBounds(0, 1, 2, 3))
        .withLinkConstants(new FourBarLinkageConstants.LinkConstants(0.1, 0.2, 0.3))
        .withPinLength(Units.inchesToMeters(6.125))
        .withLinkageOffset(new Translation3d(0.381, 0.141, 0.276))
        .build();
  }

  private FourBarLinkage linkage() {
    return new FourBarLinkage(
        factory,
        Optional.empty(),
        constants(),
        subsystem,
        "",
        new Setpoint<>(Degrees.of(30.838927), Degrees.of(1)));
  }

  private MotorRequest lastRequest() {
    ArgumentCaptor<MotorRequest> captor = ArgumentCaptor.forClass(MotorRequest.class);
    verify(motor, atLeastOnce()).setControl(captor.capture());
    List<MotorRequest> requests = captor.getAllValues();
    return requests.get(requests.size() - 1);
  }

  @Test
  public void testSeedsTheCrankAtItsStartAngle() {
    linkage();
    verify(motor).setPosition(Degrees.of(168.912511));
  }

  @Test
  public void testUsesAnAbsoluteEncoderArmWhenGivenAnEncoder() {
    FourBarLinkage linkage =
        new FourBarLinkage(
            factory,
            Optional.of(mock(AbsoluteEncoderIO.class)),
            constants(),
            subsystem,
            "",
            new Setpoint<>(Degrees.of(30.838927), Degrees.of(1)));
    assertInstanceOf(AbsoluteEncoderArm.class, linkage.getArm());
  }

  @Test
  public void testLinkPosesKeepTheLinksTheirLengthsAndCloseTheLoop() {
    for (double crankDegrees : new double[] {30.838927, 60, 100, 140, 168.912511}) {
      reading = t -> t.feedback.position = Degrees.of(crankDegrees);
      FourBarLinkage linkage = linkage();
      linkage.periodic();

      List<LinkageState> states = linkage.getLinkagePoses();
      assertEquals(4, states.size());
      Translation3d a = states.get(0).pose().getTranslation();
      Translation3d b = states.get(1).pose().getTranslation();
      Translation3d c = states.get(2).pose().getTranslation();
      Translation3d d = states.get(3).pose().getTranslation();

      String at = "at a crank angle of " + crankDegrees;
      assertEquals(0.0, a.getNorm(), 1e-9, at);
      assertEquals(AB, a.getDistance(b), 1e-6, at);
      assertEquals(BC, b.getDistance(c), 1e-6, at);
      assertEquals(CD, c.getDistance(d), 1e-6, at);
      assertEquals(DA, d.getDistance(a), 1e-6, at);
      // Everything stays in the linkage's plane
      for (Translation3d point : List.of(a, b, c, d)) assertEquals(0.0, point.getY(), 1e-9);
    }
  }

  @Test
  public void testRunsOpenLoopInVoltsOrTorqueCurrent() {
    FourBarLinkage linkage = linkage();
    linkage.setVoltageGoal(Volts.of(2));
    linkage.periodic();
    assertEquals(
        2.0,
        assertInstanceOf(OpenLoopRequest.VoltageOutput.class, lastRequest()).output().in(Volts),
        1e-9);

    linkage.setCurrentGoal(Amps.of(15));
    linkage.periodic();
    assertEquals(
        15.0,
        assertInstanceOf(OpenLoopRequest.CurrentOutput.class, lastRequest()).output().in(Amps),
        1e-9);
    assertEquals(15.0, linkage.getCurrentGoal().getNewSetpoint().in(Amps), 1e-9);
  }

  @Test
  public void testSimMechanismStartsAtTheStartAngle() {
    PlantMechanismSim sim =
        assertInstanceOf(PlantMechanismSim.class, FourBarLinkage.simMechanism(constants()));
    assertEquals(168.912511, sim.position().in(Degrees), 1e-9);
  }

  @Test
  public void testExposesTheCranksGoalsAndCommands() {
    FourBarLinkage linkage = linkage();
    linkage.setPositionGoal(Degrees.of(90));
    assertEquals(90.0, linkage.getPositionGoal().getNewSetpoint().in(Degrees), 1e-9);
    assertNotNull(linkage.getVoltageGoal());
    assertNotNull(linkage.waitUntilLinkageAtGoal());
    assertNotNull(linkage.characterize());
  }

  @Test
  public void testForwardsTheCranksStateAndGoals() {
    FourBarLinkage linkage = linkage();
    reading =
        t -> {
          t.feedback.position = Degrees.of(90);
          t.feedback.velocity = DegreesPerSecond.of(45);
          t.output.torqueCurrent = Amps.of(7);
          t.output.appliedVoltage = Volts.of(3);
        };
    linkage.periodic();
    assertEquals(45.0, linkage.getVelocity().in(DegreesPerSecond), 1e-9);
    assertEquals(7.0, linkage.getTorqueCurrent().in(Amps), 1e-9);

    linkage.setPositionGoal(new Setpoint<>(Degrees.of(90), Degrees.of(1)));
    assertTrue(linkage.atPositionGoal());
    assertTrue(linkage.atPositionGoal(Degrees.of(90)));
    assertFalse(linkage.atPositionGoal(Degrees.of(120)));

    linkage.setVoltageGoal(new Setpoint<>(Volts.of(3), Volts.of(0.5), Volts.of(-12), Volts.of(12)));
    assertEquals(3.0, linkage.getVoltageGoal().getNewSetpoint().in(Volts), 1e-9);
    assertTrue(linkage.atVoltageGoal());

    linkage.setCurrentGoal(new Setpoint<>(Amps.of(7), Amps.of(1)));
    assertTrue(linkage.atCurrentGoal());

    linkage.setPosition(Degrees.of(45));
    verify(motor).setPosition(Degrees.of(45));
  }

  @Test
  public void testIdlingStopsSendingRequests() {
    FourBarLinkage linkage = linkage();
    linkage.setVoltageGoal(Volts.of(2));
    linkage.periodic();
    linkage.setIdle();
    clearInvocations(motor);
    linkage.periodic();
    verify(motor, never()).setControl(any());
  }

  @Test
  public void testForwardsGainAndProfileChanges() {
    FourBarLinkage linkage = linkage();
    var gains =
        Gains.angularPosition(Volts).withPrefix("linkage/slot0").withKG(Volts.of(0.3)).build();
    linkage.setGains(gains);
    verify(motor).updateGains(SlotConfig.position(gains, GravityType.COSINE), GainSlot.ZERO);

    linkage.setProfile(
        AngularPositionConstraints.builder()
            .withMaxVelocity(RotationsPerSecond.of(0.5))
            .withMaxAcceleration(RotationsPerSecondPerSecond.of(0.5))
            .build());
    verify(motor)
        .updateMotionProfile(
            MotionProfileConfig.trapezoidal(
                RotationsPerSecond.of(0.5), RotationsPerSecondPerSecond.of(0.5)));
  }
}
