package edu.wpi.team190.gompeilib.robot.mechanisms.turret;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.MotionProfileConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.inputs.MotorTelemetry;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIO;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.motor.outputs.MotorRequest;
import edu.wpi.team190.gompeilib.io.motor.outputs.OpenLoopRequest;
import edu.wpi.team190.gompeilib.io.motor.outputs.OutputType;
import edu.wpi.team190.gompeilib.io.motor.outputs.PositionRequest;
import edu.wpi.team190.gompeilib.io.motor.outputs.ProfileMode;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.io.physics.PlantMechanismSim;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.turret.Turret.TurretState;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.ArgumentCaptor;
import org.mockito.MockedStatic;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.measure.Angle;

public class TurretTest extends GompeiLibTestBase {
  private MockedStatic<Logger> logger;
  private MotorIO motor;
  private MotorIOFactory factory;
  private Consumer<MotorTelemetry> reading = t -> {};
  private Subsystem subsystem;

  private Pose2d robotPose = new Pose2d();
  private ChassisVelocities robotVelocity = new ChassisVelocities();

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
    when(subsystem.getName()).thenReturn("Shooter");
  }

  @AfterEach
  public void tearDown() {
    logger.close();
  }

  private static ArmConstants arm(OutputType outputType) {
    return arm(outputType, Degrees.of(-270), Degrees.of(270));
  }

  private static ArmConstants arm(OutputType outputType, Angle min, Angle max) {
    return ArmConstants.builder()
        .withMotor(
            MotorConfig.builder()
                .withCanId(20)
                .withBus(CANBusId.named("rio"))
                .withCurrentLimits(new CurrentLimits(40, 30))
                .build())
        .withArmParameters(
            ArmConstants.ArmParameters.builder()
                .withArmGearbox(DCMotor.getKrakenX44Foc(1))
                .withMinAngle(min)
                .withMaxAngle(max)
                .withPlant(
                    PlantCharacterization.ofInertia(
                            DCMotor.getKrakenX44Foc(1), 20.0, KilogramSquareMeters.of(0.05))
                        .build())
                .build())
        .withConstraints(
            AngularPositionConstraints.builder()
                .withMaxVelocity(RotationsPerSecond.of(1.0))
                .withMaxAcceleration(RotationsPerSecondPerSecond.of(2.0))
                .withGoalTolerance(Degrees.of(1.0))
                .build())
        .withVoltageOffsetStep(Volts.of(0.5))
        .withPositionOffsetStep(Degrees.of(5))
        .withCurrentOffsetStep(Amps.of(2))
        .withClosedLoopOutputType(outputType)
        .withCharacterization(
            CharacterizationConfig.voltage()
                .withRampRate(VoltsPerSecond.ofNative(1))
                .withStepOutput(Volts.of(3))
                .withQuasistaticTimeout(Seconds.of(3))
                .withDynamicTimeout(Seconds.of(3))
                .build())
        .build();
  }

  private static Gains<?, AngleUnit, AngularVelocityUnit> voltsFeedforward(double kV) {
    return Gains.angularPosition(Volts).withKV(VoltsPerRadianPerSecond.ofNative(kV)).build();
  }

  private static Gains<?, AngleUnit, AngularVelocityUnit> ampsFeedforward(double kV) {
    return Gains.angularPosition(Amps).withKV(AmpsPerRadianPerSecond.ofNative(kV)).build();
  }

  private static TurretConstants.TurretConstantsBuilder constants(
      OutputType outputType, Gains<?, AngleUnit, AngularVelocityUnit> feedforward) {
    return TurretConstants.builder()
        .withArm(arm(outputType))
        .withRobotToTurretTransform(new Transform3d())
        .withAimingFeedforwardGains(feedforward);
  }

  private Turret turret(TurretConstants constants) {
    return new Turret(factory, subsystem, "", () -> robotPose, () -> robotVelocity, constants);
  }

  private Turret turret() {
    return turret(constants(OutputType.VOLTAGE, voltsFeedforward(0.0)).build());
  }

  private MotorRequest lastRequest() {
    ArgumentCaptor<MotorRequest> captor = ArgumentCaptor.forClass(MotorRequest.class);
    verify(motor, atLeastOnce()).setControl(captor.capture());
    List<MotorRequest> requests = captor.getAllValues();
    return requests.get(requests.size() - 1);
  }

  @Test
  public void testStartsIdleAtZero() {
    Turret turret = turret();
    assertEquals(TurretState.IDLE, turret.getState());
    assertFalse(turret.isWrapping());
    verify(motor).setPosition(Radians.zero());
  }

  @Test
  public void testRejectsAFeedforwardInAnotherOutputThanThePositionLoop() {
    assertThrows(
        IllegalArgumentException.class,
        () -> turret(constants(OutputType.VOLTAGE, ampsFeedforward(1.0)).build()));
    assertThrows(
        IllegalArgumentException.class,
        () -> turret(constants(OutputType.CURRENT, voltsFeedforward(1.0)).build()));
  }

  @Test
  public void testRunsOpenLoopInVolts() {
    Turret turret = turret();
    turret.setVoltageGoal(Volts.of(3));
    turret.periodic();

    assertEquals(TurretState.OPEN_LOOP_VOLTAGE_CONTROL, turret.getState());
    OpenLoopRequest.VoltageOutput request =
        assertInstanceOf(OpenLoopRequest.VoltageOutput.class, lastRequest());
    assertEquals(3.0, request.output().in(Volts), 1e-9);
  }

  @Test
  public void testRunsOpenLoopInTorqueCurrent() {
    Turret turret = turret();
    turret.setCurrentGoal(Amps.of(10));
    turret.periodic();

    assertEquals(TurretState.OPEN_LOOP_CURRENT_CONTROL, turret.getState());
    OpenLoopRequest.CurrentOutput request =
        assertInstanceOf(OpenLoopRequest.CurrentOutput.class, lastRequest());
    assertEquals(10.0, request.output().in(Amps), 1e-9);
  }

  @Test
  public void testPositionGoalsAreUnprofiledByDefault() {
    Turret turret = turret();
    turret.setPositionGoal(Degrees.of(90));
    turret.periodic();

    assertEquals(TurretState.CLOSED_LOOP_POSITION_CONTROL, turret.getState());
    PositionRequest.PositionVoltage request =
        assertInstanceOf(PositionRequest.PositionVoltage.class, lastRequest());
    assertEquals(90.0, request.position().in(Degrees), 1e-9);
    assertEquals(0.0, request.feedforward().in(Volts), 1e-9);
  }

  @Test
  public void testPositionGoalsFollowTheProfileWhenConfigured() {
    Turret turret =
        turret(
            constants(OutputType.VOLTAGE, voltsFeedforward(0.0))
                .withPositionProfileMode(ProfileMode.PROFILED)
                .build());
    turret.setPositionGoal(Rotation2d.fromDegrees(45));
    turret.periodic();

    PositionRequest.ProfiledPositionVoltage request =
        assertInstanceOf(PositionRequest.ProfiledPositionVoltage.class, lastRequest());
    assertEquals(45.0, request.position().in(Degrees), 1e-9);
  }

  @Test
  public void testAngleToGoalIsRelativeToTheRobotsHeading() {
    Turret turret = turret();
    Pose2d facingLeft = new Pose2d(0, 0, Rotation2d.fromDegrees(90));
    assertEquals(-90.0, turret.angleToGoal(new Translation2d(1, 0), facingLeft).getDegrees(), 1e-9);
    assertEquals(0.0, turret.angleToGoal(new Translation2d(0, 1), facingLeft).getDegrees(), 1e-9);
  }

  @Test
  public void testAimsTheShortWayFromWhereItIs() {
    // The turret is at 170 degrees; the target is at -170, so it aims at 190 rather than -170
    reading = t -> t.feedback.position = Degrees.of(170);
    Turret turret = turret();
    turret.periodic(); // Reads where it is
    turret.setFieldRelativeGoal(new Translation2d(-1, -Math.tan(Math.toRadians(10))));
    turret.periodic();

    assertEquals(TurretState.CLOSED_LOOP_AUTO_AIM_CONTROL, turret.getState());
    PositionRequest.PositionVoltage request =
        assertInstanceOf(PositionRequest.PositionVoltage.class, lastRequest());
    assertEquals(190.0, request.position().in(Degrees), 1e-6);
  }

  @Test
  public void testAimingFeedforwardIsInThePositionLoopsOutput() {
    // Driving +y past a target 1 m ahead turns the line of sight at -1 rad/s
    robotVelocity = new ChassisVelocities(0, 1, 0);
    Turret voltage = turret(constants(OutputType.VOLTAGE, voltsFeedforward(2.0)).build());
    voltage.setFieldRelativeGoal(new Translation2d(1, 0));
    voltage.periodic();
    PositionRequest.PositionVoltage volts =
        assertInstanceOf(PositionRequest.PositionVoltage.class, lastRequest());
    assertEquals(-2.0, volts.feedforward().in(Volts), 1e-9);

    clearInvocations(motor);
    Turret current = turret(constants(OutputType.CURRENT, ampsFeedforward(3.0)).build());
    current.setFieldRelativeGoal(new Translation2d(1, 0));
    current.periodic();
    PositionRequest.PositionCurrent amps =
        assertInstanceOf(PositionRequest.PositionCurrent.class, lastRequest());
    assertEquals(-3.0, amps.feedforward().in(Amps), 1e-9);
  }

  @Test
  public void testUnwrapsNearTheEndOfItsTravelThenGoesBack() {
    // Each loop acts on what the motor read the loop before
    reading =
        t -> {
          t.feedback.position = Degrees.of(265);
          t.feedback.velocity = DegreesPerSecond.of(60);
        };
    Turret turret = turret();
    turret.setPositionGoal(Degrees.of(260));
    turret.periodic();
    assertEquals(TurretState.CLOSED_LOOP_POSITION_CONTROL, turret.getState());

    // 100 ms at 60 degrees per second reaches the end of the travel at 270
    assertTrue(turret.outOfRange());
    turret.periodic();
    assertEquals(TurretState.UNWRAPPING, turret.getState());
    assertTrue(turret.isWrapping());
    PositionRequest.ProfiledPositionVoltage request =
        assertInstanceOf(PositionRequest.ProfiledPositionVoltage.class, lastRequest());
    // The same heading as 260 degrees, nearest the middle of the travel
    assertEquals(-100.0, request.position().in(Degrees), 1e-6);

    // Goals are ignored while it unwraps
    turret.setVoltageGoal(Volts.of(5));
    assertEquals(TurretState.UNWRAPPING, turret.getState());

    reading =
        t -> {
          t.feedback.position = Degrees.of(-99);
          t.feedback.velocity = DegreesPerSecond.of(0);
        };
    turret.periodic();
    turret.periodic();
    assertEquals(TurretState.CLOSED_LOOP_POSITION_CONTROL, turret.getState());
    // It reports wrapping for the loop it finished in
    turret.periodic();
    assertFalse(turret.isWrapping());
  }

  @Test
  public void testOpenLoopNeverUnwraps() {
    reading = t -> t.feedback.position = Degrees.of(270);
    Turret turret = turret();
    turret.setVoltageGoal(Volts.of(1));
    turret.periodic();
    turret.periodic();
    assertTrue(turret.outOfRange());
    assertEquals(TurretState.OPEN_LOOP_VOLTAGE_CONTROL, turret.getState());
  }

  @Test
  public void testZeroDrivesBackAlongTheProfile() {
    Turret turret = turret();
    turret.zero();
    turret.periodic();

    assertEquals(TurretState.ZERO, turret.getState());
    PositionRequest.ProfiledPositionVoltage request =
        assertInstanceOf(PositionRequest.ProfiledPositionVoltage.class, lastRequest());
    assertEquals(0.0, request.position().in(Degrees), 1e-9);
  }

  @Test
  public void testSimMechanismStartsAtZero() {
    PlantMechanismSim sim =
        assertInstanceOf(
            PlantMechanismSim.class,
            Turret.simMechanism(constants(OutputType.VOLTAGE, voltsFeedforward(0)).build()));
    assertEquals(0.0, sim.position().in(Radians), 1e-9);
  }

  @Test
  public void testExposesTheArmsGoalsAndCommands() {
    Turret turret = turret();
    assertNotNull(turret.getVoltageGoal());
    assertNotNull(turret.getCurrentGoal());
    assertNotNull(turret.getPositionGoal());
    assertNotNull(turret.stopTurret());
    assertNotNull(turret.reset());
    assertNotNull(turret.waitUntilAtGoal());
    assertNotNull(turret.characterize());
    assertTrue(turret.atPositionGoal(Radians.zero()));
  }

  @Test
  public void testAimingFeedforwardInDutyCycle() {
    robotVelocity = new ChassisVelocities(0, 1, 0);
    Turret turret =
        turret(
            constants(
                    OutputType.DUTY_CYCLE,
                    Gains.angularPosition(Value)
                        .withKV(Value.per(RadiansPerSecond).ofNative(0.5))
                        .build())
                .build());
    turret.setFieldRelativeGoal(new Translation2d(1, 0));
    turret.periodic();
    PositionRequest.PositionDutyCycle request =
        assertInstanceOf(PositionRequest.PositionDutyCycle.class, lastRequest());
    assertEquals(-0.5, request.feedforward(), 1e-9);
  }

  @Test
  public void testNoAimingFeedforwardOnTopOfTheTarget() {
    robotVelocity = new ChassisVelocities(1, 1, 0);
    Turret turret = turret(constants(OutputType.VOLTAGE, voltsFeedforward(2.0)).build());
    turret.setFieldRelativeGoal(new Translation2d(0.05, 0));
    turret.periodic();
    PositionRequest.PositionVoltage request =
        assertInstanceOf(PositionRequest.PositionVoltage.class, lastRequest());
    assertEquals(0.0, request.feedforward().in(Volts), 1e-9);
  }

  private Turret turretFromZeroTo615() {
    return turret(
        TurretConstants.builder()
            .withArm(arm(OutputType.VOLTAGE, Degrees.of(0), Degrees.of(615)))
            .withRobotToTurretTransform(new Transform3d())
            .withAimingFeedforwardGains(voltsFeedforward(0.0))
            .build());
  }

  @Test
  public void testAimsBelowZeroAtTheSameHeadingInsideItsTravel() {
    // A travel of 0 to 615 degrees: an aim of -10 degrees is 350 degrees, not a clamp to 0
    reading = t -> t.feedback.position = Degrees.of(300);
    Turret turret = turretFromZeroTo615();
    turret.periodic();
    turret.setFieldRelativeGoal(new Translation2d(1, -Math.tan(Math.toRadians(10))));
    turret.periodic();

    assertEquals(TurretState.CLOSED_LOOP_AUTO_AIM_CONTROL, turret.getState());
    PositionRequest.PositionVoltage request =
        assertInstanceOf(PositionRequest.PositionVoltage.class, lastRequest());
    assertEquals(350.0, request.position().in(Degrees), 1e-6);
  }

  @Test
  public void testAimsAtTheNearerOfTwoAnglesForTheSameHeadingInsideItsTravel() {
    // A travel of 0 to 615 degrees at 300: an aim of 0 degrees is both 0 and 360, and 360 is nearer
    reading = t -> t.feedback.position = Degrees.of(300);
    Turret turret = turretFromZeroTo615();
    turret.periodic();
    turret.setFieldRelativeGoal(new Translation2d(1, 0));
    turret.periodic();

    assertEquals(TurretState.CLOSED_LOOP_AUTO_AIM_CONTROL, turret.getState());
    PositionRequest.PositionVoltage request =
        assertInstanceOf(PositionRequest.PositionVoltage.class, lastRequest());
    assertEquals(360.0, request.position().in(Degrees), 1e-6);
  }

  @Test
  public void testClampsAnAimNoAngleOfWhichIsInsideItsTravel() {
    // A travel of -90 to 90 degrees: an aim straight behind is out of reach, so it clamps to 90
    Turret turret =
        turret(
            TurretConstants.builder()
                .withArm(arm(OutputType.VOLTAGE, Degrees.of(-90), Degrees.of(90)))
                .withRobotToTurretTransform(new Transform3d())
                .withAimingFeedforwardGains(voltsFeedforward(0.0))
                .build());
    turret.periodic();
    turret.setFieldRelativeGoal(new Translation2d(-1, 0));
    turret.periodic();

    assertEquals(TurretState.CLOSED_LOOP_AUTO_AIM_CONTROL, turret.getState());
    PositionRequest.PositionVoltage request =
        assertInstanceOf(PositionRequest.PositionVoltage.class, lastRequest());
    assertEquals(90.0, request.position().in(Degrees), 1e-6);
  }

  @Test
  public void testUnwrapsToAnAimBelowZeroWhenItIsOnlyInReachTheLongWay() {
    reading = t -> t.feedback.position = Degrees.of(20);
    Turret turret = turretFromZeroTo615();
    turret.periodic();
    turret.setFieldRelativeGoal(new Translation2d(1, -Math.tan(Math.toRadians(10))));
    turret.periodic();

    assertEquals(TurretState.UNWRAPPING, turret.getState());
    assertEquals(350.0, turret.getPositionGoal().getNewSetpoint().in(Degrees), 1e-6);
  }

  @Test
  public void testUnwrapsNearTheStartOfItsTravelAndIgnoresGoalsWhileItDoes() {
    reading =
        t -> {
          t.feedback.position = Degrees.of(-270);
          t.feedback.velocity = DegreesPerSecond.of(0);
        };
    Turret turret = turret();
    turret.setFieldRelativeGoal(new Translation2d(1, 0));
    turret.periodic();
    assertTrue(turret.outOfRange());
    turret.periodic();
    assertEquals(TurretState.UNWRAPPING, turret.getState());

    turret.setCurrentGoal(Amps.of(5));
    turret.setPositionGoal(Degrees.of(10));
    turret.setFieldRelativeGoal(new Translation2d(0, 1));
    assertEquals(TurretState.UNWRAPPING, turret.getState());
  }

  @Test
  public void testForwardsToTheArm() {
    reading =
        t -> {
          t.output.appliedVoltage = Volts.of(3);
          t.output.torqueCurrent = Amps.of(4);
        };
    Turret turret = turret();
    turret.setVoltageGoal(Volts.of(3));
    turret.periodic();
    assertTrue(turret.atVoltageGoal());
    turret.setCurrentGoal(Amps.of(4));
    turret.periodic();
    assertTrue(turret.atCurrentGoal());

    turret.setPosition(Degrees.of(30));
    verify(motor).setPosition(Degrees.of(30));

    Gains<?, AngleUnit, AngularVelocityUnit> gains = voltsFeedforward(1.0);
    turret.updateGains(gains);
    verify(motor).updateGains(SlotConfig.position(gains), GainSlot.ZERO);

    turret.updateConstraints(
        AngularPositionConstraints.builder()
            .withMaxVelocity(RotationsPerSecond.of(0.5))
            .withMaxAcceleration(RotationsPerSecondPerSecond.of(0.5))
            .build());
    verify(motor)
        .updateMotionProfile(
            MotionProfileConfig.trapezoidal(
                RotationsPerSecond.of(0.5), RotationsPerSecondPerSecond.of(0.5)));
  }

  @Test
  public void testCommandsSetTheTurretsGoals() {
    Turret turret = turret();
    turret.setPositionGoal(Degrees.of(90));
    Command stop = turret.stopTurret();
    stop.initialize();
    assertEquals(TurretState.OPEN_LOOP_VOLTAGE_CONTROL, turret.getState());
    assertEquals(0.0, turret.getVoltageGoal().getNewSetpoint().in(Volts), 1e-9);

    clearInvocations(motor);
    Command reset = turret.reset();
    reset.initialize();
    while (!reset.isFinished()) reset.execute();
    reset.end(false);
    assertEquals(0.0, turret.getPositionGoal().getNewSetpoint().in(Degrees), 1e-9);
    assertEquals(TurretState.OPEN_LOOP_VOLTAGE_CONTROL, turret.getState());
    verify(motor).setPosition(Radians.zero());

    Command characterize = turret.characterize();
    characterize.initialize();
    assertEquals(TurretState.IDLE, turret.getState());
  }

  /** Whether the turret counts as leaving its ±270° travel at a position and velocity. */
  private boolean outOfRangeAt(double degrees, double degreesPerSecond) {
    reading =
        t -> {
          t.feedback.position = Degrees.of(degrees);
          t.feedback.velocity = DegreesPerSecond.of(degreesPerSecond);
        };
    Turret turret = turret();
    turret.periodic();
    return turret.outOfRange();
  }

  @Test
  public void testLooksAheadTowardEitherEndOfItsTravel() {
    // 100 ms at 60 degrees per second carries it 6 degrees: from 265 past either stop at 270
    assertTrue(outOfRangeAt(-265, -60));
    assertTrue(outOfRangeAt(265, 60));
    // Moving away from either stop is in range
    assertFalse(outOfRangeAt(-265, 60));
    assertFalse(outOfRangeAt(265, -60));
    // Short of either stop is in range
    assertFalse(outOfRangeAt(-260, -30));
    assertFalse(outOfRangeAt(260, 30));
  }

  @Test
  public void testUnwrapsWhenHeadingPastTheStartOfItsTravel() {
    reading =
        t -> {
          t.feedback.position = Degrees.of(-265);
          t.feedback.velocity = DegreesPerSecond.of(-60);
        };
    Turret turret = turret();
    turret.setPositionGoal(Degrees.of(-260));
    turret.periodic();
    turret.periodic();
    assertEquals(TurretState.UNWRAPPING, turret.getState());
    PositionRequest.ProfiledPositionVoltage request =
        assertInstanceOf(PositionRequest.ProfiledPositionVoltage.class, lastRequest());
    // The same heading as -260 degrees, nearest the middle of the travel
    assertEquals(100.0, request.position().in(Degrees), 1e-6);
  }
}
