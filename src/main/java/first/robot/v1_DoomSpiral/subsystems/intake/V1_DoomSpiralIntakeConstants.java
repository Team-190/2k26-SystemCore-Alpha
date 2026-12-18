package first.robot.v1_DoomSpiral.subsystems.intake;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.encoder.config.AbsoluteEncoderConfig;
import edu.wpi.team190.gompeilib.io.encoder.config.SensorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.FollowerMotor;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.GravityType;
import edu.wpi.team190.gompeilib.io.motor.config.MotorAlignment;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SoftLimits;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkageConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkageConstants.LinkBounds;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkageConstants.LinkConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkageConstants.LinkLengths;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import first.robot.shared.subsystems.intake.IntakeConstants;
import first.robot.shared.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import java.util.Map;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;

/** DoomSpiral's intake: a roller on a four-bar linkage. */
public class V1_DoomSpiralIntakeConstants {
  public static final double INTAKE_VOLTAGE = 11.0;
  public static final double EXTAKE_VOLTAGE = -4.0;
  public static final double LINKAGE_SLOW_VOLTAGE = 1.5;

  private static final Angle LINKAGE_ANGLE_INCREMENT = Degrees.of(2.0);

  private static final double ROLLER_GEAR_RATIO = 8.0 / 3.0;
  private static final DCMotor ROLLER_GEARBOX = DCMotor.getKrakenX60(1);

  public static final GenericRollerConstants INTAKE_ROLLER_CONSTANTS =
      GenericRollerConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(20)
                  .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.COAST)
                  .withCurrentLimits(new CurrentLimits(40, 40))
                  .withGearRatio(ROLLER_GEAR_RATIO)
                  .withFollower(new FollowerMotor(21, MotorAlignment.OPPOSED))
                  .build())
          .withRollerGearbox(ROLLER_GEARBOX)
          // The old robot's moment of inertia
          .withPlant(
              PlantCharacterization.ofInertia(
                      ROLLER_GEARBOX, ROLLER_GEAR_RATIO, KilogramSquareMeters.of(0.0004))
                  .build())
          .withVoltageOffsetStep(Volts.of(0.25))
          .build();

  public static final Translation3d LINKAGE_OFFSET = new Translation3d(0.381, 0.141, 0.276);

  private static final double LINKAGE_GEAR_RATIO = 50.79235079;
  private static final DCMotor LINKAGE_GEARBOX = DCMotor.getKrakenX60(1);
  private static final Angle LINKAGE_MIN_ANGLE = Degrees.of(9.0);
  private static final Angle LINKAGE_MAX_ANGLE = Degrees.of(190.0);

  private static final ArmConstants LINKAGE_ARM_CONSTANTS =
      ArmConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(22)
                  .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.COAST)
                  .withCurrentLimits(new CurrentLimits(40, 40))
                  .withSoftLimits(SoftLimits.between(LINKAGE_MIN_ANGLE, LINKAGE_MAX_ANGLE))
                  .withGearRatio(LINKAGE_GEAR_RATIO)
                  // The gains the Talon ran, per crank rotation
                  .withSlot(
                      GainSlot.ZERO,
                      SlotConfig.position(
                          Gains.angularPosition(Volts)
                              .withPrefix("Intake/Linkage")
                              .withKP(VoltsPerRotation.ofNative(200.0))
                              .withKS(Volts.of(0.35537))
                              .build(),
                          GravityType.COSINE))
                  .build())
          .withArmParameters(
              ArmConstants.ArmParameters.builder()
                  .withArmGearbox(LINKAGE_GEARBOX)
                  .withMinAngle(LINKAGE_MIN_ANGLE)
                  .withMaxAngle(LINKAGE_MAX_ANGLE)
                  // Only kS was characterized; the old robot's moment of inertia stands in for
                  // the rest.
                  .withPlant(
                      PlantCharacterization.ofInertia(
                              LINKAGE_GEARBOX, LINKAGE_GEAR_RATIO, KilogramSquareMeters.of(0.004))
                          .withKS(Volts.of(0.35537))
                          .build())
                  .build())
          .withConstraints(
              AngularPositionConstraints.builder()
                  .withPrefix("Intake/Linkage")
                  .withMaxVelocity(RadiansPerSecond.of(50.0))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(15.0))
                  .withGoalTolerance(Degrees.of(1.0))
                  .build())
          .withCharacterization(
              CharacterizationConfig.voltage()
                  .withPrefix("Intake/Linkage/Characterization")
                  .withRampRate(VoltsPerSecond.ofNative(0.5))
                  .withStepOutput(Volts.of(2))
                  .withQuasistaticTimeout(Seconds.of(4))
                  .withDynamicTimeout(Seconds.of(2))
                  .withSettleTime(Seconds.of(1))
                  .build())
          .withPositionOffsetStep(LINKAGE_ANGLE_INCREMENT)
          .withVoltageOffsetStep(Volts.of(0.25))
          .build();

  /** The crank's CANcoder, which is logged but not used to seed the motor. */
  public static final AbsoluteEncoderConfig LINKAGE_ENCODER =
      AbsoluteEncoderConfig.builder()
          .withCanId(23)
          .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
          .withDirection(SensorDirection.CLOCKWISE_POSITIVE)
          // The old offset was -92.285156 rad, which wraps to this
          .withMagnetOffset(Radians.of(MathUtil.angleModulus(-92.285156)))
          .build();

  public static final FourBarLinkageConstants LINKAGE_CONSTANTS =
      FourBarLinkageConstants.builder()
          .withArm(LINKAGE_ARM_CONSTANTS)
          .withEncoder(LINKAGE_ENCODER)
          .withStartAngle(Degrees.of(9.0))
          .withIntakeAngleOffset(Rotation2d.fromDegrees(-30.9603232217))
          .withZeroOffset(Rotation2d.PI)
          .withLinkLengths(
              new LinkLengths(
                  Inches.of(6.943050).in(Meters),
                  Inches.of(8.809879).in(Meters),
                  Inches.of(8.284456).in(Meters),
                  Inches.of(6.4213032).in(Meters)))
          .withLinkBounds(
              new LinkBounds(
                  Inches.of(0.810921).in(Meters),
                  Inches.of(2.86545).in(Meters),
                  Inches.of(4.752162).in(Meters),
                  Inches.of(6.46545).in(Meters)))
          .withLinkConstants(
              new LinkConstants(
                  Inches.of(6.092560).in(Meters),
                  Inches.of(2.446682).in(Meters),
                  Inches.of(5.376661).in(Meters)))
          .withPinLength(Inches.of(6.125).in(Meters))
          .withLinkageOffset(LINKAGE_OFFSET)
          .build();

  private static Setpoint<org.wpilib.units.AngleUnit> linkageSetpoint(Angle angle) {
    return new Setpoint<>(angle, LINKAGE_ANGLE_INCREMENT, LINKAGE_MIN_ANGLE, LINKAGE_MAX_ANGLE);
  }

  public static final IntakeConstants INTAKE_CONSTANTS =
      IntakeConstants.builder()
          .withIntakeVoltage(INTAKE_VOLTAGE)
          .withSlowIntakeVoltage(5.0)
          .withExtakeVoltage(EXTAKE_VOLTAGE)
          .withAgitateVoltage(3.0)
          .withLinkageSlowVoltage(LINKAGE_SLOW_VOLTAGE)
          .withRollerConstants(INTAKE_ROLLER_CONSTANTS)
          .withLinkageConstants(LINKAGE_CONSTANTS)
          .withIntakeStates(
              Map.of(
                  IntakeState.STOW, linkageSetpoint(Degrees.of(9.0)),
                  IntakeState.INTAKE, linkageSetpoint(Degrees.of(168.134766 + 18.0)),
                  IntakeState.AGITATE, linkageSetpoint(Degrees.of(168.134766 + 18.0))))
          .withAtStowTolerance(Degrees.of(30.0))
          .withAgitateOutAngle(Degrees.of(186.134766))
          .withAgitateTravel(Degrees.of(91.134766))
          .withAgitateOutStallCurrentAmps(35.0)
          .withAgitateInStallCurrentAmps(-45.0)
          .build();
}
