package first.robot.shared.subsystems.fourbarlinkage;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.encoder.interfaces.AbsoluteEncoderIO;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.GravityType;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.physics.MechanismSim;
import edu.wpi.team190.gompeilib.io.physics.PlantMechanismSim;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.AbsoluteEncoderArm;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.Arm;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import first.robot.shared.subsystems.fourbarlinkage.FourBarLinkageConstants.LinkageState;
import java.util.List;
import java.util.Optional;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * A four-bar linkage driven at its crank by a GompeiLib {@link Arm}. It works out where each link
 * is from the crank's angle, for visualization.
 */
public class FourBarLinkage {
  @Getter private final Arm arm;
  private final String aKitTopic;

  private final FourBarLinkageConstants constants;

  private final LoggedMechanism2d mechanism2d;
  private final LoggedMechanismLigament2d crank;
  private final LoggedMechanismLigament2d coupler;
  private final LoggedMechanismLigament2d follower;
  private final LoggedMechanismLigament2d ground;

  /**
   * The crank's physics sim. Unlike {@link Arm#simMechanism}, which starts the arm at its minimum
   * angle, it starts the crank at the linkage's start angle, where the crank's encoder is seeded,
   * so the sim and the encoder agree from the first loop.
   *
   * @param constants the linkage's constants
   * @return the crank's physics sim
   */
  public static MechanismSim simMechanism(FourBarLinkageConstants constants) {
    ArmConstants.ArmParameters parameters = constants.arm.armParameters;
    return new PlantMechanismSim(
        parameters.armGearbox(),
        constants.arm.motor.gearRatio,
        parameters.plant(),
        parameters.minAngle(),
        parameters.maxAngle(),
        constants.startAngle);
  }

  /**
   * Creates a linkage.
   *
   * @param motorFactory how to build the crank's motors
   * @param encoder the crank's absolute encoder, logged every loop, if it has one
   * @param constants the linkage's constants
   * @param subsystem the subsystem this linkage belongs to
   * @param name appended to "Linkage" in the linkage's log topic
   * @param positionGoal the initial position goal
   * @param voltageGoal the initial voltage goal
   */
  public FourBarLinkage(
      MotorIOFactory motorFactory,
      Optional<AbsoluteEncoderIO> encoder,
      FourBarLinkageConstants constants,
      Subsystem subsystem,
      String name,
      Setpoint<AngleUnit> positionGoal,
      Setpoint<VoltageUnit> voltageGoal) {
    this.constants = constants;
    aKitTopic = subsystem.getName() + "/Linkage" + name;

    arm =
        encoder.isPresent()
            ? new AbsoluteEncoderArm(
                motorFactory,
                subsystem,
                "Linkage" + name,
                constants.arm,
                encoder.get(),
                positionGoal,
                voltageGoal)
            : new Arm(
                motorFactory,
                subsystem,
                "Linkage" + name,
                constants.arm,
                positionGoal,
                voltageGoal);
    arm.setPosition(constants.startAngle);

    mechanism2d =
        new LoggedMechanism2d(constants.linkageOffset.getX(), constants.linkageOffset.getZ());
    LoggedMechanismRoot2d root2d = mechanism2d.getRoot("Linkage", 0.5, 0.5);
    crank = root2d.append(new LoggedMechanismLigament2d("Crank", constants.linkLengths.AB(), 0));
    coupler = crank.append(new LoggedMechanismLigament2d("Coupler", constants.linkLengths.BC(), 0));
    follower =
        coupler.append(new LoggedMechanismLigament2d("Follower", constants.linkLengths.CD(), 0));
    ground =
        follower.append(new LoggedMechanismLigament2d("Ground", constants.linkLengths.DA(), 0));
  }

  /** Creates a linkage with a 0 V voltage goal. */
  public FourBarLinkage(
      MotorIOFactory motorFactory,
      Optional<AbsoluteEncoderIO> encoder,
      FourBarLinkageConstants constants,
      Subsystem subsystem,
      String name,
      Setpoint<AngleUnit> positionGoal) {
    this(
        motorFactory,
        encoder,
        constants,
        subsystem,
        name,
        positionGoal,
        new Setpoint<>(Volts.of(0), constants.arm.voltageOffsetStep, Volts.of(-12), Volts.of(12)));
  }

  @Trace
  public void periodic() {
    arm.periodic();

    List<Rotation2d> currentPoses = getLinkagePoses().stream().map(LinkageState::rotation).toList();

    Rotation2d crankAngle = currentPoses.get(0);
    Rotation2d couplerAngle = currentPoses.get(1);
    Rotation2d followerAngle = currentPoses.get(2);
    Rotation2d groundAngle = currentPoses.get(3);

    crank.setAngle(crankAngle);
    coupler.setAngle(couplerAngle.minus(crankAngle));
    follower.setAngle(followerAngle.minus(couplerAngle));
    ground.setAngle(groundAngle.minus(followerAngle));

    Logger.recordOutput(aKitTopic + "/LinkageMechanism", mechanism2d);
  }

  /** The crank's angle. */
  public Angle getPosition() {
    return Radians.of(arm.getPosition().in(Radians));
  }

  public AngularVelocity getVelocity() {
    return RadiansPerSecond.of(arm.getVelocity().in(RadiansPerSecond));
  }

  /** Stops driving the crank. */
  public void setIdle() {
    arm.idle();
  }

  public void setVoltageGoal(Voltage voltage) {
    arm.setVoltageGoal(voltage);
  }

  public void setVoltageGoal(Setpoint<VoltageUnit> voltageGoal) {
    arm.setVoltageGoal(voltageGoal);
  }

  public void setPositionGoal(Angle position) {
    arm.setPositionGoal(position);
  }

  public void setPositionGoal(Setpoint<AngleUnit> positionGoal) {
    arm.setPositionGoal(positionGoal);
  }

  public Setpoint<AngleUnit> getPositionGoal() {
    return arm.getPositionGoal();
  }

  public Setpoint<VoltageUnit> getVoltageGoal() {
    return arm.getVoltageGoal();
  }

  public void setPosition(Angle position) {
    arm.setPosition(position);
  }

  public boolean atPositionGoal() {
    return arm.atPositionGoal();
  }

  public boolean atPositionGoal(Angle positionReference) {
    return arm.atPositionGoal(positionReference);
  }

  public boolean atVoltageGoal() {
    return arm.atVoltageGoal();
  }

  public Current getTorqueCurrent() {
    return arm.getTorqueCurrent();
  }

  public Command waitUntilLinkageAtGoal() {
    return arm.waitUntilAtPositionGoal();
  }

  public void setGains(Gains<?, AngleUnit, AngularVelocityUnit> gains) {
    arm.updateGains(SlotConfig.position(gains, GravityType.COSINE), GainSlot.ZERO);
  }

  public void setProfile(AngularPositionConstraints constraints) {
    arm.updateConstraints(constraints);
  }

  /**
   * Gets the poses of each linkage in 3D space.
   *
   * @return List of LinkageStates representing the 3d poses and 2d rotations of each link.
   */
  public List<LinkageState> getLinkagePoses() {
    double crankLength = constants.linkLengths.AB();
    double couplerLength = constants.linkLengths.BC();
    double followerLength = constants.linkLengths.CD();
    double groundLength = constants.linkLengths.DA();

    double theta1 = constants.intakeAngleOffset.getRadians();
    double theta2 = -(getPosition().in(Radians) - constants.zeroOffset.getRadians()) - theta1;

    double k1 = groundLength / crankLength;
    double k4 = groundLength / couplerLength;
    double k5 =
        (-Math.pow(crankLength, 2)
                - Math.pow(couplerLength, 2)
                + Math.pow(followerLength, 2)
                - Math.pow(groundLength, 2))
            / (2 * crankLength * couplerLength);

    double D = Math.cos(theta2) - k1 + k4 * Math.cos(theta2) + k5;
    double E = -2 * Math.sin(theta2);
    double F = k1 + (k4 - 1) * Math.cos(theta2) + k5;

    double theta3_num = -E - Math.sqrt(Math.pow(E, 2) - (4 * D * F));
    double theta3_den = 2 * D;
    double theta3 = 2 * Math.atan2(theta3_num, theta3_den);

    Translation3d point1 = new Translation3d(0, 0, 0);

    double x2 = crankLength * Math.cos(theta2 + theta1);
    double z2 = crankLength * Math.sin(theta2 + theta1);
    Translation3d point2 = new Translation3d(x2, 0, z2);

    double x3 = x2 + couplerLength * Math.cos(theta3 + theta1);
    double z3 = z2 + couplerLength * Math.sin(theta3 + theta1);
    Translation3d point3 = new Translation3d(x3, 0, z3);

    double x4 = groundLength * Math.cos(theta1);
    double z4 = groundLength * Math.sin(theta1);
    Translation3d point4 = new Translation3d(x4, 0, z4);

    double theta5 = Math.atan2(z4 - z3, x4 - x3);

    Pose3d crankPose = new Pose3d(point1, new Rotation3d(0, -(theta2 + theta1), 0));
    Pose3d couplerPose = new Pose3d(point2, new Rotation3d(0, -(theta3 + theta1), 0));
    Pose3d followerPose = new Pose3d(point3, new Rotation3d(0, -theta5, 0));
    Pose3d groundPose = new Pose3d(point4, new Rotation3d(0, -(Math.PI + theta1), 0));

    Rotation2d crankAngle = Rotation2d.fromRadians((theta2 + theta1));
    Rotation2d couplerAngle = Rotation2d.fromRadians((theta3 + theta1));
    Rotation2d followerAngle = Rotation2d.fromRadians(theta5);
    Rotation2d groundAngle = Rotation2d.fromRadians((Math.PI + theta1));

    return List.of(
        new LinkageState(crankPose, crankAngle),
        new LinkageState(couplerPose, couplerAngle),
        new LinkageState(followerPose, followerAngle),
        new LinkageState(groundPose, groundAngle));
  }

  /** Characterizes the crank in its config's unit and prints its plant and gains. */
  public Command characterize() {
    return arm.characterize();
  }
}
