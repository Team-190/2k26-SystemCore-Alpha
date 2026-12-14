package edu.wpi.team190.gompeilib.io.motor.config;

import edu.wpi.team190.gompeilib.io.base.Signal;
import edu.wpi.team190.gompeilib.io.base.SignalRates;
import edu.wpi.team190.gompeilib.io.motor.inputs.MotorTelemetry;

/**
 * The status signals {@link MotorTelemetry} is filled from, each in one {@link MotorSignalGroup}.
 */
public enum MotorSignal implements Signal<MotorSignalGroup> {
  /** {@link MotorTelemetry.MotorFeedback#position}. */
  POSITION(MotorSignalGroup.FEEDBACK),

  /** {@link MotorTelemetry.MotorFeedback#velocity}. */
  VELOCITY(MotorSignalGroup.FEEDBACK),

  /** {@link MotorTelemetry.MotorFeedback#acceleration}. */
  ACCELERATION(MotorSignalGroup.FEEDBACK),

  /** {@link MotorTelemetry.MotorFeedback#rotorPosition}. */
  ROTOR_POSITION(MotorSignalGroup.FEEDBACK),

  /** {@link MotorTelemetry.MotorFeedback#rotorVelocity}. */
  ROTOR_VELOCITY(MotorSignalGroup.FEEDBACK),

  /** {@link MotorTelemetry.MotorOutput#appliedVoltage}. */
  APPLIED_VOLTAGE(MotorSignalGroup.OUTPUT),

  /** {@link MotorTelemetry.MotorOutput#dutyCycle}. */
  DUTY_CYCLE(MotorSignalGroup.OUTPUT),

  /** {@link MotorTelemetry.MotorOutput#torqueCurrent}. */
  TORQUE_CURRENT(MotorSignalGroup.OUTPUT),

  /** {@link MotorTelemetry.MotorOutput#supplyVoltage}. */
  SUPPLY_VOLTAGE(MotorSignalGroup.OUTPUT),

  /** {@link MotorTelemetry.MotorCurrent#supplyCurrent}. */
  SUPPLY_CURRENT(MotorSignalGroup.CURRENT),

  /** {@link MotorTelemetry.MotorCurrent#outputCurrent}. */
  OUTPUT_CURRENT(MotorSignalGroup.CURRENT),

  /** {@link MotorTelemetry.MotorLimits#forwardLimitSwitchAsserted}. */
  FORWARD_LIMIT_SWITCH_ASSERTED(MotorSignalGroup.LIMITS),

  /** {@link MotorTelemetry.MotorLimits#reverseLimitSwitchAsserted}. */
  REVERSE_LIMIT_SWITCH_ASSERTED(MotorSignalGroup.LIMITS),

  /** {@link MotorTelemetry.MotorControlState#controlMode}. */
  CONTROL_MODE(MotorSignalGroup.CONTROL_STATE),

  /** {@link MotorTelemetry.MotorControlState#gainSlot}. */
  GAIN_SLOT(MotorSignalGroup.CONTROL_STATE),

  /** {@link MotorTelemetry.MotorControlState#motorOutputStatus}. */
  MOTOR_OUTPUT_STATUS(MotorSignalGroup.CONTROL_STATE),

  /** {@link MotorTelemetry.MotorControlState#bridgeOutput}. */
  BRIDGE_OUTPUT(MotorSignalGroup.CONTROL_STATE),

  /** {@link MotorTelemetry.MotorControlState#robotEnabled}. */
  ROBOT_ENABLED(MotorSignalGroup.CONTROL_STATE),

  /** {@link MotorTelemetry.MotorControlState#deviceEnabled}. */
  DEVICE_ENABLED(MotorSignalGroup.CONTROL_STATE),

  /**
   * {@link MotorTelemetry.MotorClosedLoop#closedLoopPositionReference} or {@link
   * MotorTelemetry.MotorClosedLoop#closedLoopVelocityReference}.
   */
  CLOSED_LOOP_REFERENCE(MotorSignalGroup.CLOSED_LOOP),

  /**
   * {@link MotorTelemetry.MotorClosedLoop#closedLoopPositionReferenceSlope} or {@link
   * MotorTelemetry.MotorClosedLoop#closedLoopVelocityReferenceSlope}.
   */
  CLOSED_LOOP_REFERENCE_SLOPE(MotorSignalGroup.CLOSED_LOOP),

  /**
   * {@link MotorTelemetry.MotorClosedLoop#closedLoopPositionError} or {@link
   * MotorTelemetry.MotorClosedLoop#closedLoopVelocityError}.
   */
  CLOSED_LOOP_ERROR(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorClosedLoop#closedLoopProportionalOutput}. */
  CLOSED_LOOP_PROPORTIONAL_OUTPUT(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorClosedLoop#closedLoopIntegratedOutput}. */
  CLOSED_LOOP_INTEGRATED_OUTPUT(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorClosedLoop#closedLoopDerivativeOutput}. */
  CLOSED_LOOP_DERIVATIVE_OUTPUT(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorClosedLoop#closedLoopFeedforward}. */
  CLOSED_LOOP_FEEDFORWARD(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorClosedLoop#closedLoopOutput}. */
  CLOSED_LOOP_OUTPUT(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorClosedLoop#profileAtTarget}. */
  PROFILE_AT_TARGET(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorClosedLoop#profileRunning}. */
  PROFILE_RUNNING(MotorSignalGroup.CLOSED_LOOP),

  /** {@link MotorTelemetry.MotorThermal#deviceTemperature}. */
  DEVICE_TEMPERATURE(MotorSignalGroup.THERMAL),

  /** {@link MotorTelemetry.MotorThermal#processorTemperature}. */
  PROCESSOR_TEMPERATURE(MotorSignalGroup.THERMAL),

  /** {@link MotorTelemetry.MotorThermal#ancillaryDeviceTemperature}. */
  ANCILLARY_DEVICE_TEMPERATURE(MotorSignalGroup.THERMAL),

  /** {@link MotorTelemetry.MotorIdentity#firmwareVersion}. */
  FIRMWARE_VERSION(MotorSignalGroup.IDENTITY),

  /** {@link MotorTelemetry.MotorIdentity#isProLicensed}. */
  IS_PRO_LICENSED(MotorSignalGroup.IDENTITY),

  /** {@link MotorTelemetry.MotorIdentity#connectedMotor}. */
  CONNECTED_MOTOR(MotorSignalGroup.IDENTITY),

  /** {@link MotorTelemetry.MotorIdentity#rotorPolarity}. */
  ROTOR_POLARITY(MotorSignalGroup.IDENTITY),

  /** {@link MotorTelemetry.MotorIdentity#motorKT}. */
  MOTOR_KT(MotorSignalGroup.IDENTITY),

  /** {@link MotorTelemetry.MotorIdentity#motorKV}. */
  MOTOR_KV(MotorSignalGroup.IDENTITY),

  /** {@link MotorTelemetry.MotorIdentity#motorStallCurrent}. */
  MOTOR_STALL_CURRENT(MotorSignalGroup.IDENTITY),

  /** {@link MotorTelemetry.MotorFaults#faults}. */
  FAULTS(MotorSignalGroup.FAULTS),

  /** {@link MotorTelemetry.MotorFaults#stickyFaults}. */
  STICKY_FAULTS(MotorSignalGroup.FAULTS),

  /** {@link MotorTelemetry.MotorDifferential#differentialControlMode}. */
  DIFFERENTIAL_CONTROL_MODE(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialAveragePosition}. */
  DIFFERENTIAL_AVERAGE_POSITION(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialAverageVelocity}. */
  DIFFERENTIAL_AVERAGE_VELOCITY(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialDifferencePosition}. */
  DIFFERENTIAL_DIFFERENCE_POSITION(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialDifferenceVelocity}. */
  DIFFERENTIAL_DIFFERENCE_VELOCITY(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialGainSlot}. */
  DIFFERENTIAL_GAIN_SLOT(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialOutput}. */
  DIFFERENTIAL_OUTPUT(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialClosedLoopProportionalOutput}. */
  DIFFERENTIAL_CLOSED_LOOP_PROPORTIONAL_OUTPUT(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialClosedLoopIntegratedOutput}. */
  DIFFERENTIAL_CLOSED_LOOP_INTEGRATED_OUTPUT(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialClosedLoopDerivativeOutput}. */
  DIFFERENTIAL_CLOSED_LOOP_DERIVATIVE_OUTPUT(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialClosedLoopFeedforward}. */
  DIFFERENTIAL_CLOSED_LOOP_FEEDFORWARD(MotorSignalGroup.DIFFERENTIAL),

  /** {@link MotorTelemetry.MotorDifferential#differentialClosedLoopOutput}. */
  DIFFERENTIAL_CLOSED_LOOP_OUTPUT(MotorSignalGroup.DIFFERENTIAL),

  /**
   * {@link MotorTelemetry.MotorDifferential#differentialClosedLoopPositionReference} or {@link
   * MotorTelemetry.MotorDifferential#differentialClosedLoopVelocityReference}.
   */
  DIFFERENTIAL_CLOSED_LOOP_REFERENCE(MotorSignalGroup.DIFFERENTIAL),

  /**
   * {@link MotorTelemetry.MotorDifferential#differentialClosedLoopPositionReferenceSlope} or {@link
   * MotorTelemetry.MotorDifferential#differentialClosedLoopVelocityReferenceSlope}.
   */
  DIFFERENTIAL_CLOSED_LOOP_REFERENCE_SLOPE(MotorSignalGroup.DIFFERENTIAL),

  /**
   * {@link MotorTelemetry.MotorDifferential#differentialClosedLoopPositionError} or {@link
   * MotorTelemetry.MotorDifferential#differentialClosedLoopVelocityError}.
   */
  DIFFERENTIAL_CLOSED_LOOP_ERROR(MotorSignalGroup.DIFFERENTIAL);

  /** Every group at its default rate, with no signal overrides. */
  public static final SignalRates<MotorSignal, MotorSignalGroup> DEFAULT_RATES =
      SignalRates.defaults(MotorSignal.class, MotorSignalGroup.class);

  private final MotorSignalGroup group;

  MotorSignal(MotorSignalGroup group) {
    this.group = group;
  }

  @Override
  public MotorSignalGroup group() {
    return group;
  }
}
