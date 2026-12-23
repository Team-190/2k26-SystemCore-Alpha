package edu.wpi.team190.gompeilib.control;

import edu.wpi.team190.gompeilib.logging.Trace;
import lombok.Getter;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

/**
 * A goal with an adjustable offset, optionally kept between two limits.
 *
 * <p>The offset changes the goal's magnitude: a positive offset moves it away from zero and a
 * negative one moves it toward zero, but never past it. The offset is kept when the setpoint
 * changes, even to one that has no room for all of it.
 *
 * @param <U> the goal's unit
 */
public class Setpoint<U extends Unit> {
  /** The setpoint as it was given, before the offset and limits. */
  @Getter private Measure<U> setpoint;

  /** The goal to use: the setpoint plus as much of the offset as fits, within the limits. */
  @Getter private Measure<U> newSetpoint;

  /** The offset. Less of it may be in use if the current setpoint is close to a limit or zero. */
  @Getter private Measure<U> offset;

  private final Measure<U> step;
  // Null when there are no limits
  private final Measure<U> min;
  private final Measure<U> max;

  /**
   * Creates a setpoint with limits.
   *
   * @param setpoint the goal before any offset
   * @param step how far one increment or decrement moves the offset
   * @param min the lowest goal
   * @param max the highest goal
   */
  public Setpoint(Measure<U> setpoint, Measure<U> step, Measure<U> min, Measure<U> max) {
    this.setpoint = setpoint;
    this.offset = setpoint.times(0);
    this.step = step;
    this.min = min;
    this.max = max;
    this.newSetpoint = calculateSetpoint();
  }

  /**
   * Creates a setpoint without limits.
   *
   * @param setpoint the goal before any offset
   * @param step how far one increment or decrement moves the offset
   */
  public Setpoint(Measure<U> setpoint, Measure<U> step) {
    this(setpoint, step, null, null);
  }

  /**
   * Creates a separate setpoint with this one's step and limits, at a goal and with no offset.
   * Changing either one leaves the other alone.
   *
   * @param setpoint the new setpoint's goal before any offset
   * @return the new setpoint
   */
  public Setpoint<U> copyAt(Measure<U> setpoint) {
    return new Setpoint<>(setpoint, step, min, max);
  }

  /**
   * Changes the setpoint and keeps the offset.
   *
   * @param setpoint the goal before any offset
   */
  public void setSetpoint(Measure<U> setpoint) {
    this.setpoint = setpoint;
    newSetpoint = calculateSetpoint();
  }

  @Trace
  private Measure<U> calculateSetpoint() {
    Measure<U> base = limit(setpoint);
    if (base.baseUnitMagnitude() == 0) {
      return base;
    }
    Measure<U> usable = limitOffset(offset);
    return limit(base.baseUnitMagnitude() < 0 ? base.minus(usable) : base.plus(usable));
  }

  private Measure<U> limit(Measure<U> goal) {
    return clamp(goal, min, max);
  }

  /** Limits an offset to what the current setpoint has room for. */
  private Measure<U> limitOffset(Measure<U> offset) {
    Measure<U> base = limit(setpoint);
    boolean negative = base.baseUnitMagnitude() < 0;
    Measure<U> lowest = null;
    Measure<U> highest = null;
    if (min != null) {
      // A negative goal's offset moves it the other way, so its limits swap
      lowest = negative ? base.minus(max) : min.minus(base);
      highest = negative ? base.minus(min) : max.minus(base);
    }
    if (base.baseUnitMagnitude() != 0) {
      // Stop at zero instead of flipping the goal's sign
      Measure<U> toZero = negative ? base : base.unaryMinus();
      lowest = lowest == null || lowest.lt(toZero) ? toZero : lowest;
    }
    return clamp(offset, lowest, highest);
  }

  private static <U extends Unit> Measure<U> clamp(
      Measure<U> value, Measure<U> lowest, Measure<U> highest) {
    if (lowest != null && value.lt(lowest)) {
      return lowest;
    }
    if (highest != null && value.gt(highest)) {
      return highest;
    }
    return value;
  }

  /** Moves the goal away from zero by one step. */
  public void increment() {
    increment(step);
  }

  /** Moves the goal toward zero by one step. */
  public void decrement() {
    decrement(step);
  }

  /**
   * Moves the goal away from zero, as far as its limit.
   *
   * @param step how far to move it
   */
  public void increment(Measure<U> step) {
    // Start from the offset in use, so a press always counts
    offset = limitOffset(limitOffset(offset).plus(step));
    newSetpoint = calculateSetpoint();
  }

  /**
   * Moves the goal toward zero, as far as zero or its limit.
   *
   * @param step how far to move it
   */
  public void decrement(Measure<U> step) {
    offset = limitOffset(limitOffset(offset).minus(step));
    newSetpoint = calculateSetpoint();
  }

  /** Clears the offset. */
  public void reset() {
    offset = offset.times(0);
    newSetpoint = calculateSetpoint();
  }

  /**
   * Returns whether a measure equals the setpoint, before the offset and limits.
   *
   * @param measure the measure to compare
   * @return true if they're equal
   */
  public boolean matches(Measure<U> measure) {
    return measure.isEquivalent(setpoint);
  }
}
