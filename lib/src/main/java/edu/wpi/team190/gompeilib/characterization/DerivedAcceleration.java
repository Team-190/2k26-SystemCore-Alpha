package edu.wpi.team190.gompeilib.characterization;

import edu.wpi.team190.gompeilib.characterization.FeedforwardFit.Sample;
import java.util.ArrayList;
import java.util.List;

/**
 * TEMPORARY WORKAROUND: replaces the motors' reported acceleration with one derived from their
 * velocity, before a characterization is fitted.
 *
 * <p><b>Why.</b> On Phoenix 6 26.70.0-alpha-2 with 26.70 TalonFX firmware, {@code
 * TalonFX.getAcceleration()} reads about 7 times lower than the slope of {@code getVelocity()}, on
 * every motor checked (robot log of 2026-12-29; the drive motors read 0.14 to 0.15 of the true
 * value). Both signals take the same path through GompeiLib, WPILib and Phoenix's Java API, so the
 * error comes from below them. The signal is also noisy. Fitting it gives a wrong {@code kA}.
 *
 * <p><b>How.</b> Each leg is cut into windows of 1/{@value #WINDOWS_PER_LEG} of its length. Each
 * window becomes one sample: its effort, position and velocity are averages over the window, and
 * its acceleration is the change in velocity across it divided by its duration. The feedforward
 * model is linear, so it holds for the averages too, and a long window doesn't bias the fit. The
 * motors' own acceleration is still sampled and logged, just not fitted.
 *
 * <p><b>When to remove it.</b> After a Phoenix or firmware update, accelerate a drive motor hard
 * and plot its Velocity and Acceleration in Tuner X. If Acceleration matches the slope of Velocity,
 * the scale is fixed. Then run a characterization both ways and check that {@code kA} agrees, since
 * the noise alone can still spoil it.
 *
 * <p><b>How to remove it.</b> In {@link CharacterizationRoutine#fit}, pass {@code
 * samples.get(target)} straight to {@link FeedforwardFit#fit}. Then delete this class, its test,
 * and the routine's {@code sampleTimes} and {@code legCount}.
 */
final class DerivedAcceleration {
  /** How many windows a leg is cut into, unless that makes them shorter than the minimum. */
  static final int WINDOWS_PER_LEG = 20;

  /** The shortest window, in seconds: shorter ones let velocity noise into the acceleration. */
  static final double MIN_WINDOW = 0.05;

  /** Allows for rounding when timestamps land exactly on a window's edge. */
  private static final double TIME_EPSILON = 1e-6;

  private DerivedAcceleration() {}

  /**
   * When a sample was taken.
   *
   * @param leg which leg it belongs to; samples from different legs never share a window
   * @param seconds the time, in seconds from any fixed point within the leg
   */
  record SampleTime(int leg, double seconds) {}

  /**
   * Averages samples over windows, deriving each window's acceleration from its velocity. A window
   * in which the mechanism stops or reverses is dropped, since friction's direction changes inside
   * it.
   *
   * @param samples the samples, in the order they were taken
   * @param times when each sample was taken
   * @return one sample per window
   */
  static List<Sample> derive(List<Sample> samples, List<SampleTime> times) {
    if (samples.size() != times.size()) {
      throw new IllegalArgumentException(
          "Got " + samples.size() + " samples but " + times.size() + " times");
    }
    List<Sample> derived = new ArrayList<>();
    int start = 0;
    while (start < samples.size()) {
      int last = start;
      while (last + 1 < samples.size() && times.get(last + 1).leg() == times.get(start).leg()) {
        last++;
      }
      deriveLeg(samples, times, start, last, derived);
      start = last + 1;
    }
    return derived;
  }

  private static void deriveLeg(
      List<Sample> samples, List<SampleTime> times, int first, int last, List<Sample> derived) {
    double duration = times.get(last).seconds() - times.get(first).seconds();
    double window = Math.max(MIN_WINDOW, duration / WINDOWS_PER_LEG);
    int start = first;
    for (int end = first + 1; end <= last; end++) {
      if (times.get(end).seconds() - times.get(start).seconds() >= window - TIME_EPSILON) {
        if (movesOneWay(samples.subList(start, end + 1))) {
          derived.add(average(samples, times, start, end));
        }
        start = end;
      }
    }
  }

  private static boolean movesOneWay(List<Sample> window) {
    double direction = Math.signum(window.get(0).velocity());
    return window.stream()
        .allMatch(sample -> sample.velocity() * direction >= FeedforwardFit.MIN_VELOCITY);
  }

  /** Averages by the trapezoid rule, since the loop's period varies. */
  private static Sample average(List<Sample> samples, List<SampleTime> times, int start, int end) {
    double effort = 0.0;
    double position = 0.0;
    double velocity = 0.0;
    double backEmf = 0.0;
    for (int i = start; i < end; i++) {
      Sample a = samples.get(i);
      Sample b = samples.get(i + 1);
      double half = (times.get(i + 1).seconds() - times.get(i).seconds()) / 2;
      effort += half * (a.effort() + b.effort());
      position += half * (a.position() + b.position());
      velocity += half * (a.velocity() + b.velocity());
      backEmf += half * (a.backEmf() + b.backEmf());
    }
    double duration = times.get(end).seconds() - times.get(start).seconds();
    double velocityChange = samples.get(end).velocity() - samples.get(start).velocity();
    return new Sample(
        effort / duration,
        position / duration,
        velocity / duration,
        velocityChange / duration,
        backEmf / duration);
  }
}
