package edu.wpi.team190.gompeilib.logging;

/** Adds up values within one robot loop, starting over each loop. */
final class LoopTotal {
  /** Where the total is logged. */
  final String logKey;

  private long loopTimestamp = Long.MIN_VALUE;
  private double total = 0.0;

  /**
   * Creates a total.
   *
   * @param logKey where the total is logged
   */
  LoopTotal(String logKey) {
    this.logKey = logKey;
  }

  /**
   * Adds a value to the loop's total.
   *
   * @param loopTimestamp the loop's timestamp, which is the same for every call within a loop
   * @param value the value
   * @return the loop's total so far
   */
  synchronized double add(long loopTimestamp, double value) {
    if (loopTimestamp != this.loopTimestamp) {
      this.loopTimestamp = loopTimestamp;
      total = 0.0;
    }
    total += value;
    return total;
  }
}
