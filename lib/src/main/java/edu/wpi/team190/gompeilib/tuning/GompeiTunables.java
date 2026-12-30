package edu.wpi.team190.gompeilib.tuning;

import edu.wpi.team190.gompeilib.GompeiLib;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.TunableTable;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

/**
 * Helpers for creating WPILib tunables with GompeiLib conventions.
 *
 * <p>Tunables are always published so their values are visible, but are only editable from a
 * dashboard when {@link GompeiLib#isTuning()} is true.
 *
 * <p>A measure is published as a number in the unit it was declared in, with that unit in the
 * topic's name: {@code kP (V per R)}. See {@link #topicName}. The unit is only a label for whoever
 * is tuning. The code fixes it where the measure is declared, and edits are always read in it. It
 * is also set as the topic's {@value #UNIT_PROPERTY} property, WPILib's convention.
 */
public final class GompeiTunables {
  /** The topic property that holds a measure's unit symbol. */
  public static final String UNIT_PROPERTY = "unit";

  private GompeiTunables() {}

  /**
   * Creates the standard config for a GompeiLib tunable.
   *
   * @param onTune callback run when the value is edited remotely, or null for none
   * @return tunable config
   */
  public static TunableConfig config(Runnable onTune) {
    TunableConfig config =
        TunableConfig.of(GompeiLib.isTuning() ? TunableOption.MUTABLE : TunableOption.IMMUTABLE);
    return onTune == null ? config : config.withOnTune(onTune);
  }

  /**
   * Gets the table to publish a group of tunables under.
   *
   * @param prefix table path, or null to leave the tunables unpublished
   * @return table, or null if unpublished
   */
  public static TunableTable table(String prefix) {
    return prefix == null ? null : Tunables.getTable(prefix);
  }

  /**
   * Creates and publishes a tunable value. A measure is published through {@link #measure}, in the
   * unit it was declared in, and keeps its static type, so passing a {@code Distance} returns a
   * {@code Tunable<Distance>}.
   *
   * @param table table to publish in, or null to leave unpublished
   * @param name name within the table
   * @param initial initial value
   * @param onTune callback run when the value is edited remotely, or null for none
   * @return tunable
   */
  @SuppressWarnings("unchecked")
  public static <T> Tunable<T> value(TunableTable table, String name, T initial, Runnable onTune) {
    if (initial instanceof Measure<?> measure) {
      return (Tunable<T>) measure(table, name, measure, onTune);
    }
    Tunable<T> tunable = Tunable.createConfig(initial, config(onTune));
    if (table != null) {
      table.publish(name, tunable);
    }
    return tunable;
  }

  /**
   * Creates and publishes a standalone tunable value that is read directly rather than listened to.
   *
   * @param path full path under {@code /Tunables}
   * @param initial initial value
   * @return tunable
   */
  public static <T> Tunable<T> value(String path, T initial) {
    return value(Tunables.getTable(), path, initial, null);
  }

  /**
   * Creates and publishes a tunable measure in the unit it was declared in, with that unit in its
   * topic's name.
   *
   * @param table table to publish in, or null to leave unpublished
   * @param name name within the table, without the unit
   * @param initial initial value, in the unit it is published and edited in
   * @param onTune callback run when the value is edited remotely, or null for none
   * @return tunable
   */
  public static <M extends Measure<?>> TunableMeasure<M> measure(
      TunableTable table, String name, M initial, Runnable onTune) {
    Unit unit = initial.unit();
    TunableMeasure<M> tunable =
        new TunableMeasure<>(initial, config(onTune).withProperty(UNIT_PROPERTY, json(unit)));
    if (table != null) {
      table.publish(topicName(name, unit), tunable);
    }
    return tunable;
  }

  /**
   * Creates and publishes a tunable double.
   *
   * @param table table to publish in, or null to leave unpublished
   * @param name name within the table
   * @param initial initial value
   * @param onTune callback run when the value is edited remotely, or null for none
   * @return tunable
   */
  public static TunableDouble number(
      TunableTable table, String name, double initial, Runnable onTune) {
    TunableDouble tunable = TunableDouble.createConfig(initial, config(onTune));
    if (table != null) {
      table.publish(name, tunable);
    }
    return tunable;
  }

  /**
   * Returns the topic name a measure is published under: its name, then its unit's symbol in
   * parentheses. Slashes in the symbol are written "per", since a slash in a topic name would split
   * it into folders.
   *
   * @param name the measure's name
   * @param unit the unit it is published in
   * @return the topic name, such as {@code kV (V per R per s)}
   */
  public static String topicName(String name, Unit unit) {
    return name + " (" + unit.symbol().replace("/", " per ") + ")";
  }

  /** Encodes a unit's symbol as the JSON string a topic property holds. */
  private static String json(Unit unit) {
    return '"' + unit.symbol().replace("\\", "\\\\").replace("\"", "\\\"") + '"';
  }
}
