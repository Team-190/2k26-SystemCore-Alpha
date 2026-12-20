package edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs;

import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Watts;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Power;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Time;

/**
 * Everything the computer that processes camera frames reports: a Limelight, or a coprocessor
 * serving one or more USB cameras. Fields a device doesn't report stay at their defaults.
 */
@AutoLog
public class CoprocessorTelemetry {
  /** Whether the coprocessor is connected and communicating */
  public boolean connected = false;

  /** Whether the coprocessor is connected to the NetworkTables server */
  public boolean networkTablesConnected = false;

  /** The coprocessor's name, such as its hostname */
  public String name = "";

  /** The cameras the coprocessor reports running */
  public String[] cameraNames = new String[] {};

  /** The coprocessor's IP address */
  public String ipAddress = "";

  /** Version of the vision software running on the coprocessor */
  public String softwareVersion = "";

  /** Version of the protocol the coprocessor talks to the robot with */
  public int protocolVersion = 0;

  /** CPU temperature */
  public Temperature cpuTemperature = Celsius.of(0.0);

  /** CPU utilization, from 0 to 100 percent */
  public double cpuUtilizationPercent = 0.0;

  /** CPU throttle state as the coprocessor describes it, or empty if not reported */
  public String cpuThrottleState = "";

  /** Total memory in MB */
  public double memoryTotalMB = 0.0;

  /** Used memory in MB */
  public double memoryUsedMB = 0.0;

  /** Memory utilization, from 0 to 100 percent */
  public double memoryUtilizationPercent = 0.0;

  /** Total GPU memory in MB */
  public double gpuMemoryTotalMB = 0.0;

  /** Used GPU memory in MB */
  public double gpuMemoryUsedMB = 0.0;

  /** Free disk space in MB */
  public long diskFreeMB = 0;

  /** Total disk space in MB */
  public long diskTotalMB = 0;

  /** Disk utilization, from 0 to 100 percent */
  public double diskUtilizationPercent = 0.0;

  /** Network send rate in bits per second */
  public double networkSentBitsPerSecond = 0.0;

  /** Network receive rate in bits per second */
  public double networkReceivedBitsPerSecond = 0.0;

  /** Time since the coprocessor booted */
  public Time upTime = Seconds.of(0.0);

  /** Whether an AI accelerator is present */
  public boolean acceleratorPresent = false;

  /** AI accelerator type */
  public String acceleratorType = "";

  /** AI accelerator utilization per core, each from 0 to 100 percent */
  public double[] acceleratorUtilizationPercent = new double[] {};

  /** AI accelerator power draw */
  public Power acceleratorPower = Watts.of(0.0);

  /** AI accelerator temperature */
  public Temperature acceleratorTemperature = Celsius.of(0.0);

  /** Whether the AI accelerator is throttling */
  public boolean acceleratorThrottling = false;

  /** The latest error the coprocessor reported, or empty if none */
  public String error = "";
}
