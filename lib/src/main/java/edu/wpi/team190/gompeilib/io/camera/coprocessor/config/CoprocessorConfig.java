package edu.wpi.team190.gompeilib.io.camera.coprocessor.config;

import lombok.Builder;
import lombok.NonNull;

/** Everything one vision coprocessor needs. */
@Builder(setterPrefix = "with", toBuilder = true)
public class CoprocessorConfig {
  /** The coprocessor's name: a Limelight's NetworkTables name, such as {@code limelight-front}. */
  @NonNull public final String name;
}
