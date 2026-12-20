package edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;

/** Builds the {@link CoprocessorIO} for one coprocessor from its config. */
@FunctionalInterface
public interface CoprocessorIOFactory {
  /**
   * Builds a coprocessor.
   *
   * @param config the coprocessor's config
   * @return the coprocessor
   */
  CoprocessorIO create(CoprocessorConfig config);
}
