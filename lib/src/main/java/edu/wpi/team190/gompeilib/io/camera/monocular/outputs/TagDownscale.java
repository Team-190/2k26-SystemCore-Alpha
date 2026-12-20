package edu.wpi.team190.gompeilib.io.camera.monocular.outputs;

/** How much a camera downscales the image before fiducial detection, trading range for rate. */
public enum TagDownscale {
  /** The active pipeline decides */
  PIPELINE_CONTROL,

  /** Full resolution */
  X1,

  /** 1.5x smaller */
  X1_5,

  /** 2x smaller */
  X2,

  /** 3x smaller */
  X3,

  /** 4x smaller */
  X4
}
