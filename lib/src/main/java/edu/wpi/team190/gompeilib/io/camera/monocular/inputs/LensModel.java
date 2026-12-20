package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/**
 * A lens distortion model. Every camera states its model explicitly; it is never inferred from the
 * number of coefficients. Each model has its own record, which owns its coefficient layout.
 */
public enum LensModel {
  /** OpenCV pinhole distortion, stored in {@link OpenCVDistortion} */
  OPENCV,

  /** OpenCV fisheye (Kannala–Brandt) distortion, stored in {@link FisheyeDistortion} */
  FISHEYE
}
