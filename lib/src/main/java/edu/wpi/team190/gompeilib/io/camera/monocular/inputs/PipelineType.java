package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/** What a camera pipeline looks for, which decides the observations its frames carry. */
public enum PipelineType {
  /** The device reported no type, or one this library does not know */
  UNKNOWN,

  /** AprilTag or ArUco fiducials: fiducial and pose observations */
  FIDUCIAL,

  /** A neural network object detector: detection observations */
  OBJECT_DETECTION,

  /** A neural network image classifier */
  CLASSIFIER,

  /** Neural network object counting */
  COUNTER,

  /** Optical character recognition */
  OCR,

  /** Color thresholding */
  COLOR,

  /** Retroreflective targets */
  RETROREFLECTIVE,

  /** Barcodes and QR codes */
  BARCODE,

  /** A user script, such as a Limelight Python pipeline */
  SCRIPT,

  /** Video for the driver, without processing */
  DRIVER
}
