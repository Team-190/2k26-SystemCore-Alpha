package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/** Status of a single decoded frame. */
public enum FrameDecodeStatus {
  NO_DATA,
  ERROR,
  OK,
  STALE
}
