export type Vec3 = [number, number, number];

export type JointName =
  | 'hip'
  | 'chest'
  | 'neck'
  | 'head'
  | 'leftShoulder'
  | 'leftElbow'
  | 'leftWrist'
  | 'rightShoulder'
  | 'rightElbow'
  | 'rightWrist'
  | 'leftHip'
  | 'leftKnee'
  | 'leftAnkle'
  | 'rightHip'
  | 'rightKnee'
  | 'rightAnkle';

export type JointMap = Partial<Record<JointName, Vec3>>;

export interface SkeletonFrame {
  /** Sensor-driven joint positions in world space. Missing joints fall back to the default rest pose. */
  joints: JointMap;
  /** Which joints have live sensor data this frame. Everything else is rigidly inferred from the rest pose. */
  activeJoints: JointName[];
  form: {
    score: number;
    errors: string[];
    rep_count: number;
  };
}

export interface RecordedFrame {
  frame: SkeletonFrame;
  /** performance.now() timestamp at the time of capture */
  t: number;
}

export type Recording = RecordedFrame[];
