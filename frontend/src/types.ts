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
  /** BLE connection status per IMU device. */
  imu_status?: Record<string, boolean>;
  /** Whether T-pose calibration has been captured. */
  calibrated?: boolean;
  /** Calibration progress 0→1 during averaging window. */
  calibration_progress?: number;
  /** Per-IMU Euler angles (roll, pitch, yaw) in degrees. */
  euler_angles?: Record<string, { roll: number; pitch: number; yaw: number }>;
  /** Current tracking mode: 'arm' or 'leg'. */
  tracking_mode?: 'arm' | 'leg';
  /** Per-IMU human-readable labels for the current mode. */
  imu_labels?: Record<string, string>;
  /** Per-IMU raw quaternions [w, x, y, z] from the Madgwick filter. */
  imu_quaternions?: Record<string, [number, number, number, number]>;
  /** Per-IMU world-space positions (placed at the corresponding FK joint). */
  imu_positions?: Record<string, Vec3>;
}

export interface RecordedFrame {
  frame: SkeletonFrame;
  /** performance.now() timestamp at the time of capture */
  t: number;
}

export type Recording = RecordedFrame[];
