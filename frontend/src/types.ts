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

/** Matches the Python FormReport.to_dict() wire format exactly (snake_case). */
export interface FormReport {
  score: number;
  errors: string[];
  rep_count: number;
  phase: 'standing' | 'descending' | 'bottom' | 'ascending' | null;
  metrics: Record<string, number>;
}

/**
 * Matches the Python PoseFrame.to_dict() wire format exactly (snake_case).
 * Sent by ws_server.py and also produced by the mock feed for parity.
 */
export interface PoseFrame {
  frame_id: number;
  t_ms: number;
  joints: JointMap;
  active_joints: JointName[];
  root: Vec3;
  form: FormReport;
}

/** Sensor angles used by the debug panel. pitch/roll/yaw in degrees. */
export interface SensorAngles {
  pitch: number;
  roll: number;
  yaw: number;
}

/** Message sent from the debug panel to the WS server. */
export interface DebugInputMessage {
  type: 'debug_input';
  sensors: Record<string, SensorAngles>;
}
