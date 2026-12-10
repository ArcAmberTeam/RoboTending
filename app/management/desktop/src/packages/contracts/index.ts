export type Action = "start" | "restart" | "stop";
export type ComponentId = "status" | "ros" | "system";

export interface ComponentStatus {
  id: ComponentId;
  available: boolean;
  output: string;
}

export interface StationStatus {
  components: ComponentStatus[];
  busy: boolean;
  checkedAt: string;
}

export interface ActionResult {
  ok: boolean;
  output: string;
}

export interface ManagerAPI {
  status(): Promise<StationStatus>;
  execute(action: Action): Promise<ActionResult>;
  operator(request: OperatorRequest): Promise<OperatorReply>;
}

export interface CanInterface {
  id: string;
  name: string;
  transport: "socketcan" | "dm-serial";
  endpoint: string;
  state: string;
  available: boolean;
  reason: string;
}
export interface CanBusState {
  interfaces: CanInterface[];
  selected: string;
  canSelect: boolean;
  message: string;
}
export interface CameraResolution { id: string; width: number; height: number; inference_size: number }
export interface CameraFrame { image: string | null; frameId: string }
export interface CameraResolutionState { resolutions: CameraResolution[]; selected: string; resolution: string; canSelect: boolean; message: string }
export interface CameraState extends CameraResolutionState {
  cameras: { id: string; name: string; endpoint: string; available: boolean; reason: string }[];
  selected: string;
  canSelect: boolean;
  streaming: boolean;
  message: string;
}
export interface CameraView {
  frame: "gripper_tcp";
  forwardAxis: "+X";
  source: "measured-focal-estimate" | "manual-display";
  width: number;
  height: number;
  horizontalFovDeg: number;
  verticalFovDeg: number | null;
  leftBearingDeg: number;
  rightBearingDeg: number;
  originXmm?: number;
  originYmm?: number;
}
export type LocationId = "fixture" | "output_tray" | "input_tray";
export interface RadarPoint { x: number; y: number }
export interface TagLocation {
  family: string;
  tagId: number;
  tagSizeMm: number;
  frame: "base_link";
  transform: number[][];
  source: "station-estimate";
  motionReady: false;
  updatedAt: string;
  point?: RadarPoint;
}
export interface SearchLocation {
  source: "manual-search";
  frame: "base_link";
  searchPoint: number[];
  reference: number[][];
  motionReady: false;
  confirmed: true;
  updatedAt: string;
  point: RadarPoint;
}
export interface LocationSaved {
  locations: Partial<Record<LocationId, TagLocation | SearchLocation>>;
  configured: boolean;
}
export interface LocationState extends LocationSaved {
  tags: { id: number; family: string }[];
  camera: string;
  resolution: string;
  tagSizeMm: number;
}
export interface LocationDraft {
  draft: string;
  location: LocationId;
  tagId?: number;
  family?: string;
  point: RadarPoint;
}
export interface VisionState {
  selected: string;
  streaming: boolean;
  view?: CameraView | null;
  family: string;
  tagIds: number[];
  yolo: { model: string; enabled: boolean; ready: boolean; detecting: boolean; error: string };
  objects: { class_id: number; label: string; confidence: number; x: number; y: number; width: number; height: number }[];
}
export interface HandlingSettings { speedDegS: number; minSpeedDegS: number; maxSpeedDegS: number }
export interface HandlingState {
  speedDegS?: number | null;
  active: boolean;
  kind: "pickup_test" | "collect" | "feed" | "";
  stage: string;
  label: string;
  error: string;
  runId: string;
}
export type OperatorReply = HandlingSettings | OperatorState | CanBusState | CameraState | CameraResolutionState | CameraFrame | VisionState | LocationState | LocationSaved | LocationDraft | HandlingState | { accepted: boolean; selected?: string; resolution?: string; view?: CameraView };
export type OperatorAction = "handling_settings" | "handling_settings_save" | "state" | "can_list" | "can_select" | "camera_list" | "camera_select" | "camera_resolutions" | "camera_resolution" | "camera_frame" | "vision_connect" | "vision_state" | "yolo_enable" | "camera_view_set" | "calibration_state" | "calibration_begin" | "calibration_preview" | "calibration_save" | "pickup_test" | "collect" | "feed" | "cycle_stop" | "cycle_state" | "connect" | "enable" | "disable" | "hold" | "return_zero" | "snapshot" | "rviz_mode" | "tag" | "approach" | "arm102" | "zero" | "undo" | "target" | "speed" | "open_rviz" | "detach";
export interface OperatorRequest {
  action: OperatorAction;
  speedDegS?: number;
  size?: number;
  distance?: number;
  speed?: number;
  refine?: boolean;
  family?: string;
  id?: number;
  joint?: string;
  interface?: string;
  camera?: string;
  resolution?: string;
  includeImage?: boolean;
  enabled?: boolean;
  horizontalFovDeg?: number;
  location?: LocationId;
  tagId?: number;
  draft?: string;
  xMm?: number;
  yMm?: number;
}
export interface OperatorState {
  returningZero?: boolean;
  handling?: HandlingState;
  mode: string;
  modeLabel: string;
  phase: string;
  notice: string;
  noticeColor: string;
  busy: boolean;
  allowed: Partial<Record<OperatorAction | "parameters", boolean>>;
  feedback: boolean;
  moveit: boolean;
  image: string | null;
  joints: (number | null)[];
  target: { family: string; id: number };
  detection: { distance: number; roll: number; offsetX: number; offsetY: number } | null;
  settings: { size: number; distance: number; speed: number };
  maxSpeed: number;
  speedSupported: boolean;
  families: Record<string, number>;
  vision?: VisionState;
}
