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
export interface VisionState {
  selected: string;
  streaming: boolean;
  family: string;
  tagIds: number[];
  yolo: { model: string; enabled: boolean; ready: boolean; detecting: boolean; error: string };
  objects: { class_id: number; label: string; confidence: number; x: number; y: number; width: number; height: number }[];
}
export type OperatorReply = OperatorState | CanBusState | CameraState | CameraResolutionState | CameraFrame | VisionState | { accepted: boolean; selected?: string; resolution?: string };
export type OperatorAction = "state" | "can_list" | "can_select" | "camera_list" | "camera_select" | "camera_resolutions" | "camera_resolution" | "camera_frame" | "vision_connect" | "vision_state" | "yolo_enable" | "connect" | "enable" | "disable" | "hold" | "return_zero" | "snapshot" | "rviz_mode" | "tag" | "approach" | "arm102" | "zero" | "undo" | "target" | "speed" | "open_rviz" | "detach";
export interface OperatorRequest {
  action: OperatorAction;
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
}
export interface OperatorState {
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
