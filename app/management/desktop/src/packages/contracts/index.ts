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
export type OperatorReply = OperatorState | CanBusState | { accepted: boolean; selected?: string };
export type OperatorAction = "state" | "can_list" | "can_select" | "connect" | "enable" | "disable" | "hold" | "return_zero" | "snapshot" | "rviz_mode" | "tag" | "approach" | "arm102" | "zero" | "undo" | "target" | "speed" | "open_rviz" | "detach";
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
}
