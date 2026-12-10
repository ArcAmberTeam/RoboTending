import { useEffect, useRef, useState } from "react";
import type { CameraState, ManagerAPI, VisionState } from "../../contracts";

export function CameraConnection({ api, waiting, locked, vision, onBusy, onError }: {
  api: ManagerAPI;
  waiting: boolean;
  locked: boolean;
  vision?: VisionState;
  onBusy: (busy: boolean) => void;
  onError: (title: string, message: string) => void;
}) {
  const [inventory, setInventory] = useState<CameraState>();
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [revision, setRevision] = useState(0);
  const selecting = useRef(false);
  const generation = useRef(0);
  const startup = useRef<{ api: ManagerAPI; result: ReturnType<ManagerAPI["operator"]> } | undefined>(undefined);
  useEffect(() => {
    if (waiting) return;
    let closed = false;
    let timer: ReturnType<typeof setTimeout>;
    const refresh = async () => {
      const current = generation.current;
      try {
        if (startup.current?.api !== api) {
          startup.current = { api, result: api.operator({ action: "vision_connect" }) };
        }
        await startup.current.result;
        const response = await api.operator({ action: "camera_list" });
        if (!("cameras" in response)) throw new Error("摄像头列表响应无效");
        if (!closed && !selecting.current && current === generation.current) {
          setInventory(response);
          setError("");
        }
      } catch (cause) {
        if (!closed && !selecting.current && current === generation.current) {
          setInventory(undefined);
          setError(cause instanceof Error ? cause.message : String(cause));
        }
      }
      if (!closed) timer = setTimeout(() => void refresh(), 3000);
    };
    void refresh();
    return () => { closed = true; clearTimeout(timer); };
  }, [api, waiting, revision]);

  const select = async (id: string) => {
    if (!id || locked || selecting.current || !inventory?.canSelect) return;
    selecting.current = true;
    generation.current++;
    setBusy(true);
    onBusy(true);
    try {
      const response = await api.operator({ action: "camera_select", camera: id });
      if (!("accepted" in response) || !response.accepted || response.selected !== id) throw new Error("未收到摄像头切换确认");
      setInventory((previous) => previous && { ...previous, selected: id, streaming: false });
    } catch (cause) {
      onError("摄像头切换失败", cause instanceof Error ? cause.message : String(cause));
    } finally {
      selecting.current = false;
      generation.current++;
      setBusy(false);
      onBusy(false);
      setRevision((value) => value + 1);
    }
  };
  const selected = inventory?.cameras.some((item) => item.id === inventory.selected);
  return <div className="can-connection">
    <label htmlFor="vision-camera">摄像头</label>
    <div className="can-connection-controls">
      <select id="vision-camera" value={inventory?.selected ?? ""} aria-busy={busy}
        disabled={waiting || locked || busy || !inventory?.canSelect || !inventory.cameras.length}
        title={error || inventory?.message || undefined} onChange={(event) => void select(event.target.value)}>
        {!selected && <option value={inventory?.selected ?? ""} disabled>
          {inventory?.cameras.length ? "请选择摄像头" : error ? "视觉服务未连接" : inventory ? "未发现摄像头" : "正在读取…"}
        </option>}
        {inventory?.cameras.map((item) => <option key={item.id} value={item.id} disabled={!item.available}>
          {item.name}{item.available ? "" : ` · ${item.reason}`}
        </option>)}
      </select>
      <button type="button" className="can-refresh" disabled={busy || waiting || locked}
        onClick={() => { if (error) startup.current = undefined; setRevision((value) => value + 1); }}>刷新</button>
    </div>
    {busy && <span role="status">正在切换…</span>}
    {error && <button type="button" className="can-error" onClick={() => onError("摄像头连接失败", error)}>查看连接错误</button>}
    {inventory && <div className="vision-status" role="status">
      <span>{vision?.streaming ? "ROS 实时画面" : "等待画面"}</span>
      <span>{vision?.yolo.error ? "YOLO 异常" : vision?.yolo.detecting ? "YOLO 检测中" : vision?.yolo.ready ? vision.yolo.enabled ? "YOLO 等待画面" : "YOLO 已关闭" : "YOLO 正在加载"}</span>
      <span>AprilTag {vision?.tagIds.length ? vision.tagIds.join("、") : "未检测到 0 / 2"}</span>
      {vision?.yolo.error && <button type="button" className="can-error" onClick={() => onError("YOLO 检测异常", vision.yolo.error)}>查看错误</button>}
    </div>}
  </div>;
}
