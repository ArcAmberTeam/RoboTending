import { useEffect, useId, useState } from "react";
import type { CameraState, CameraView, ManagerAPI } from "../../contracts";
import { Button } from "../../ui/button";
import { Dialog } from "../../ui/dialog";
import { RadarViewport } from "./RadarViewport";

export function CameraSettings({ api, view, onPreview, onClose }: {
  api: ManagerAPI; view?: CameraView | null; onPreview: (view: CameraView) => void; onClose: () => void;
}) {
  const [angle, setAngle] = useState(String(Number((view?.horizontalFovDeg ?? 70).toFixed(1))));
  const [camera, setCamera] = useState<CameraState>();
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const id = useId();
  const value = Number(angle);
  const valid = angle.trim() !== "" && Number.isFinite(value) && value >= 10 && value <= 170;
  const center = view ? (view.leftBearingDeg + view.rightBearingDeg) / 2 : 0;
  const draft: CameraView = { frame: "gripper_tcp", forwardAxis: "+X", source: "manual-display",
    originXmm: view?.originXmm, originYmm: view?.originYmm,
    width: view?.width ?? 0, height: view?.height ?? 0, horizontalFovDeg: value, verticalFovDeg: null,
    leftBearingDeg: center - value / 2, rightBearingDeg: center + value / 2 };
  useEffect(() => {
    let closed = false;
    void api.operator({ action: "camera_list" }).then((reply) => {
      if (closed) return;
      if (!("cameras" in reply)) throw new Error("摄像头响应无效");
      setCamera(reply);
    }).catch((cause) => { if (!closed) setError(cause instanceof Error ? cause.message : String(cause)); });
    return () => { closed = true; };
  }, [api]);
  useEffect(() => {
    if (!valid) return;
    const center = view ? (view.leftBearingDeg + view.rightBearingDeg) / 2 : 0;
    onPreview({ frame: "gripper_tcp", forwardAxis: "+X", source: "manual-display",
      originXmm: view?.originXmm, originYmm: view?.originYmm,
      width: view?.width ?? 0, height: view?.height ?? 0, horizontalFovDeg: value, verticalFovDeg: null,
      leftBearingDeg: center - value / 2, rightBearingDeg: center + value / 2 });
  }, [value, valid, view, onPreview]);
  const save = async () => {
    if (!valid || busy || !camera?.selected || !camera.resolution) return;
    setBusy(true); setError("");
    try {
      const reply = await api.operator({ action: "camera_view_set", camera: camera.selected,
        resolution: camera.resolution, horizontalFovDeg: value });
      if (!("accepted" in reply) || !reply.accepted) throw new Error("未收到视角设置确认");
      onClose();
    } catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  return <Dialog title="摄像头设置" onClose={onClose} busy={busy} className="calibration-dialog">
    <form onSubmit={(event) => { event.preventDefault(); void save(); }}>
      <label htmlFor={`${id}-number`}>水平可视角度（°）</label>
      <div className="view-angle-inputs">
        <input aria-label="调整水平可视角度" type="range" min="10" max="170" step=".1"
          value={valid ? value : 70} disabled={busy} onChange={(event) => setAngle(event.target.value)} />
        <input id={`${id}-number`} type="number" min="10" max="170" step=".1" required value={angle}
          disabled={busy} onChange={(event) => setAngle(event.target.value)} autoFocus />
      </div>
      <div className="view-angle-preview"><RadarViewport view={valid ? draft : null} /></div>
      {error && <div className="calibration-error" role="alert">{error}</div>}
      <div className="calibration-dialog-actions">
        <Button type="button" variant="outline" disabled={busy} onClick={onClose}>取消</Button>
        <Button type="submit" disabled={busy || !valid || !camera?.selected || !camera.resolution}>{busy ? "保存中…" : "保存"}</Button>
      </div>
    </form>
  </Dialog>;
}
