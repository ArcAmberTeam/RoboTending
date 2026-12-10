import { useEffect, useRef, useState } from "react";
import type { CameraView, LocationDraft, LocationId, LocationState, ManagerAPI, OperatorState, RadarPoint } from "../../contracts";
import { Button } from "../../ui/button";
import { Card } from "../../ui/card";
import { CameraSettings } from "./CameraSettings";
import { RadarEditor } from "./RadarEditor";
import { HandlingControls } from "./HandlingControls";
import "./calibration.css";

const locations: { id: LocationId; label: string }[] = [
  { id: "fixture", label: "标定夹具位置" },
  { id: "output_tray", label: "标定收料盘位置" },
  { id: "input_tray", label: "标定物料盘位置" },
];
const message = (error: unknown) => error instanceof Error ? error.message : String(error);

export function CalibrationPanel({ api, view, operator, onError }: { api: ManagerAPI; view?: CameraView | null;
  operator?: OperatorState; onError: (title: string, message: string) => void }) {
  const [settings, setSettings] = useState(false);
  const [preview, setPreview] = useState<CameraView>();
  const [state, setState] = useState<LocationState>();
  const [editing, setEditing] = useState<LocationId>();
  const [draft, setDraft] = useState<LocationDraft>();
  const [point, setPoint] = useState<RadarPoint>({ x: 0, y: 250 });
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const revision = useRef(0);
  useEffect(() => {
    let closed = false;
    let timer: ReturnType<typeof setTimeout>;
    const poll = async () => {
      try {
        const reply = await api.operator({ action: "calibration_state" });
        if (!closed && "locations" in reply && "tags" in reply) setState(reply);
      } catch { if (!closed) setState(undefined); }
      if (!closed) timer = setTimeout(() => void poll(), 1000);
    };
    void poll();
    return () => { closed = true; revision.current++; clearTimeout(timer); };
  }, [api]);
  const begin = async (location: LocationId) => {
    if (busy || operator?.busy) return;
    const current = ++revision.current;
    setEditing(location); setDraft(undefined); setError("");
    setPoint(state?.locations[location]?.point ?? { x: 0, y: 250 });
    try {
      const reply = await api.operator({ action: "calibration_begin", location });
      if (current !== revision.current) return;
      if (!("draft" in reply)) throw new Error("未收到标定参考坐标");
      setDraft(reply);
    } catch (cause) { if (current === revision.current) setError(message(cause)); }
  };
  const cancel = () => { revision.current++; setEditing(undefined); setDraft(undefined); setError(""); };
  const save = async () => {
    if (!editing || !draft || busy) return;
    setBusy(true); setError("");
    try {
      const reply = await api.operator({ action: "calibration_save", location: editing, draft: draft.draft, xMm: point.x, yMm: point.y });
      if (!("locations" in reply)) throw new Error("未收到 MySQL 保存确认");
      setState((previous) => previous ? { ...previous, locations: reply.locations, configured: reply.configured } : previous);
      cancel();
    } catch (cause) { setError(message(cause)); }
    finally { setBusy(false); }
  };
  const pointInRange = Math.abs(point.x) <= 500 && Math.abs(point.y) <= 500;
  const confirmationError = error || (editing && draft && !pointInRange
    ? "标定点超出 ±500 mm，请将标点移回雷达范围内" : "");
  return <Card className="calibration-panel">
    <Button type="button" variant="outline" size="sm" className="calibration-settings" disabled={busy || !!editing || operator?.busy}
      onClick={() => setSettings(true)}>设置</Button>
    <div className="calibration-layout">
      <div className="calibration-buttons">
        {locations.map((item) => <Button type="button" variant="outline" key={item.id} disabled={busy || operator?.busy} aria-pressed={editing === item.id}
          onClick={() => void begin(item.id)}>{item.label}</Button>)}
        <HandlingControls api={api} state={operator} locations={state} locked={busy || !!editing || settings} onError={onError} />
      </div>
      <RadarEditor view={preview ?? view} locations={state?.locations ?? {}} editing={editing} point={point} onPoint={setPoint}
        onConfirm={() => void save()} onCancel={cancel} canConfirm={!!draft && pointInRange}
        busy={busy} error={confirmationError} />
    </div>
    {settings && <CameraSettings api={api} view={view} onPreview={setPreview}
      onClose={() => { setSettings(false); setPreview(undefined); }} />}
  </Card>;
}
