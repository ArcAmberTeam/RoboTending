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
  const [selected, setSelected] = useState("");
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
  const capture = async (location: LocationId, tag: string, snapshot: LocationState) => {
    setSelected(tag); setDraft(undefined); setError("");
    const current = ++revision.current;
    const item = snapshot.tags.find((t) => `${t.family}:${t.id}` === tag);
    if (!item) return;
    try {
      const reply = await api.operator({ action: "calibration_preview", location, tagId: item.id, family: item.family,
        size: snapshot.tagSizeMm, camera: snapshot.camera, resolution: snapshot.resolution });
      if (current !== revision.current) return;
      if (!("draft" in reply)) throw new Error("未收到 AprilTag 位置");
      setDraft(reply); setPoint(reply.point);
    } catch (cause) { if (current === revision.current) setError(message(cause)); }
  };
  const begin = (location: LocationId) => {
    if (busy || operator?.busy) return;
    revision.current++; setEditing(location); setDraft(undefined); setSelected(""); setError("");
    setPoint(state?.locations[location]?.point ?? { x: 0, y: 250 });
    if (!state) { setError("ROS / MySQL 未连接"); return; }
    const saved = state.locations[location];
    const tag = state.tags.find((item) => item.id === saved?.tagId && item.family === saved.family)
      ?? (state.tags.length === 1 ? state.tags[0] : undefined);
    if (tag) void capture(location, `${tag.family}:${tag.id}`, state);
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
  return <Card className="calibration-panel">
    <Button type="button" variant="outline" size="sm" className="calibration-settings" disabled={busy || !!editing || operator?.busy}
      onClick={() => setSettings(true)}>设置</Button>
    <div className="calibration-layout">
      <div className="calibration-buttons">
        {locations.map((item) => <Button type="button" variant="outline" key={item.id} disabled={busy || operator?.busy} aria-pressed={editing === item.id}
          onClick={() => begin(item.id)}>{item.label}</Button>)}
        <HandlingControls api={api} state={operator} locations={state} locked={busy || !!editing || settings} onError={onError} />
      </div>
      <RadarEditor view={preview ?? view} locations={state?.locations ?? {}} editing={editing} point={point} onPoint={setPoint}
        onConfirm={() => void save()} onCancel={cancel} canConfirm={!!draft && Math.abs(point.x) <= 500 && Math.abs(point.y) <= 500}
        busy={busy} error={error} selectedTag={selected} tags={state?.tags.filter((tag, i, all) => all.findIndex((t) => t.id === tag.id && t.family === tag.family) === i) ?? []}
        onTag={(tag) => { if (editing && state) void capture(editing, tag, state); }} />
    </div>
    {settings && <CameraSettings api={api} view={view} onPreview={setPreview}
      onClose={() => { setSettings(false); setPreview(undefined); }} />}
  </Card>;
}
