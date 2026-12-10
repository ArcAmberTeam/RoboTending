import { useEffect, useState, type PointerEvent } from "react";
import type { CameraView, LocationId, RadarPoint, TagLocation } from "../../contracts";
import { RadarViewport } from "./RadarViewport";

const bound = (value: number, min: number, max: number) => Math.min(max, Math.max(min, value));
const pixel = (point: RadarPoint) => ({ x: 180 + point.x * .36, y: 180 - point.y * .36 });
const wrap = (degrees: number) => ((degrees + 180) % 360 + 360) % 360 - 180;
const polar = (degrees: number, radius: number) => ({ x: 180 + radius * Math.cos(degrees * Math.PI / 180), y: 180 - radius * Math.sin(degrees * Math.PI / 180) });
const arc = (start: number, delta: number, radius: number) => {
  const a = polar(start, radius), b = polar(start + delta, radius);
  return `M ${a.x} ${a.y} A ${radius} ${radius} 0 0 ${delta < 0 ? 1 : 0} ${b.x} ${b.y}`;
};

function InlineNumber({ label, value, onChange }: { label: string; value: number; onChange: (value: number) => void }) {
  const [editing, setEditing] = useState(false);
  const [text, setText] = useState(value.toFixed(1));
  useEffect(() => { if (!editing) setText(value.toFixed(1)); }, [value, editing]);
  return <input aria-label={label} type="text" inputMode="decimal" value={text}
    onFocus={(event) => { setEditing(true); event.currentTarget.select(); }}
    onChange={(event) => { setText(event.target.value); const next = Number(event.target.value);
      if (event.target.value.trim() !== "" && Number.isFinite(next)) onChange(next); }}
    onBlur={() => { setEditing(false); setText(value.toFixed(1)); }}
    onKeyDown={(event) => { if (event.key === "Enter") event.currentTarget.blur(); }} />;
}

function Marker({ kind }: { kind: LocationId }) {
  return <>{kind !== "fixture" && <circle r="7" />}{kind !== "input_tray" && <path d="M -10 0 H 10 M 0 -10 V 10" />}</>;
}

export function RadarEditor({ view, locations, editing, point, onPoint, onConfirm, onCancel, canConfirm, busy, error, tags, selectedTag, onTag }: {
  view?: CameraView | null; locations: Partial<Record<LocationId, TagLocation>>; editing?: LocationId; point: RadarPoint;
  onPoint: (point: RadarPoint) => void; onConfirm: () => void; onCancel: () => void; canConfirm: boolean; busy: boolean;
  error: string; tags: { id: number; family: string }[]; selectedTag: string; onTag: (value: string) => void;
}) {
  const [dragging, setDragging] = useState(false);
  const position = pixel(point);
  const angleX = wrap(Math.atan2(point.y, point.x) * 180 / Math.PI);
  const angleY = wrap(90 - angleX);
  const labelX = polar(angleX / 2, 46);
  const labelY = polar(90 - angleY / 2, 72);
  const moveAngle = (value: number, axis: "x" | "y") => {
    const angle = (axis === "x" ? value : 90 - value) * Math.PI / 180;
    const c = Math.cos(angle), s = Math.sin(angle);
    const radius = Math.min(Math.hypot(point.x, point.y) || 250, 500 / Math.max(Math.abs(c), Math.abs(s)));
    onPoint({ x: radius * c, y: radius * s });
  };
  const move = (event: PointerEvent<SVGGElement>) => {
    const rect = event.currentTarget.ownerSVGElement!.getBoundingClientRect();
    onPoint({ x: bound(((event.clientX - rect.left) / rect.width - .5) * 1000, -500, 500),
      y: bound((.5 - (event.clientY - rect.top) / rect.height) * 1000, -500, 500) });
  };
  return <div className="radar-editor" aria-label="位置标定雷达">
    <RadarViewport view={view} />
    <svg className="radar-marker-layer" viewBox="0 0 360 360" aria-label="标定位置" role="group">
      <text className="radar-axis-label" x="338" y="174">X</text><text className="radar-axis-label" x="187" y="24">Y</text>
      {Object.entries(locations).map(([key, location]) => {
        if (key === editing || !location?.point) return null;
        const p = pixel(location.point);
        if (p.x < 0 || p.x > 360 || p.y < 0 || p.y > 360) return null;
        return <g className="radar-marker saved" key={key} transform={`translate(${p.x} ${p.y})`}><Marker kind={key as LocationId} /></g>;
      })}
      {editing && <>
        <path className="radar-point-axes" d={`M 0 ${position.y} H 360 M ${position.x} 0 V 360`} />
        <path className="radar-bearing" d={`M 180 180 L ${position.x} ${position.y}`} />
        <path className="radar-angle-arc" d={arc(0, angleX, 32)} />
        <path className="radar-angle-arc" d={arc(90, -angleY, 56)} />
        <g className={`radar-marker editable ${dragging ? "dragging" : ""}`} transform={`translate(${position.x} ${position.y})`}
          role="button" aria-label="拖动标定点" tabIndex={0} aria-disabled={busy}
          onPointerDown={(event) => { if (busy) return; event.currentTarget.setPointerCapture(event.pointerId); setDragging(true); }}
          onPointerMove={(event) => { if (dragging && !busy) move(event); }}
          onPointerUp={(event) => { if (dragging) move(event); setDragging(false); event.currentTarget.releasePointerCapture(event.pointerId); }}
          onPointerCancel={() => setDragging(false)}
          onKeyDown={(event) => { const step = event.shiftKey ? 1 : 10;
            const delta = { ArrowLeft: [-step, 0], ArrowRight: [step, 0], ArrowUp: [0, step], ArrowDown: [0, -step] }[event.key];
            if (delta && !busy) { event.preventDefault(); onPoint({ x: bound(point.x + delta[0], -500, 500), y: bound(point.y + delta[1], -500, 500) }); } }}>
          <circle className="radar-marker-hit" r="19" /><Marker kind={editing} />
        </g>
      </>}
    </svg>
    {editing && <>
      <div className="radar-edit-actions"><button type="button" disabled={!canConfirm || busy} onClick={onConfirm}>{busy ? "保存中" : "确定"}</button><button type="button" disabled={busy} onClick={onCancel}>取消</button></div>
      <select className="radar-tag-select" aria-label="标定 AprilTag" value={selectedTag} disabled={busy} onChange={(event) => onTag(event.target.value)}>
        <option value="">{tags.length ? "选择 Tag" : "未识别 Tag"}</option>
        {tags.map((tag) => <option key={`${tag.family}:${tag.id}`} value={`${tag.family}:${tag.id}`}>{tag.family} / {tag.id}</option>)}
      </select>
      {!dragging && <fieldset className="radar-point-fields" disabled={busy}>
        <div className="radar-angles" style={{ left: `${bound(position.x / 3.6 + 4, 5, 59)}%`, top: `${bound(position.y / 3.6 - 7, 28, 70)}%` }}>
          <label>距X<InlineNumber label="到 X 轴距离毫米" value={Math.abs(point.y)} onChange={(v) => onPoint({ ...point, y: (Math.sign(point.y) || 1) * bound(v, 0, 500) })} /><span>mm</span></label>
          <label>距Y<InlineNumber label="到 Y 轴距离毫米" value={Math.abs(point.x)} onChange={(v) => onPoint({ ...point, x: (Math.sign(point.x) || 1) * bound(v, 0, 500) })} /><span>mm</span></label>
        </div>
        <label className="radar-origin-angle" style={{ left: `${labelX.x / 3.6}%`, top: `${labelX.y / 3.6}%` }}><InlineNumber label="与 X 轴夹角" value={angleX} onChange={(v) => moveAngle(v, "x")} />°</label>
        <label className="radar-origin-angle" style={{ left: `${labelY.x / 3.6}%`, top: `${labelY.y / 3.6}%` }}><InlineNumber label="与 Y 轴夹角" value={angleY} onChange={(v) => moveAngle(v, "y")} />°</label>
        <label className="radar-x-value" style={{ left: `${bound(position.x / 3.6, 18, 76)}%` }}>X<InlineNumber label="X 坐标毫米" value={point.x} onChange={(x) => onPoint({ ...point, x: bound(x, -500, 500) })} /><span>mm</span></label>
        <label className="radar-y-value" style={{ top: `${bound(position.y / 3.6, 24, 75)}%` }}>Y<InlineNumber label="Y 坐标毫米" value={point.y} onChange={(y) => onPoint({ ...point, y: bound(y, -500, 500) })} /><span>mm</span></label>
      </fieldset>}
      {error && <div className="radar-edit-error" role="alert" title={error}>{error}</div>}
    </>}
  </div>;
}
