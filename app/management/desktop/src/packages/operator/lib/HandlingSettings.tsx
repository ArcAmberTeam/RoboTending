import { useEffect, useRef, useState } from "react";
import type { HandlingSettings as Settings, ManagerAPI } from "../../contracts";

export function HandlingSettings({ api, locked, onError }: { api: ManagerAPI; locked: boolean;
  onError: (title: string, message: string) => void }) {
  const [settings, setSettings] = useState<Settings>();
  const [speed, setSpeed] = useState("");
  const [loading, setLoading] = useState(true);
  const [saving, setSaving] = useState(false);
  const [loadError, setLoadError] = useState("");
  const inFlight = useRef(false);
  useEffect(() => {
    let closed = false;
    let timer: ReturnType<typeof setTimeout>;
    setLoading(true); setSettings(undefined); setLoadError("");
    const read = async () => {
      try {
        const reply = await api.operator({ action: "handling_settings" });
        if (!("minSpeedDegS" in reply)) throw new Error("未收到 MySQL 速度设置");
        if (!closed) { setSettings(reply); setSpeed(String(reply.speedDegS)); setLoadError(""); }
      } catch (error) {
        if (!closed) {
          setLoadError(error instanceof Error ? error.message : String(error));
          timer = setTimeout(() => void read(), 5000);
        }
      } finally { if (!closed) setLoading(false); }
    };
    void read();
    return () => { closed = true; clearTimeout(timer); };
  }, [api]);
  const save = async () => {
    if (inFlight.current || !settings || locked) return;
    const value = Number(speed);
    if (!speed.trim() || !Number.isFinite(value) || value < settings.minSpeedDegS || value > settings.maxSpeedDegS) {
      onError("速度未保存", `请输入 ${settings.minSpeedDegS}–${settings.maxSpeedDegS} °/s`); return;
    }
    inFlight.current = true; setSaving(true);
    try {
      const reply = await api.operator({ action: "handling_settings_save", speedDegS: value });
      if (!("minSpeedDegS" in reply)) throw new Error("未收到 MySQL 保存确认");
      setSettings(reply); setSpeed(String(reply.speedDegS));
    } catch (error) { onError("速度未保存", error instanceof Error ? error.message : String(error)); }
    finally { inFlight.current = false; setSaving(false); }
  };
  return <div className="operator-settings">
    <form className="handling-speed" aria-busy={loading || saving} onSubmit={(event) => { event.preventDefault(); void save(); }}>
      <label htmlFor="handling-speed">取放基准速度</label>
      <div className="handling-speed-input">
        <input id="handling-speed" type="number" inputMode="decimal" required min={settings?.minSpeedDegS ?? 1}
          max={settings?.maxSpeedDegS ?? 14} step="0.1" value={speed} aria-label="取放基准速度（度每秒）"
          title={loadError || undefined} disabled={loading || saving || locked || !settings} onChange={(event) => setSpeed(event.target.value)} />
        <span>°/s</span>
      </div>
    </form>
  </div>;
}
