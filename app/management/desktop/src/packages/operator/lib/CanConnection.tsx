import { useEffect, useRef, useState } from "react";
import type { CanBusState, ManagerAPI } from "../../contracts";

export function CanConnection({ api, locked, onBusy, onError }: {
  api: ManagerAPI;
  locked: boolean;
  onBusy: (busy: boolean) => void;
  onError: (title: string, message: string) => void;
}) {
  const [inventory, setInventory] = useState<CanBusState>();
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [revision, setRevision] = useState(0);
  const selecting = useRef(false);
  const generation = useRef(0);
  useEffect(() => {
    let closed = false;
    let timer: ReturnType<typeof setTimeout>;
    const refresh = async () => {
      const current = generation.current;
      try {
        const response = await api.operator({ action: "can_list" });
        if (!("interfaces" in response)) throw new Error("CAN 列表响应无效");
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
  }, [api, revision]);

  const select = async (id: string) => {
    if (!id || locked || selecting.current || !inventory?.canSelect) return;
    selecting.current = true;
    generation.current++;
    setBusy(true);
    onBusy(true);
    try {
      const response = await api.operator({ action: "can_select", interface: id });
      if (!("accepted" in response) || !response.accepted || response.selected !== id) {
        throw new Error("未收到 CAN 切换确认");
      }
      setInventory((previous) => previous && { ...previous, selected: id });
    } catch (cause) {
      onError("CAN 切换失败", cause instanceof Error ? cause.message : String(cause));
    } finally {
      selecting.current = false;
      generation.current++;
      setBusy(false);
      onBusy(false);
      setRevision((previous) => previous + 1);
    }
  };
  const knownSelection = inventory?.interfaces.some((item) => item.id === inventory.selected);
  return <div className="can-connection">
    <label htmlFor="arm-can-interface">CAN 总线</label>
    <div className="can-connection-controls">
      <select id="arm-can-interface" value={inventory?.selected ?? ""}
        disabled={locked || busy || !inventory?.canSelect || !inventory.interfaces.length}
        aria-busy={busy} title={error || inventory?.message || undefined}
        onChange={(event) => void select(event.target.value)}>
        {!knownSelection && <option value={inventory?.selected ?? ""} disabled>
          {inventory?.interfaces.length ? "请选择接口" : error ? "CAN 服务未连接" : inventory ? "未发现 CAN 接口" : "正在读取…"}
        </option>}
        {inventory?.interfaces.map((item) => <option key={item.id} value={item.id} disabled={!item.available}>
          {item.name}{item.available ? "" : ` · ${item.reason}`}
        </option>)}
      </select>
      <button type="button" className="can-refresh" disabled={busy} onClick={() => setRevision((previous) => previous + 1)}>刷新</button>
    </div>
    {busy && <span role="status">正在切换…</span>}
    {error && <button type="button" className="can-error" onClick={() => onError("CAN 列表读取失败", error)}>查看连接错误</button>}
  </div>;
}
