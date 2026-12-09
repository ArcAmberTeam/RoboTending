import { useCallback, useEffect, useRef, useState } from "react";
import type { Action, ComponentId, ManagerAPI, StationStatus } from "../../contracts";
import { Button } from "../../ui/button";
import { Sidebar, SidebarHeader, SidebarContent, SidebarMenu, SidebarMenuItem, SidebarMenuButton } from "../../ui/sidebar";
import { Operator } from "../../operator";

const labels: Record<ComponentId, string> = { status: "站点服务", ros: "ROS 2 节点", system: "系统信息" };
const actions: Record<Action, string> = { start: "启动服务", restart: "重启服务", stop: "停止服务" };
type EventRecord = { time: string; action: string; output: string; failed: boolean };

export function Management({ api }: { api: ManagerAPI }) {
  const [view, setView] = useState<"station" | "operator">("operator");
  const [status, setStatus] = useState<StationStatus>();
  const [error, setError] = useState("");
  const [refreshing, setRefreshing] = useState(false);
  const [pending, setPending] = useState<Action>();
  const [confirmation, setConfirmation] = useState<Action>();
  const [events, setEvents] = useState<EventRecord[]>([]);
  const fetching = useRef(false);
  const operating = useRef(false);
  const dialog = useRef<HTMLDialogElement>(null);

  const refresh = useCallback(async () => {
    if (fetching.current) return;
    fetching.current = true;
    setRefreshing(true);
    try {
      if (!api) throw new Error("桌面连接不可用，请通过 Electron 打开管理端");
      setStatus(await api.status());
      setError("");
    } catch (error) {
      setStatus(undefined);
      setError(error instanceof Error ? error.message : String(error));
    } finally {
      fetching.current = false;
      setRefreshing(false);
    }
  }, [api]);

  useEffect(() => {
    void refresh();
    const interval = setInterval(() => void refresh(), 15_000);
    return () => clearInterval(interval);
  }, [refresh]);

  useEffect(() => {
    if (confirmation) dialog.current?.showModal();
    else dialog.current?.close();
  }, [confirmation]);

  const execute = async (action: Action) => {
    if (operating.current) return;
    operating.current = true;
    setConfirmation(undefined);
    setPending(action);
    let output: string;
    let failed = false;
    try { output = (await api.execute(action)).output || "操作已完成"; }
    catch (error) {
      output = error instanceof Error ? error.message : String(error);
      failed = true;
    }
    setEvents((previous) => [{ time: new Date().toLocaleTimeString(), action: actions[action], output, failed }, ...previous].slice(0, 30));
    operating.current = false;
    setPending(undefined);
    await refresh();
  };

  const busy = Boolean(pending || status?.busy);
  return (
    <div className="shell">
      <Sidebar>
        <SidebarHeader><div className="brand">RoboTending</div></SidebarHeader>
        <SidebarContent>
          <nav aria-label="管理导航">
            <SidebarMenu>
              <SidebarMenuItem><SidebarMenuButton isActive={view === "operator"} onClick={() => setView("operator")}>操作台</SidebarMenuButton></SidebarMenuItem>
            </SidebarMenu>
          </nav>
        </SidebarContent>
      </Sidebar>
      <main id="station" className="workspace-main">
        <div hidden={view !== "operator"}><Operator api={api} /></div>
        <div hidden={view !== "station"}>
        <header className="page-header">
          <h1>站点管理</h1>
          <Button variant="outline" disabled={refreshing} onClick={() => void refresh()}>{refreshing ? "正在刷新…" : "刷新状态"}</Button>
        </header>
        {error && <div role="alert" className="error-message">{error}</div>}
        <section className="service-panel" aria-labelledby="service-title">
          <div className="service-heading"><h2 id="service-title">后台服务</h2><span role="status">{pending ? `${actions[pending]}中…` : status?.busy ? "操作执行中…" : ""}</span></div>
          <div className="actions">
            <Button disabled={busy || !status} onClick={() => void execute("start")}>启动服务</Button>
            <Button variant="outline" disabled={busy || !status} onClick={() => setConfirmation("restart")}>重启服务</Button>
            <Button variant="destructive" disabled={busy || !status} onClick={() => setConfirmation("stop")}>停止服务</Button>
          </div>
        </section>
        <section className="components" aria-label="组件状态">
          {(["status", "ros", "system"] as const).map((id) => {
            const component = status?.components.find((item) => item.id === id);
            return <article className="component" key={id}>
              <div className="component-heading"><h2>{labels[id]}</h2><span className={`state ${component?.available ? "available" : "unavailable"}`}>{component ? component.available ? "已读取" : "不可用" : "等待连接"}</span></div>
              <pre>{component?.output || (component?.available ? "当前无节点" : "—")}</pre>
            </article>;
          })}
        </section>
        {status && <p className="checked-at">更新于 {new Date(status.checkedAt).toLocaleTimeString()}</p>}
        <section id="activity" className="activity" aria-labelledby="activity-title">
          <h2 id="activity-title">操作记录</h2>
          <div aria-live="polite">
            {events.length === 0 ? <div className="empty-state">暂无操作</div> : events.map((event, index) => <article className="event" key={`${event.time}-${index}`}>
              <div className="event-heading"><time>{event.time}</time><strong>{event.action}</strong><span className={event.failed ? "failed" : "succeeded"}>{event.failed ? "失败" : "完成"}</span></div>
              <pre>{event.output}</pre>
            </article>)}
          </div>
        </section>
        <dialog ref={dialog} onCancel={() => setConfirmation(undefined)} aria-labelledby="confirm-title">
          <h2 id="confirm-title">{confirmation && actions[confirmation]}</h2>
          <p>这项操作将中断当前站点后台服务。请确认机械臂已停稳。</p>
          <div className="actions"><Button variant="outline" autoFocus onClick={() => setConfirmation(undefined)}>取消</Button><Button variant="destructive" onClick={() => confirmation && void execute(confirmation)}>确认{confirmation && actions[confirmation]}</Button></div>
        </dialog>
        </div>
      </main>
    </div>
  );
}
