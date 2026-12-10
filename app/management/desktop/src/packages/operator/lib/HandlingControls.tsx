import { useEffect, useRef, useState } from "react";
import type { LocationState, ManagerAPI, OperatorState } from "../../contracts";
import { Button } from "../../ui/button";

export function HandlingControls({ api, state, locations, locked, onError }: {
  api: ManagerAPI; state?: OperatorState; locations?: LocationState; locked: boolean;
  onError: (title: string, message: string) => void;
}) {
  const [starting, setStarting] = useState(false);
  const [stopping, setStopping] = useState(false);
  const pending = useRef(false);
  const canceled = useRef(false);
  const reported = useRef("");
  const task = state?.handling;
  useEffect(() => {
    if (!task?.error) return;
    const key = `${task.runId}:${task.error}`;
    if (reported.current !== key) { reported.current = key; onError("任务已停止", task.error); }
  }, [task, onError]);
  const start = async (action: "pickup_test" | "collect" | "feed") => {
    if (pending.current) return;
    canceled.current = false;
    pending.current = true; setStarting(true);
    try { await api.operator({ action }); }
    catch (cause) { if (!canceled.current) onError(action === "pickup_test" ? "取料测试未启动" : action === "feed" ? "上料未启动" : "收料未启动", cause instanceof Error ? cause.message : String(cause)); }
    finally { pending.current = false; setStarting(false); }
  };
  const stop = async () => {
    canceled.current = true;
    setStopping(true);
    try { await api.operator({ action: "cycle_stop" }); }
    catch (cause) { onError("停止未确认", cause instanceof Error ? cause.message : String(cause)); }
    finally { setStopping(false); }
  };
  const ready = !!state?.feedback && ["hold", "rviz"].includes(state.mode) && !state.busy && !locked && !starting && !stopping;
  return <div className="handling-controls">
    <Button type="button" variant="outline" disabled={!ready || !locations?.locations.fixture || !locations.locations.output_tray}
      onClick={() => void start("collect")}>收料</Button>
    <Button type="button" variant="outline" disabled={!ready || !locations?.locations.fixture || !locations.locations.input_tray}
      onClick={() => void start("feed")}>上料</Button>
    <Button type="button" variant="outline" disabled={!ready || !locations?.locations.fixture}
      onClick={() => void start("pickup_test")}>取料（测试）</Button>
    {(starting || task?.active || stopping) && <Button type="button" variant="outline" className="handling-stop" disabled={stopping}
      onClick={() => void stop()}>{stopping ? "停止中…" : "停止"}</Button>}
    {(starting || task?.label) && <span className="handling-status" role="status">{task?.label || "准备中…"}</span>}
  </div>;
}
