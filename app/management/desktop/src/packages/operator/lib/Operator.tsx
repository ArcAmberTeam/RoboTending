import { lazy, Suspense, useCallback, useEffect, useRef, useState } from "react";
import type { ManagerAPI, OperatorState } from "../../contracts";
import { Card } from "../../ui/card";
import { NoticeDialog, type Notice } from "../../ui/notice-dialog";
import { Switch } from "../../ui/switch";
import { Button } from "../../ui/button";
import "./operator.css";
import { CanConnection } from "./CanConnection";
import { CameraConnection } from "./CameraConnection";
import { CameraViewport } from "./CameraViewport";
import { CalibrationPanel } from "./CalibrationPanel";
import { HandlingSettings } from "./HandlingSettings";

const RobotViewport = lazy(() => import("./RobotViewport").then((module) => ({ default: module.RobotViewport })));
const enabledModes = new Set(["hold", "rviz", "tag", "tag_approach", "arm102"]);

export function Operator({ api }: { api: ManagerAPI }) {
  const [state, setState] = useState<OperatorState>();
  const [connectionError, setConnectionError] = useState("");
  const [connecting, setConnecting] = useState(true);
  const startup = useRef<{ api: ManagerAPI; result: ReturnType<ManagerAPI["operator"]> } | null>(null);
  const [pending, setPending] = useState<"enable" | "disable">();
  const [enabled, setEnabled] = useState(false);
  const [requestingHome, setRequestingHome] = useState(false);
  const homeInFlight = useRef(false);
  const [selectingCan, setSelectingCan] = useState(false);
  const [selectingCamera, setSelectingCamera] = useState(false);
  const [notices, setNotices] = useState<Notice[]>([]);
  const powerInFlight = useRef(false);
  const powerRevision = useRef(0);
  const report = useCallback((title: string, message: string) => {
    setNotices((previous) => previous.some((notice) => notice.title === title && notice.message === message)
      ? previous : [...previous, { title, message }]);
  }, []);
  const reportSceneError = useCallback((message: string) => report("三维视图不可用", message), [report]);
  const acceptState = useCallback((response: OperatorState, updatePower = true) => {
    setState(response);
    setConnectionError("");
    // Never turn a missing or stale reading into an apparent motor power-off.
    if (updatePower && response.feedback) {
      if (enabledModes.has(response.mode) || response.mode === "unmanaged") setEnabled(true);
      else if (["disabled", "read_only"].includes(response.mode)) setEnabled(false);
    }
  }, []);

  useEffect(() => {
    let closed = false;
    setConnecting(true);
    // React StrictMode replays effects. Share the same connection attempt;
    // only the current mounted effect may present its result.
    if (startup.current?.api !== api) {
      startup.current = { api, result: api.operator({ action: "connect" }) };
    }
    void startup.current.result.then((response) => {
      if (closed) return;
      if (!("mode" in response) || !response.feedback) throw new Error("未收到机械臂关节数据");
      acceptState(response);
    }).catch((error) => {
      if (!closed) report("机械臂连接失败", error instanceof Error ? error.message : String(error));
    }).finally(() => { if (!closed) setConnecting(false); });
    return () => { closed = true; };
  }, [api, acceptState, report]);

  const setPower = async (nextEnabled: boolean) => {
    if (powerInFlight.current || connecting) return;
    const action = nextEnabled ? "enable" : "disable";
    powerInFlight.current = true;
    powerRevision.current++;
    setPending(action);
    try {
      const response = await api.operator({ action });
      const confirmedModes = nextEnabled ? enabledModes : new Set(["disabled", "read_only"]);
      if (!("mode" in response) || !response.feedback || !confirmedModes.has(response.mode)) {
        throw new Error(`未收到机械臂${nextEnabled ? "使能" : "失能"}确认，请检查驱动状态`);
      }
      acceptState(response);
    } catch (error) {
      report(nextEnabled ? "使能失败" : "失能失败", error instanceof Error ? error.message : String(error));
    } finally {
      powerInFlight.current = false;
      powerRevision.current++;
      setPending(undefined);
    }
  };

  const returnHome = async () => {
    if (homeInFlight.current || powerInFlight.current || !state?.allowed.return_zero) return;
    homeInFlight.current = true;
    powerRevision.current++;
    setRequestingHome(true);
    try {
      await api.operator({ action: "return_zero" });
      // Read after acceptance: a pre-click poll must not clear the red state.
      const response = await api.operator({ action: "state", includeImage: false });
      if (!("mode" in response)) throw new Error("回零状态响应无效");
      acceptState(response);
    } catch (error) {
      report("回零失败", error instanceof Error ? error.message : String(error));
    } finally {
      homeInFlight.current = false;
      powerRevision.current++;
      setRequestingHome(false);
    }
  };

  useEffect(() => {
    let closed = false;
    let timer: ReturnType<typeof setTimeout>;
    const poll = async () => {
      const revision = powerRevision.current;
      try {
        const response = await api.operator({ action: "state", includeImage: false });
        if (!("mode" in response)) throw new Error("操作台状态响应无效");
        if (closed) return;
        // Keep camera/pose live, but let the command response confirm power.
        // Discard polls that crossed a command boundary and may now be stale.
        if (revision === powerRevision.current) acceptState(response, !powerInFlight.current);
      } catch (error) {
        if (closed) return;
        if (revision === powerRevision.current && !powerInFlight.current) {
          setState(undefined);
          setConnectionError(error instanceof Error ? error.message : String(error));
        }
      }
      if (!closed) timer = setTimeout(() => void poll(), 250);
    };
    void poll();
    return () => { closed = true; clearTimeout(timer); };
  }, [api, acceptState]);

  const powerLabel = connecting ? "正在连接…" : pending ? pending === "enable" ? "正在使能…" : "正在失能…"
    : !state ? "未连接" : state.mode === "fault" ? "故障"
    : !state.feedback ? "反馈中断"
    : state.mode === "unmanaged" ? "电机仍使能，请先失能"
    : !enabledModes.has(state.mode) && !["disabled", "read_only"].includes(state.mode) ? "状态未知"
    : enabled ? "使能" : "未使能";

  return <section aria-label="操作台" className="operator operator-viewports">
    <CameraViewport api={api} />
    <Suspense fallback={<section className="viewport" aria-label="三维视图"><header className="viewport-header"><h2>三维视图</h2></header><div className="viewport-stage"><div className="viewport-message" role="status">正在加载模型…</div></div></section>}>
      <RobotViewport joints={state?.joints} feedback={state?.feedback ?? false} onError={reportSceneError} />
    </Suspense>
    <Card className="operator-content">
      <div className="operator-connections" aria-label="连接列表">
        <div className="operator-power">
          <Switch aria-label="机械臂使能" aria-describedby="arm-power-status" checked={enabled}
            disabled={Boolean(connecting || pending || requestingHome || selectingCan || selectingCamera || state?.busy)} aria-busy={Boolean(connecting || pending)}
            onCheckedChange={(checked) => void setPower(checked)} />
          <span id="arm-power-status" role="status" title={connectionError || undefined}>{powerLabel}</span>
          <Button type="button" className="operator-home" data-active={requestingHome || !!state?.returningZero}
            aria-busy={requestingHome || !!state?.returningZero}
            disabled={Boolean(connecting || pending || selectingCan || selectingCamera || requestingHome || !state?.allowed.return_zero)}
            onClick={() => void returnHome()}>{requestingHome || state?.returningZero ? "回零中" : "回零"}</Button>
        </div>
        <CanConnection api={api} locked={Boolean(connecting || pending || selectingCamera || state?.busy)}
          onBusy={setSelectingCan} onError={report} />
        <CameraConnection api={api} waiting={connecting} locked={Boolean(pending || selectingCan || state?.busy)}
          vision={state?.vision} onBusy={setSelectingCamera} onError={report} />
      </div>
      <HandlingSettings api={api} locked={Boolean(pending || requestingHome || state?.busy)} onError={report} />
      <CalibrationPanel api={api} view={state?.vision?.view} operator={state} onError={report} />
    </Card>
    <NoticeDialog notice={notices[0]} onClose={() => setNotices((previous) => previous.slice(1))} />
  </section>;
}
