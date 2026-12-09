import { lazy, Suspense, useEffect, useState } from "react";
import type { ManagerAPI, OperatorState } from "../../contracts";
import "./operator.css";

const RobotViewport = lazy(() => import("./RobotViewport").then((module) => ({ default: module.RobotViewport })));

export function Operator({ api }: { api: ManagerAPI }) {
  const [state, setState] = useState<OperatorState>();
  const [connectionError, setConnectionError] = useState("");

  useEffect(() => {
    let closed = false;
    let timer: ReturnType<typeof setTimeout>;
    const poll = async () => {
      try {
        const response = await api.operator({ action: "state" });
        if (!("mode" in response)) throw new Error("操作台状态响应无效");
        if (closed) return;
        setState(response);
        setConnectionError("");
      } catch (error) {
        if (closed) return;
        setState(undefined);
        setConnectionError(error instanceof Error ? error.message : String(error));
      }
      if (!closed) timer = setTimeout(() => void poll(), 250);
    };
    void poll();
    return () => { closed = true; clearTimeout(timer); };
  }, [api]);

  return <section aria-label="操作台" className="operator operator-viewports">
    <section className="viewport" aria-labelledby="camera-title">
      <header className="viewport-header">
        <h2 id="camera-title">摄像头</h2>
        <span role="status" title={connectionError || undefined}>{state?.image ? "实时画面" : "未连接"}</span>
      </header>
      <div className="viewport-stage camera-stage">
        {state?.image
          ? <img src={state.image} alt="夹爪相机实时画面" />
          : <div className="viewport-message" role="status">等待相机画面</div>}
      </div>
    </section>
    <Suspense fallback={<section className="viewport" aria-label="三维视图"><header className="viewport-header"><h2>三维视图</h2></header><div className="viewport-stage"><div className="viewport-message" role="status">正在加载模型…</div></div></section>}>
      <RobotViewport joints={state?.joints} feedback={state?.feedback ?? false} />
    </Suspense>
  </section>;
}
