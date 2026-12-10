import { useEffect, useRef, useState } from "react";
import { createRobotScene } from "./robot-scene";

export function RobotViewport({ joints, feedback, onError }: { joints?: (number | null)[]; feedback: boolean; onError: (message: string) => void }) {
  const host = useRef<HTMLDivElement>(null);
  const scene = useRef<ReturnType<typeof createRobotScene> | null>(null);
  const receivedFeedback = useRef(false);
  const [loading, setLoading] = useState(true);
  const [error, setError] = useState("");
  const live = feedback && joints?.length === 6 && joints.every((value) => typeof value === "number" && Number.isFinite(value));

  useEffect(() => {
    if (!host.current) return;
    try {
      scene.current = createRobotScene(host.current, (problem) => {
        setLoading(false);
        setError(problem ?? "");
      });
    } catch {
      setLoading(false);
      setError("无法启动三维视图，请检查浏览器图形加速后重新加载");
    }
    return () => { scene.current?.dispose(); scene.current = null; };
  }, []);

  useEffect(() => { if (error) onError(error); }, [error, onError]);

  useEffect(() => {
    if (live) receivedFeedback.current = true;
    scene.current?.setJoints(joints, Boolean(live));
  }, [joints, live]);

  return <section className="viewport" aria-labelledby="robot-title">
    <header className="viewport-header">
      <h2 id="robot-title">三维视图</h2>
      <span role="status">{error ? "不可用" : loading ? "加载中" : live ? "实时姿态" : receivedFeedback.current ? "反馈中断" : "模型预览"}</span>
    </header>
    <div className="viewport-stage robot-stage">
      <div className="robot-canvas" ref={host} />
      {loading && !error && <div className="viewport-message" role="status">正在加载模型…</div>}
      {error && <button className="viewport-tool" onClick={() => onError(error)}>查看错误</button>}
      {!loading && !error && <button className="viewport-tool" onClick={() => scene.current?.resetView()}>重置视角</button>}
    </div>
  </section>;
}
