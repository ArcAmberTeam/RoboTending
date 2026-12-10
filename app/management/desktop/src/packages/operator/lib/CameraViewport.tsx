import { useEffect, useRef, useState } from "react";
import type { CameraFrame, ManagerAPI } from "../../contracts";

export function CameraViewport({ api }: { api: ManagerAPI }) {
  const [frame, setFrame] = useState<CameraFrame>();
  const [fps, setFps] = useState(0);
  const loaded = useRef({ id: "", times: [] as number[] });

  useEffect(() => {
    let closed = false;
    let timer: ReturnType<typeof setTimeout>;
    const poll = async () => {
      try {
        const response = await api.operator({ action: "camera_frame" });
        if (!("frameId" in response)) throw new Error("画面响应无效");
        if (!closed) setFrame((previous) => previous?.frameId === response.frameId ? previous : response);
      } catch {
        if (!closed) setFrame(undefined);
      }
      // One outstanding request; do not queue stale frames behind a slow backend.
      if (!closed) timer = setTimeout(() => void poll(), 40);
    };
    void poll();
    const measure = setInterval(() => {
      const now = performance.now();
      loaded.current.times = loaded.current.times.filter((time) => now - time < 1000);
      setFps(loaded.current.times.length);
    }, 500);
    return () => { closed = true; clearTimeout(timer); clearInterval(measure); };
  }, [api]);

  const onLoad = () => {
    if (!frame?.frameId || loaded.current.id === frame.frameId) return;
    loaded.current.id = frame.frameId;
    loaded.current.times.push(performance.now());
  };
  return <section className="viewport" aria-labelledby="camera-title">
    <header className="viewport-header">
      <h2 id="camera-title">摄像头</h2>
      <span role="status" aria-label="画面帧率">{frame?.image ? `${fps} FPS` : "未连接"}</span>
    </header>
    <div className="viewport-stage camera-stage">
      {frame?.image ? <img src={frame.image} onLoad={onLoad} alt="所选摄像头实时画面" />
        : <div className="viewport-message" role="status">等待相机画面</div>}
    </div>
  </section>;
}
