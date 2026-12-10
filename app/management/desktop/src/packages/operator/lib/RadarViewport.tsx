import { memo, useId } from "react";
import type { CameraView } from "../../contracts";
import "./radar.css";

// TCP +X is always screen-up: an arm-relative bearing display, not a world map.
// The rectangular viewport clips the rays; its edge is not a measured range.
export const RadarViewport = memo(function RadarViewport({ view }: { view?: CameraView | null }) {
  const id = useId();
  const valid = view?.frame === "gripper_tcp" && view.forwardAxis === "+X"
    && ["measured-focal-estimate", "manual-display"].includes(view.source)
    && [view.leftBearingDeg, view.rightBearingDeg, view.horizontalFovDeg].every(Number.isFinite)
    && view.leftBearingDeg > -89 && view.rightBearingDeg < 89 && view.leftBearingDeg < view.rightBearingDeg;
  const originX = 180 + (view?.originXmm ?? 0) * .36;
  const originY = 180 - (view?.originYmm ?? 0) * .36;
  const left = valid ? originX + originY * Math.tan(view.leftBearingDeg * Math.PI / 180) : originX;
  const right = valid ? originX + originY * Math.tan(view.rightBearingDeg * Math.PI / 180) : originX;
  const sector = `M ${originX} ${originY} L ${left} 0 H ${right} Z`;
  const description = valid
    ? `机械臂末端前向为上；${view.source === "manual-display" ? "配置视角" : "相机视角估算"}：水平 ${view.horizontalFovDeg.toFixed(1)}°${view.verticalFovDeg == null ? "" : `，垂直 ${view.verticalFovDeg.toFixed(1)}°`}`
    : "机械臂末端前向为上；当前相机视角不可用";
  return <div className="radar-viewport" role="img" aria-label={description} title={description}>
    <svg viewBox="0 0 360 360" aria-hidden="true" focusable="false">
      <defs>
        <linearGradient id={`${id}-sector`} gradientUnits="userSpaceOnUse" x1="180" y1="28" x2="180" y2="180">
          <stop offset="0" stopColor="currentColor" stopOpacity=".26" />
          <stop offset="1" stopColor="currentColor" stopOpacity=".04" />
        </linearGradient>
        <clipPath id={`${id}-sector-clip`}><path d={sector} /></clipPath>
        <pattern id={`${id}-grid`} width="36" height="36" patternUnits="userSpaceOnUse">
          <path d="M 36 0 H 0 V 36" fill="none" stroke="currentColor" strokeOpacity=".08" />
        </pattern>
      </defs>
      <rect width="360" height="360" fill={`url(#${id}-grid)`} />
      {valid && <path d={sector} fill={`url(#${id}-sector)`} />}
      {valid && <g clipPath={`url(#${id}-sector-clip)`}>
        <path className="radar-scan" d="M 0 180 H 360" />
      </g>}
      <path className="radar-crosshair" d="M 28 180 H 332 M 180 180 V 332" />
      {valid && <path className="radar-sector-edges" d={`M ${left} 0 L ${originX} ${originY} L ${right} 0`} />}
      <line className="radar-centerline-glow" x1="180" y1="180" x2="180" y2="28" />
      <line className="radar-centerline" x1="180" y1="180" x2="180" y2="28" />
      <path className="radar-origin" d="M 176 180 H 184 M 180 176 V 184" />
    </svg>
  </div>;
});
