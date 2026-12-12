# Public module boundaries

`contracts` owns serializable IPC types. `ui` owns shadcn/ui components and CSS
class composition. `management` owns the station management screen and calls
the injected `ManagerAPI` interface. `operator` owns the camera and read-only
3D robot viewport, and the explicit enable/disable switch. Its private scene implementation loads the canonical URDF,
renders the six joint positions supplied in degrees, and owns WebGL cleanup.
`management` composes the operator screen. The viewport never sends motion commands.

Import another package through files directly inside its root. Subdirectories
are private. The dependency direction is `management → operator → contracts, ui`.
Renderer code never imports Electron or Node.js. Electron may import contracts.

`transport/browser.ts` implements `ManagerAPI` through the local Vite `/api`
proxy. Only the application entry point selects a transport; screens receive
the interface through props. `desktop/runtime/index.ts` is the Node-only public
entry point for backend lifecycle and station environment detection, shared
by Electron and Vite. It may depend on contracts, never renderer implementations.

Electron main owns maximized presentation and its packaged-process wake lock.
Privileged installation, login startup and persistent Linux power policy belong
to `deploy/develop/desktop`, outside the renderer and management API.

Run `npm run lint:boundaries` to enforce entry points, layering and cycles.

`ui/sidebar.tsx` adapts the shadcn Sidebar composition to this always-visible
floating panel. It shares the private `ui/lib/glass.css` material with the public
`ui/card.tsx` component; sidebar layout lives in private `ui/lib/sidebar.css`.
Navigation state remains owned by `management`. The operator screen places two
16:10 viewports above a full-width Card with the power switch on the left.
`ui/switch.tsx` owns the accessible controlled switch, and `ui/notice-dialog.tsx`
owns modal error presentation. The operator owns notice queuing and confirmed
motor state. On mount, the operator sends one `connect` request through
`ManagerAPI.operator`, sharing the attempt across StrictMode effect replays.
Go uses Rust's `observe` command to start the `real-monitor` launcher, which
preserves existing drivers and starts a new driver read-only. It returns fresh
joint feedback without changing motor power. Enable/disable use the same injected
API entry point. Go serializes preparation and power commands, waits for fresh feedback, and
returns confirmed state; disabling never starts station services. Rust owns the
selected workspace's `real-connect` launcher and the existing ROS socket protocol.
The operator's private CAN connection component reads and selects through the
same injected API. Contracts own the serializable inventory. ROS owns device
enumeration, selection persistence and switching guards; Go serializes selection
with other station changes. The renderer never inspects local devices.
`ui/typography.css` registers the locally bundled Cinzel Decorative wordmark
font and LXGW WenKai TC sidebar fonts through a shared public CSS entry.
The rest of the UI uses the system Chinese sans-serif font stack.
Font provenance lives beside each font in `ui/lib/fonts`; OFL licenses live in
`desktop/public/licenses` and are copied into renderer builds.

`scripts/prepare-robot-assets.mjs`, called by the native build, copies visual
assets from `src/robotending_core/robotending_core/arm/assets/B601-DM` into the
ignored `desktop/public/robot` directory. Vite packages these local assets for
both browser and Electron; edit the canonical model rather than these copies.

The private camera component follows the CAN selector and uses CameraState /
VisionState contracts through ManagerAPI. ROS owns V4L2 and the single capture
stream; the operator bridges domain 42 vision data to its domain 43 gateway.
Go serializes camera changes and starts vision through Rust, independently of
arm feedback. YOLO inference stays behind the core vision algorithm interface.

The private `RadarViewport` renders `VisionState.view` from ROS on the right of
the lower card. It uses a tool-relative frame: TCP +X points screen-up, with
camera bearings projected onto TCP XY. ROS owns the measured-focal estimate
and camera mounting basis; Go/Rust forward the existing state response. Missing
or stale camera geometry hides the FOV, leaving the arm-forward reference line.
The FOV boundary is angular; its clipped edge does not represent a measured range.
It has no synthetic obstacles or station commands.

`CalibrationPanel` owns the three location drafts and the inline `RadarEditor`.
The map uses millimetres (±500 mm), screen X = -TCP Y and screen Y = TCP X.
`calibration_begin` captures a stationary horizontal radar reference without
requiring visible Tags. Dragging and angle/distance inputs edit a local draft;
explicit confirmation sends `calibration_save`. ROS stores a manual search point,
then reacquires live Tags after the explicit pickup command aligns/raises/looks
down. Tag-based preview remains available to protocol clients. The operator
persists the base-frame search reference in local MySQL through a private
store adapter. Database I/O runs in a single-worker executor, outside
ROS callbacks. Go validates/serializes writes; Rust only forwards the protocol.
No location capture, configuration or drag action sends a motion command.
`ui/dialog.tsx` provides the native controlled settings dialog; location editing
stays inside the radar. Settings change display FOV only, never motion intrinsics.

`HandlingSettings` renders the Go-owned MySQL speed in the center of the lower
card and saves on Enter. The injected ManagerAPI remains the only renderer I/O
boundary. Go's `internal/handlingconfig` adapter owns settings writes; the
private ROS `HandlingSettings` reader snapshots the same row once before a
handling run. ROS retains ownership of motion validation, timing and motor
commands. This settings path does not invoke Rust/system commands or change
current motion.
