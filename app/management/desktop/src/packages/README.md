# Public module boundaries

`contracts` owns serializable IPC types. `ui` owns shadcn/ui components and CSS
class composition. `management` owns the station management screen and calls
the injected `ManagerAPI` interface. `operator` owns the camera and read-only
3D robot viewport. Its private scene implementation loads the canonical URDF,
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
floating panel. Its glass material and responsive layout live in private
`ui/lib/sidebar.css`. Navigation state remains owned by `management`.
`ui/typography.css` registers the locally bundled Cinzel Decorative wordmark
font and LXGW WenKai TC sidebar fonts through a shared public CSS entry.
The rest of the UI uses the system Chinese sans-serif font stack.
Font provenance lives beside each font in `ui/lib/fonts`; OFL licenses live in
`desktop/public/licenses` and are copied into renderer builds.

`scripts/prepare-robot-assets.mjs`, called by the native build, copies visual
assets from `src/robotending_core/robotending_core/arm/assets/B601-DM` into the
ignored `desktop/public/robot` directory. Vite packages these local assets for
both browser and Electron; edit the canonical model rather than these copies.
