import { app, BrowserWindow, dialog, ipcMain, powerSaveBlocker } from "electron";
import { join } from "node:path";
import { pathToFileURL } from "node:url";
import { Backend, stationEnvironment } from "../runtime";
import type { Action, OperatorRequest } from "../src/packages/contracts";

const backend = new Backend();
let quitting = false;
let window: BrowserWindow | undefined;
let powerBlocker: number | undefined;

if (!app.requestSingleInstanceLock()) app.quit();
else {
  app.on("second-instance", () => {
    if (window?.isMinimized()) window.restore();
    window?.show();
    window?.focus();
  });
  app.whenReady().then(async () => {
    if (app.isPackaged) powerBlocker = powerSaveBlocker.start("prevent-display-sleep");
    const resources = app.isPackaged ? join(process.resourcesPath, "station") : join(app.getAppPath(), "resources");
    await backend.start(resources, stationEnvironment(app.getAppPath(), resources, app.isPackaged));
    const page = !app.isPackaged && process.env.ELECTRON_RENDERER_URL
      ? process.env.ELECTRON_RENDERER_URL
      : pathToFileURL(join(__dirname, "../renderer/index.html")).href;
    window = new BrowserWindow({
      width: 1180, height: 820, minWidth: 680, minHeight: 560, show: false,
      title: "RoboTending 管理", backgroundColor: "#edf2f7",
      webPreferences: {
        preload: join(__dirname, "../preload/index.js"),
        contextIsolation: true, sandbox: true, nodeIntegration: false,
      },
    });
    window.once("ready-to-show", () => { window?.maximize(); window?.show(); });
    window.setMenuBarVisibility(false);
    window.webContents.setWindowOpenHandler(() => ({ action: "deny" }));
    window.webContents.on("will-navigate", (event) => event.preventDefault());
    const validateSender = (event: Electron.IpcMainInvokeEvent) => {
      if (event.sender !== window?.webContents || event.senderFrame !== window.webContents.mainFrame ||
        event.senderFrame.url.split("#")[0] !== new URL(page).href.split("#")[0]) throw new Error("Invalid IPC sender");
    };
    ipcMain.handle("manager:status", (event) => { validateSender(event); return backend.status(); });
    ipcMain.handle("manager:execute", (event, action: unknown) => {
      validateSender(event);
      if (!["start", "restart", "stop"].includes(String(action))) throw new Error("Unsupported action");
      return backend.execute(action as Action);
    });
    ipcMain.handle("manager:operator", (event, request: OperatorRequest) => {
      validateSender(event);
      if (!request || typeof request !== "object" || JSON.stringify(request).length > 4096) throw new Error("Invalid operator request");
      return backend.operator(request);
    });
    await window.loadURL(page);
  }).catch((error: Error) => {
    dialog.showErrorBox("管理端启动失败", error.message);
    app.quit();
  });
  app.on("window-all-closed", () => app.quit());
  process.on("SIGTERM", () => app.quit());
  app.on("will-quit", () => {
    if (powerBlocker !== undefined) powerSaveBlocker.stop(powerBlocker);
  });
  app.on("before-quit", (event) => {
    if (quitting) return;
    event.preventDefault();
    quitting = true;
    void backend.stop().finally(() => app.quit());
  });
}
