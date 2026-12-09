import { contextBridge, ipcRenderer } from "electron";
import type { ManagerAPI } from "../src/packages/contracts";

const manager: ManagerAPI = {
  status: () => ipcRenderer.invoke("manager:status"),
  execute: (action) => ipcRenderer.invoke("manager:execute", action),
  operator: (request) => ipcRenderer.invoke("manager:operator", request),
};
contextBridge.exposeInMainWorld("manager", manager);
