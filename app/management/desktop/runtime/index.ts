import { spawn, type ChildProcess } from "node:child_process";
import { randomBytes } from "node:crypto";
import { createInterface } from "node:readline";
import { existsSync } from "node:fs";
import { homedir } from "node:os";
import { join, resolve } from "node:path";
import type { Action, ActionResult, ManagerAPI, OperatorRequest, OperatorState, StationStatus } from "../src/packages/contracts";

export function stationEnvironment(appPath: string, resources: string, installed = false): NodeJS.ProcessEnv {
  const environment = { ...process.env };
  environment.RT_CLI_BIN ??= existsSync("/usr/bin/rt") ? "/usr/bin/rt" : join(resources, "RT_Cli");
  environment.ROBOTENDING_LEGACY_WORKSPACE ??= [
    ...(installed ? ["/opt/robotending/share/robotending/launchers"] : []),
    resolve(appPath, "../../../rebotarm_ros2_mvp"),
    join(homedir(), "Desktop/RoboTending/rebotarm_ros2_mvp"),
    join(homedir(), "RoboTending/rebotarm_ros2_mvp"),
    join(homedir(), "rebotarm_ros2_mvp"),
    "/opt/robotending/share/robotending/launchers",
  ].find((path) => existsSync(join(path, "desktop-control.sh")));
  return environment;
}

export class Backend implements ManagerAPI {
  private process?: ChildProcess;
  private address = "";
  private token = randomBytes(32).toString("hex");
  private failure = "后端尚未就绪";

  async start(resources: string, environment: NodeJS.ProcessEnv): Promise<void> {
    const child = spawn(join(resources, "rt-manager"), ["--bridge", join(resources, "rt-system-bridge")], {
      env: { ...environment, RT_MANAGER_TOKEN: this.token },
      stdio: ["ignore", "pipe", "pipe"],
    });
    this.process = child;
    child.stderr?.on("data", (data: Buffer) => console.error(data.toString()));
    child.on("exit", (code) => {
      this.address = "";
      this.failure = `管理后端已退出 (${code ?? "signal"})，请重新打开管理端`;
    });
    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => {
        child.kill("SIGTERM");
        reject(new Error("管理后端启动超时"));
      }, 10_000);
      const lines = createInterface({ input: child.stdout! });
      const fail = (error: Error) => {
        clearTimeout(timer);
        lines.close();
        reject(error);
      };
      child.once("error", fail);
      child.once("exit", () => fail(new Error(this.failure)));
      lines.once("line", (line) => {
        clearTimeout(timer);
        lines.close();
        try {
          const { address } = JSON.parse(line) as { address: string };
          const url = new URL(address);
          if (url.hostname !== "127.0.0.1" || url.protocol !== "http:") throw new Error("Invalid backend address");
          this.address = url.origin;
          resolve();
        } catch (error) {
          child.kill("SIGTERM");
          reject(error);
        }
      });
    });
  }

  async stop(): Promise<void> {
    const child = this.process;
    if (!child?.pid || child.exitCode !== null || child.signalCode !== null) return;
    try { await this.operator({ action: "detach" }); } catch { /* ROS may already be offline. */ }
    await new Promise<void>((resolve) => {
      child.once("exit", () => resolve());
      child.kill("SIGTERM");
    });
  }

  proxyOptions(): { target: string; headers: Record<string, string> } {
    if (!this.address) throw new Error(this.failure);
    return { target: this.address, headers: { Authorization: `Bearer ${this.token}` } };
  }

  private async request<T>(path: string, method = "GET", body?: string): Promise<T> {
    if (!this.address) throw new Error(this.failure);
    const response = await fetch(this.address + path, {
      method,
      headers: { Authorization: `Bearer ${this.token}`, "Content-Type": "application/json" },
      body,
      signal: AbortSignal.timeout(100_000),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error ?? `管理请求失败 (${response.status})`);
    return result as T;
  }

  status(): Promise<StationStatus> { return this.request("/v1/status"); }
  execute(action: Action): Promise<ActionResult> { return this.request(`/v1/actions/${action}`, "POST"); }
  operator(request: OperatorRequest): Promise<OperatorState | { accepted: boolean }> {
    return this.request("/v1/operator", "POST", JSON.stringify(request));
  }
}
