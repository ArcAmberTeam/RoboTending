import { spawnSync } from "node:child_process";
import { copyFileSync, mkdirSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { resolve } from "node:path";
import "./prepare-robot-assets.mjs";

const desktop = fileURLToPath(new URL("..", import.meta.url));
const resources = resolve(desktop, "resources");
mkdirSync(resources, { recursive: true });

function run(command, args, cwd) {
  const result = spawnSync(command, args, { cwd, stdio: "inherit" });
  if (result.error) throw result.error;
  if (result.status !== 0) process.exit(result.status ?? 1);
}

run("go", ["build", "-o", resolve(resources, "rt-manager"), "./cmd/rt-manager"], resolve(desktop, "../server"));
run("cargo", ["build", "--locked", "--release"], resolve(desktop, "../bridge"));
copyFileSync(resolve(desktop, "../bridge/target/release/rt-system-bridge"), resolve(resources, "rt-system-bridge"));
run("cargo", ["build", "--locked", "--release"], resolve(desktop, "../../RT_Cli"));
copyFileSync(resolve(desktop, "../../RT_Cli/target/release/RT_Cli"), resolve(resources, "RT_Cli"));
