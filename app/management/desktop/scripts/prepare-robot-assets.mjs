import { cpSync, mkdirSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { resolve } from "node:path";

// Keep the core model authoritative; generated copies travel with the renderer.
const source = fileURLToPath(new URL("../../../../src/robotending_core/robotending_core/arm/assets/B601-DM/", import.meta.url));
const target = fileURLToPath(new URL("../public/robot/b601-dm/", import.meta.url));
for (const directory of ["urdf", "meshes/visual", "meshes/shared"]) {
  mkdirSync(resolve(target, directory), { recursive: true });
  cpSync(resolve(source, directory), resolve(target, directory), { recursive: true });
}
