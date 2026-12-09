import { Mesh, type Object3D, type Material, type BufferGeometry } from "three";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import URDFLoader from "urdf-loader";

// XHR supports packaged Electron file:// assets as well as browser dev URLs.
function readAsset(url: string, binary: boolean, signal: AbortSignal): Promise<string | ArrayBuffer> {
  return new Promise((resolve, reject) => {
    const request = new XMLHttpRequest();
    const abort = () => request.abort();
    const fail = () => reject(new Error("机械臂模型资源读取失败"));
    request.open("GET", url);
    request.responseType = binary ? "arraybuffer" : "text";
    request.timeout = 30_000;
    request.onload = () => {
      if ((request.status >= 200 && request.status < 300) || (request.status === 0 && url.startsWith("file:"))) resolve(request.response);
      else fail();
    };
    request.onerror = fail;
    request.ontimeout = fail;
    request.onabort = () => reject(new DOMException("Model load cancelled", "AbortError"));
    request.onloadend = () => signal.removeEventListener("abort", abort);
    if (signal.aborted) { reject(new DOMException("Model load cancelled", "AbortError")); return; }
    signal.addEventListener("abort", abort, { once: true });
    request.send();
  });
}

export function disposeObject(root: Object3D) {
  const geometries = new Set<BufferGeometry>();
  const materials = new Set<Material>();
  root.traverse((object) => {
    if (!(object instanceof Mesh)) return;
    geometries.add(object.geometry);
    for (const material of Array.isArray(object.material) ? object.material : [object.material]) materials.add(material);
  });
  geometries.forEach((geometry) => geometry.dispose());
  materials.forEach((material) => material.dispose());
}

export async function loadRobot(signal: AbortSignal) {
  const url = new URL("./robot/b601-dm/urdf/ReBot_Arm_DM.urdf", document.baseURI);
  const xml = await readAsset(url.href, false, signal) as string;
  if (signal.aborted) throw new DOMException("Model load cancelled", "AbortError");
  const loader = new URDFLoader();
  const stl = new STLLoader();
  const pending: Promise<void>[] = [];
  loader.workingPath = new URL(".", url).href;
  loader.parseCollision = false;
  loader.loadMeshCb = (path, _manager, material, complete) => {
    pending.push(readAsset(path, true, signal).then((buffer) => {
      if (signal.aborted) throw new DOMException("Model load cancelled", "AbortError");
      const mesh = new Mesh(stl.parse(buffer as ArrayBuffer), material);
      mesh.castShadow = mesh.receiveShadow = true;
      complete(mesh);
    }));
  };
  const robot = loader.parse(xml);
  const results = await Promise.allSettled(pending);
  if (signal.aborted || results.some((result) => result.status === "rejected") || pending.length === 0) {
    disposeObject(robot);
    throw new Error("机械臂模型加载失败，请重新加载页面");
  }
  for (let index = 1; index <= 6; index++) {
    // Render measured positions exactly; a viewer must not clamp telemetry.
    robot.joints[`joint${index}`].ignoreLimits = true;
  }
  return robot;
}
