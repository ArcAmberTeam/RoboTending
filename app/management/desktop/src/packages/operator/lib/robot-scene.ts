import {
  ACESFilmicToneMapping, Box3, Color, DirectionalLight, Fog, GridHelper,
  HemisphereLight, MathUtils, Mesh, MeshStandardMaterial, PerspectiveCamera,
  PlaneGeometry, Scene, Vector3, WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import type { URDFRobot } from "urdf-loader";
import { disposeObject, loadRobot } from "./robot-model";

export function createRobotScene(host: HTMLDivElement, report: (error?: string) => void) {
  const renderer = new WebGLRenderer({ antialias: true, alpha: false });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.35;
  renderer.shadowMap.enabled = true;
  const canvas = renderer.domElement;
  canvas.tabIndex = 0;
  canvas.setAttribute("aria-label", "机械臂三维视图，可拖动旋转、滚轮缩放，Home 键重置视角");
  host.append(canvas);

  const scene = new Scene();
  scene.background = new Color("#171d25");
  scene.fog = new Fog("#171d25", 2.8, 6);
  const camera = new PerspectiveCamera(36, 1, 0.01, 20);
  camera.up.set(0, 0, 1);
  camera.position.set(1, -1.2, 0.8);
  const controls = new OrbitControls(camera, canvas);
  controls.target.set(0, 0, 0.24);
  controls.minDistance = 0.25;
  controls.maxDistance = 4;
  controls.maxPolarAngle = Math.PI * 0.49;
  controls.enableDamping = false;
  controls.listenToKeyEvents(canvas);
  controls.update();

  const fill = new HemisphereLight(0xe4edff, 0x46505d, 2.8);
  fill.position.set(0, 0, 1);
  scene.add(fill);
  const key = new DirectionalLight(0xffffff, 3.5);
  key.position.set(0.7, -0.8, 1.6);
  key.castShadow = true;
  key.shadow.mapSize.set(1024, 1024);
  Object.assign(key.shadow.camera, { left: -0.8, right: 0.8, top: 0.8, bottom: -0.8, near: 0.1, far: 4 });
  key.shadow.bias = -0.00015;
  key.shadow.normalBias = 0.002;
  scene.add(key);
  const rim = new DirectionalLight(0xc7dcff, 2);
  rim.position.set(-1, 0.6, 0.9);
  scene.add(rim);

  const floor = new Mesh(new PlaneGeometry(12, 12), new MeshStandardMaterial({ color: 0x303944, roughness: 1 }));
  floor.position.z = -0.003;
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new GridHelper(6, 60, 0x6a7787, 0x444e5b);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -0.002;
  scene.add(grid);

  let disposed = false;
  let robot: URDFRobot | undefined;
  let positions: readonly number[] = [0, -60, -90, 30, 45, 0];
  const controller = new AbortController();
  const render = () => { if (!disposed) renderer.render(scene, camera); };
  const updatePose = () => {
    positions.forEach((degrees, index) => robot?.setJointValue(`joint${index + 1}`, MathUtils.degToRad(degrees)));
  };
  const resetView = () => {
    if (!robot) return;
    const bounds = new Box3().setFromObject(robot);
    const center = bounds.getCenter(new Vector3());
    const size = bounds.getSize(new Vector3());
    const verticalFov = MathUtils.degToRad(camera.fov);
    const horizontalFov = 2 * Math.atan(Math.tan(verticalFov / 2) * camera.aspect);
    const distance = size.length() * 0.6 / Math.sin(Math.min(verticalFov, horizontalFov) / 2);
    controls.target.copy(center);
    camera.position.copy(center).add(new Vector3(1, -1.4, 0.8).normalize().multiplyScalar(distance));
    controls.update();
    render();
  };
  const resize = () => {
    const { width, height } = host.getBoundingClientRect();
    if (width <= 0 || height <= 0) return;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    render();
  };
  const observer = new ResizeObserver(resize);
  observer.observe(host);
  controls.addEventListener("change", render);
  const keyboard = (event: KeyboardEvent) => {
    if (event.key === "Home") { event.preventDefault(); resetView(); }
    if (["+", "=", "-"].includes(event.key)) {
      event.preventDefault();
      const offset = camera.position.clone().sub(controls.target);
      offset.setLength(MathUtils.clamp(offset.length() * (event.key === "-" ? 1.15 : 1 / 1.15), controls.minDistance, controls.maxDistance));
      camera.position.copy(controls.target).add(offset);
      controls.update();
    }
  };
  const contextLost = (event: Event) => {
    event.preventDefault();
    report("三维渲染连接中断，请重新加载页面");
  };
  canvas.addEventListener("keydown", keyboard);
  canvas.addEventListener("webglcontextlost", contextLost);
  resize();
  void loadRobot(controller.signal).then((loaded) => {
    if (disposed) { disposeObject(loaded); return; }
    robot = loaded;
    scene.add(robot);
    updatePose();
    resetView();
    report();
  }).catch((error: unknown) => {
    if (!disposed) report(error instanceof Error ? error.message : "机械臂模型加载失败");
  });

  return {
    resetView,
    setJoints(joints: readonly (number | null)[] | undefined, feedback: boolean) {
      if (!feedback || !joints || joints.length !== 6 || !joints.every((value) => typeof value === "number" && Number.isFinite(value))) return;
      positions = joints as readonly number[];
      updatePose();
      render();
    },
    dispose() {
      disposed = true;
      controller.abort();
      observer.disconnect();
      controls.removeEventListener("change", render);
      controls.dispose();
      canvas.removeEventListener("keydown", keyboard);
      canvas.removeEventListener("webglcontextlost", contextLost);
      disposeObject(scene);
      grid.geometry.dispose();
      for (const material of Array.isArray(grid.material) ? grid.material : [grid.material]) material.dispose();
      key.shadow.dispose();
      renderer.dispose();
      canvas.remove();
    },
  };
}
