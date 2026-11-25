import { useEffect, useRef, useState } from "react";
import { Box, Focus, Grid2X2, Minus, Plus, Square } from "lucide-react";
import type { StockReplay } from "./stockReplay";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

export type Face = { id: string; positions: number[]; indices: number[] };
export type Segment = [[number, number, number], [number, number, number]];
export type ViewportOverlayContext = {
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  canvas: HTMLCanvasElement;
  controls: OrbitControls;
  meshes: THREE.Mesh[];
  draw: () => void;
  fit: () => void;
  setFitObject: (object: THREE.Object3D | null) => void;
};

export function faceGeometry(face: Face) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(face.positions, 3));
  geometry.setIndex(face.indices);
  geometry.computeVertexNormals();
  return geometry;
}

type Props = {
  faces: Face[];
  highlighted: string[];
  colors?: Record<string, number>;
  path: Segment[];
  cameraTools?: boolean;
  replay?: StockReplay;
  onReplayPosition?: (move: number) => void;
  inspectStock?: (
    moves: number,
    operation: string | undefined,
    cursor: number,
  ) => void;
  onPick: (face: string) => void;
  mountOverlay?: (view: ViewportOverlayContext) => () => void;
};

export function Viewport({
  faces,
  highlighted,
  colors,
  path,
  onPick,
  replay,
  onReplayPosition,
  inspectStock,
  cameraTools = false,
  mountOverlay,
}: Props) {
  const host = useRef<HTMLDivElement>(null);
  const [gridVisible, setGridVisible] = useState(true);
  const cameraAction = useRef<
    ((action: "fit" | "iso" | "top" | "in" | "out") => void) | null
  >(null);
  const gridRef = useRef<THREE.GridHelper | null>(null);
  const state = useRef<ViewportOverlayContext & {
    meshes: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>[];
    centerOn: (position: THREE.Vector3) => void;
  } | null>(null);
  const [follow, setFollow] = useState(false);
  const [showCutter, setShowCutter] = useState(true);
  const [showPath, setShowPath] = useState(true);
  const pathVisuals = useRef<THREE.Group | null>(null);
  const cutter = useRef<THREE.Mesh | null>(null);
  const pick = useRef(onPick);
  const renderMove = useRef<((count: number) => void) | null>(null);
  const [position, setPosition] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(1);
  pick.current = onPick;
  const [error, setError] = useState("");
  useEffect(() => {
    const root = host.current!;
    if (!faces.length) return;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true });
      setError("");
    } catch {
      setError("浏览器无法创建三维视口。");
      return;
    }
    root.appendChild(renderer.domElement);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xeff2f4);
    const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 1e6);
    camera.up.set(0, 0, 1);
    const controls = new OrbitControls(camera, renderer.domElement);
    scene.add(new THREE.HemisphereLight(0xffffff, 0x68757c, 2.3));
    const light = new THREE.DirectionalLight(0xffffff, 2.2);
    light.position.set(1, -2, 4);
    scene.add(light);
    const meshes = faces.map((face) => {
      const mesh = new THREE.Mesh(
        faceGeometry(face),
        new THREE.MeshStandardMaterial({
          color: 0x859aaa,
          roughness: 0.68,
          side: THREE.DoubleSide,
        }),
      );
      mesh.name = face.id;
      scene.add(mesh);
      return mesh;
    });
    const box = new THREE.Box3();
    meshes.forEach((mesh) => box.expandByObject(mesh));
    if (replay) {
      const stock = new THREE.BufferAttribute(replay.firstMesh.positions, 3);
      box.union(new THREE.Box3().setFromBufferAttribute(stock));
    }
    const center = box.getCenter(new THREE.Vector3());
    const span = Math.max(box.getSize(new THREE.Vector3()).length(), 1);
    const grid = new THREE.GridHelper(span * 4, 80, 0xafbdc5, 0xc4cfd6);
    grid.rotation.x = Math.PI / 2;
    grid.position.set(center.x, center.y, box.min.z - span * 0.015);
    grid.material.transparent = true;
    grid.material.opacity = 0.47;
    gridRef.current = grid;
    if (cameraTools) scene.add(grid);
    camera.position
      .copy(center)
      .add(
        new THREE.Vector3(1, -1.4, 1).normalize().multiplyScalar(span * 1.7),
      );
    camera.near = span / 10000;
    camera.far = span * 100;
    controls.target.copy(center);
    controls.update();
    const draw = () => renderer.render(scene, camera);
    let fitObject: THREE.Object3D | null = null;
    const fit = () => {
      const bounds = fitObject ? box.clone().expandByObject(fitObject) : box;
      const fitCenter = bounds.getCenter(new THREE.Vector3());
      const fitSpan = Math.max(bounds.getSize(new THREE.Vector3()).length(), 1);
      const direction = camera.position
        .clone()
        .sub(controls.target)
        .normalize();
      const distance =
        (fitSpan / 2 / Math.sin(THREE.MathUtils.degToRad(camera.fov / 2))) *
        Math.max(1, 1 / camera.aspect) *
        (camera.aspect < 1.15 ? 1.12 : 0.93);
      camera.near = fitSpan / 10000;
      camera.far = fitSpan * 100;
      camera.updateProjectionMatrix();
      controls.target.copy(fitCenter);
      camera.position.copy(fitCenter).addScaledVector(direction, distance);
      controls.update();
      draw();
    };
    cameraAction.current = (action) => {
      if (action === "in" || action === "out") {
        camera.position
          .sub(controls.target)
          .multiplyScalar(action === "in" ? 0.8 : 1.25)
          .add(controls.target);
        controls.update();
        draw();
        return;
      }
      if (action === "iso" || action === "top") {
        controls.target.copy(center);
        camera.position
          .copy(center)
          .add(
            action === "iso"
              ? new THREE.Vector3(1, -1.6, 1.1)
              : new THREE.Vector3(0, -0.00001, 1),
          );
      }
      fit();
    };
    let previousAspect = 0;
    const resize = () => {
      const { width, height } = root.getBoundingClientRect();
      if (!width || !height) return;
      renderer.setSize(width, height, false);
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
      if (!previousAspect || previousAspect < 1.15 !== camera.aspect < 1.15)
        fit();
      else draw();
      previousAspect = camera.aspect;
    };
    controls.addEventListener("change", draw);
    const observer = new ResizeObserver(resize);
    observer.observe(root);
    resize();
    let down = new THREE.Vector2();
    const start = (e: PointerEvent) => {
      down.set(e.clientX, e.clientY);
    };
    const end = (e: PointerEvent) => {
      if (
        e.button !== 0 ||
        down.distanceTo(new THREE.Vector2(e.clientX, e.clientY)) > 4
      )
        return;
      const rect = root.getBoundingClientRect();
      const ray = new THREE.Raycaster();
      ray.setFromCamera(
        new THREE.Vector2(
          (2 * (e.clientX - rect.left)) / rect.width - 1,
          1 - (2 * (e.clientY - rect.top)) / rect.height,
        ),
        camera,
      );
      const hit = ray.intersectObjects(meshes)[0];
      if (hit && hit.object.visible) pick.current(hit.object.name);
    };
    renderer.domElement.addEventListener("pointerdown", start);
    renderer.domElement.addEventListener("pointerup", end);
    state.current = {
      scene,
      camera,
      canvas: renderer.domElement,
      controls,
      meshes,
      draw,
      fit,
      setFitObject(object) { fitObject = object; },
      centerOn(position) {
        camera.position.sub(controls.target).add(position);
        controls.target.copy(position);
        controls.update();
      },
    };
    return () => {
      renderer.domElement.removeEventListener("pointerdown", start);
      renderer.domElement.removeEventListener("pointerup", end);
      observer.disconnect();
      controls.dispose();
      meshes.forEach((m) => {
        m.geometry.dispose();
        m.material.dispose();
      });
      cameraAction.current = null;
      gridRef.current = null;
      grid.geometry.dispose();
      grid.material.dispose();
      renderer.dispose();
      renderer.domElement.remove();
      state.current = null;
    };
  }, [faces, cameraTools, replay]);
  useEffect(() => {
    if (state.current && mountOverlay) return mountOverlay(state.current);
  }, [faces, cameraTools, replay, mountOverlay]);
  useEffect(() => {
    if (gridRef.current) {
      gridRef.current.visible = gridVisible;
      state.current?.draw();
    }
  }, [gridVisible, faces, cameraTools, replay]);
  useEffect(() => {
    const view = state.current;
    if (!view) return;
    for (const mesh of view.meshes)
      mesh.material.color.setHex(
        highlighted.includes(mesh.name)
          ? 0x069486
          : (colors?.[mesh.name] ?? 0x859aaa),
      );
    view.draw();
  }, [highlighted, colors, faces, replay]);
  useEffect(() => {
    const view = state.current;
    setPlaying(false);
    const initial = replay ? (replay.startMove ?? 0) : path.length;
    setPosition(initial);
    if (!view || !path.length) return;
    const geometry = new THREE.BufferGeometry().setFromPoints(
      path.flatMap(([a, b]) => [
        new THREE.Vector3(...a),
        new THREE.Vector3(...b),
      ]),
    );
    const line = new THREE.LineSegments(
      geometry,
      new THREE.LineBasicMaterial({ color: 0xd95a17, depthTest: false }),
    );
    line.renderOrder = 1;
    const marker = new THREE.Points(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3()]),
      new THREE.PointsMaterial({
        color: 0xbd3617,
        size: 9,
        sizeAttenuation: false,
        depthTest: false,
      }),
    );
    marker.renderOrder = 2;
    const group = new THREE.Group();
    group.add(line, marker);
    pathVisuals.current = group;
    view.scene.add(group);
    renderMove.current = (count) => {
      geometry.setDrawRange(0, 2 * count);
      marker.position.set(...(count ? path[count - 1][1] : path[0][0]));
      cutter.current?.position.copy(marker.position);
      view.draw();
    };
    renderMove.current(initial);
    return () => {
      renderMove.current = null;
      pathVisuals.current = null;
      view.scene.remove(group);
      marker.geometry.dispose();
      marker.material.dispose();
      geometry.dispose();
      line.material.dispose();
      if (state.current === view) view.draw();
    };
  }, [path, faces, replay]);
  useEffect(() => {
    if (pathVisuals.current) {
      pathVisuals.current.visible = showPath;
      state.current?.draw();
    }
  }, [showPath, path, faces, replay]);
  useEffect(() => {
    if (!path.length || position > path.length) return;
    if (follow) {
      const tip = position ? path[position - 1][1] : path[0][0];
      state.current?.centerOn(new THREE.Vector3(...tip));
    }
    renderMove.current?.(position);
  }, [position, path, faces, follow]);
  const currentFrame = replay?.frames.reduce(
    (last, frame) => (frame.move <= position ? frame : last),
    replay.frames[0],
  );
  const [loaded, setLoaded] = useState<{
    replay: StockReplay;
    frame: StockReplay["frames"][number];
    mesh: StockReplay["firstMesh"];
  } | null>(null);
  const [frameError, setFrameError] = useState("");
  const [retryFrame, setRetryFrame] = useState(0);
  useEffect(() => {
    if (replay) onReplayPosition?.(position);
  }, [position, replay, onReplayPosition]);
  useEffect(() => {
    if (!replay || !currentFrame) {
      setLoaded(null);
      setFrameError("");
      return;
    }
    const controller = new AbortController();
    const signal = controller.signal;
    setFrameError("");
    replay
      .loadFrame(currentFrame, signal)
      .then((mesh) => {
        if (signal.aborted) return;
        setLoaded({ replay, frame: currentFrame, mesh });
        const next = replay.frames[replay.frames.indexOf(currentFrame) + 1];
        if (next) void replay.loadFrame(next, signal).catch(() => {});
      })
      .catch((e) => {
        if (!signal.aborted) {
          setPlaying(false);
          setFrameError(String(e));
        }
      });
    return () => controller.abort();
  }, [replay, currentFrame, retryFrame]);
  const shown = replay && loaded?.replay === replay ? loaded : null;
  const waiting = Boolean(replay && currentFrame !== shown?.frame);
  const operationIndex =
    replay?.operations.findIndex((op) => position <= op.end) ?? -1;
  const operation = replay?.operations[operationIndex];
  const tool = replay?.tools?.find((t) => position <= t.end);
  useEffect(() => {
    const view = state.current;
    if (!view || !showCutter || !tool?.outline.length) return;
    const profile = tool.outline.map(
      ([radius, height]) => new THREE.Vector2(radius, height),
    );
    profile.unshift(new THREE.Vector2(0, profile[0].y));
    profile.push(new THREE.Vector2(0, profile[profile.length - 1].y));
    const mesh = new THREE.Mesh(
      new THREE.LatheGeometry(profile, 32),
      new THREE.MeshStandardMaterial({
        color: 0xbe7b26,
        metalness: 0.38,
        roughness: 0.45,
        side: THREE.DoubleSide,
      }),
    );
    mesh.quaternion.setFromUnitVectors(
      new THREE.Vector3(0, 1, 0),
      new THREE.Vector3(...tool.axis).normalize(),
    );
    const move = Math.min(startPosition.current, path.length);
    mesh.position.set(...(move ? path[move - 1][1] : path[0][0]));
    cutter.current = mesh;
    view.scene.add(mesh);
    view.draw();
    return () => {
      cutter.current = null;
      view.scene.remove(mesh);
      mesh.geometry.dispose();
      mesh.material.dispose();
      if (state.current === view) view.draw();
    };
  }, [tool, path, faces, showCutter]);
  const operationStart =
    operationIndex > 0 ? replay!.operations[operationIndex - 1].end : 0;
  useEffect(() => {
    const view = state.current;
    if (!view || !shown) return;
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute(
      "position",
      new THREE.BufferAttribute(shown.mesh.positions, 3),
    );
    geometry.setIndex(new THREE.BufferAttribute(shown.mesh.indices, 1));
    geometry.computeVertexNormals();
    const mesh = new THREE.Mesh(
      geometry,
      new THREE.MeshStandardMaterial({
        color: 0x8aa69d,
        flatShading: true,
        roughness: 0.7,
        side: THREE.DoubleSide,
      }),
    );
    view.meshes.forEach((m) => {
      m.visible = false;
    });
    view.scene.add(mesh);
    view.draw();
    return () => {
      view.meshes.forEach((m) => {
        m.visible = true;
      });
      view.scene.remove(mesh);
      mesh.material.dispose();
      geometry.dispose();
      if (state.current === view) view.draw();
    };
  }, [shown, faces]);
  useEffect(() => {
    if (!playing || !path.length || waiting) return;
    let previous: number | undefined;
    let handle = 0,
      remainder = 0,
      cursor = startPosition.current;
    const duration = Math.max(1500, Math.min(12000, path.length * 90));
    const frame = (now: number) => {
      const elapsed =
        previous === undefined ? 0 : Math.min(250, Math.max(0, now - previous));
      remainder += (elapsed * speed * path.length) / duration;
      previous = now;
      const count = Math.floor(remainder);
      remainder -= count;
      cursor = Math.min(path.length, cursor + count);
      setPosition(cursor);
      if (cursor < path.length) handle = requestAnimationFrame(frame);
      else setPlaying(false);
    };
    handle = requestAnimationFrame(frame);
    return () => cancelAnimationFrame(handle);
  }, [playing, path, speed, waiting]);
  const startPosition = useRef(0);
  startPosition.current = position;
  const seek = (count: number) => {
    setPlaying(false);
    setPosition(count);
  };
  return (
    <div className="viewport" ref={host}>
      {cameraTools && faces.length > 0 && !error && (
        <div
          className="cameraTools"
          aria-label="视图控制"
          onPointerDown={(e) => e.stopPropagation()}
          onPointerUp={(e) => e.stopPropagation()}
        >
          <button
            title="等轴测视图"
            aria-label="等轴测视图"
            onClick={() => cameraAction.current?.("iso")}
          >
            <Box />
          </button>
          <button
            title="俯视图"
            aria-label="俯视图"
            onClick={() => cameraAction.current?.("top")}
          >
            <Square />
          </button>
          <i />
          <button
            title="放大"
            aria-label="放大"
            onClick={() => cameraAction.current?.("in")}
          >
            <Plus />
          </button>
          <button
            title="缩小"
            aria-label="缩小"
            onClick={() => cameraAction.current?.("out")}
          >
            <Minus />
          </button>
          <button
            title="适应视口"
            aria-label="适应视口"
            onClick={() => cameraAction.current?.("fit")}
          >
            <Focus />
          </button>
          <i />
          <button
            title="显示网格"
            aria-label="显示网格"
            aria-pressed={gridVisible}
            onClick={() => setGridVisible((v) => !v)}
          >
            <Grid2X2 />
          </button>
        </div>
      )}
      {error && <span>{error}</span>}
      {path.length > 0 && !error && (
        <div
          className="replay"
          onPointerDown={(e) => e.stopPropagation()}
          onPointerUp={(e) => e.stopPropagation()}
        >
          <button
            onClick={() => {
              if (position === path.length) {
                startPosition.current = 0;
                setPosition(0);
              }
              setPlaying(!playing);
            }}
          >
            {playing
              ? "暂停"
              : position === path.length
                ? "回放刀路"
                : position === 0
                  ? "开始播放"
                  : "继续播放"}
          </button>
          <button
            aria-pressed={showPath}
            onClick={() => setShowPath((value) => !value)}
          >
            显示刀路
          </button>
          <button
            aria-pressed={follow}
            onClick={() => setFollow((value) => !value)}
          >
            跟随刀尖
          </button>
          {tool?.outline.length ? (
            <button
              aria-pressed={showCutter}
              onClick={() => setShowCutter((value) => !value)}
            >
              显示刀具
            </button>
          ) : null}
          <button disabled={position === 0} onClick={() => seek(position - 1)}>
            上一步
          </button>
          <button
            disabled={position === path.length}
            onClick={() => seek(position + 1)}
          >
            下一步
          </button>
          <select
            aria-label="播放速度"
            value={speed}
            onChange={(e) => setSpeed(+e.target.value)}
          >
            {[0.25, 0.5, 1, 2, 4].map((v) => (
              <option key={v} value={v}>
                {v}×
              </option>
            ))}
          </select>
          <label>
            移动 {position} / {path.length}
            <input
              aria-label="刀路进度"
              type="range"
              min="0"
              max={path.length}
              value={position}
              onChange={(e) => seek(+e.target.value)}
            />
          </label>
          {replay && operation && currentFrame && (
            <div className="replayStatus">
              <label>
                工序
                <select
                  aria-label="回放工序"
                  value={operationIndex}
                  onChange={(e) => {
                    const index = Number(e.target.value);
                    seek(index ? replay.operations[index - 1].end + 1 : 0);
                  }}
                >
                  {replay.operations.map((op, i) => (
                    <option value={i} key={op.id}>
                      {i + 1} · {op.id}
                    </option>
                  ))}
                </select>
              </label>
              <span>
                {shown
                  ? `余料帧 ${shown.frame.move} · ${shown.frame.volume.toFixed(2)} mm³`
                  : frameError ? "余料帧读取失败" : "正在读取余料"}
                {shown?.frame.displaySpacing &&
                  ` · 网格 ${shown.frame.displaySpacing.toFixed(3)} mm`}
                {shown && waiting && !frameError && " · 正在更新"}
              </span>
            </div>
          )}
          {replay && frameError && (
            <span role="alert">
              {frameError}{" "}
              <button onClick={() => setRetryFrame((n) => n + 1)}>
                重试余料帧
              </button>
            </span>
          )}
          {inspectStock && (
            <button
              onClick={() => {
                setPlaying(false);
                inspectStock(
                  position - operationStart,
                  operation?.id,
                  position,
                );
              }}
            >
              查看此步余料
            </button>
          )}
        </div>
      )}
      {!faces.length && <span>暂无可显示的几何网格</span>}
    </div>
  );
}
