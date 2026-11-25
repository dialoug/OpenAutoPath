import { useCallback, useEffect, useRef, useState } from "react";
import {
  DoubleSide, Group, Matrix4, Mesh, MeshStandardMaterial, MathUtils, Plane,
  Raycaster, Vector2, Vector3,
} from "three";
import { faceGeometry, Viewport, type Face, type ViewportOverlayContext } from "./Viewport";
import { artifact, json, type Definition, type Fixture, type Job, type Vector } from "./workspace";

type Setup = Definition["setups"][number];
type Axis = keyof Vector;
type PositionedFixture = Fixture & { instance_id: string };
type Position = { id: string; translation: Vector };
type Visual = { group: Group; faces: Face[] };
type Props = {
  faces: Face[];
  setup: Setup;
  fixtures: Fixture[];
  assets: Job[];
  draftId?: string;
  onTranslate: (id: string, translation: Vector) => void;
};

const lockedAxes = { XY: "z", XZ: "y", YZ: "x" } as const;
const vector = ({ x, y, z }: Vector) => new Vector3(x, y, z);
const empty: [] = [];
const ignorePick = () => {};

type Interaction = {
  axis: Axis;
  draftId?: string;
  select: (id: string) => void;
  measure: (position: Position | null) => void;
  move: Props["onTranslate"];
};

function mountFixtures(view: ViewportOverlayContext, interaction: { current: Interaction }) {
  const { canvas, camera, controls, meshes, scene, draw, fit, setFitObject } = view;
  const root = new Group();
  root.matrixAutoUpdate = false;
  scene.add(root);
  setFitObject(root);
  const visuals = new Map<string, Visual>();
  const material = new MeshStandardMaterial({ color: 0xb56424, roughness: 0.68, side: DoubleSide });
  const setupFromWorld = new Matrix4();
  const ray = new Raycaster();
  let drag: {
    id: string;
    pointerId: number;
    axis: Axis;
    group: Group;
    plane: Plane;
    localHit: Vector3;
    start: Vector3;
    pointerStart: Vector2;
    orbitEnabled: boolean;
  } | null = null;

  function setRay(event: PointerEvent) {
    const bounds = canvas.getBoundingClientRect();
    ray.setFromCamera(new Vector2(
      2 * (event.clientX - bounds.left) / bounds.width - 1,
      1 - 2 * (event.clientY - bounds.top) / bounds.height,
    ), camera);
  }
  function start(event: PointerEvent) {
    if (drag || event.button !== 0 || canvas.closest("fieldset")?.disabled) return;
    setRay(event);
    const hit = ray.intersectObjects(root.children, true)[0];
    if (!hit) return;
    const part = ray.intersectObjects(meshes)[0];
    if (part && part.distance < hit.distance - 1e-5) return;
    const group = hit.object.parent as Group;
    const { axis, draftId, select } = interaction.current;
    if (draftId && draftId !== group.name) return;
    const normal = new Vector3();
    normal[axis] = 1;
    normal.transformDirection(root.matrix);
    if (Math.abs(normal.dot(ray.ray.direction)) < 0.025) return;

    event.preventDefault();
    event.stopImmediatePropagation();
    canvas.setPointerCapture(event.pointerId);
    drag = {
      id: group.name,
      pointerId: event.pointerId,
      axis,
      group,
      plane: new Plane().setFromNormalAndCoplanarPoint(normal, hit.point),
      localHit: hit.point.clone().applyMatrix4(setupFromWorld),
      start: group.position.clone(),
      pointerStart: new Vector2(event.clientX, event.clientY),
      orbitEnabled: controls.enabled,
    };
    controls.enabled = false;
    canvas.style.cursor = "grabbing";
    select(group.name);
  }
  function move(event: PointerEvent) {
    if (!drag || event.pointerId !== drag.pointerId) return;
    event.stopImmediatePropagation();
    setRay(event);
    if (Math.abs(drag.plane.normal.dot(ray.ray.direction)) < 0.025) return;
    const world = ray.ray.intersectPlane(drag.plane, new Vector3());
    if (!world) return;
    const next = world.applyMatrix4(setupFromWorld).sub(drag.localHit).add(drag.start);
    if (!Number.isFinite(next.lengthSq())) return;
    next[drag.axis] = drag.start[drag.axis];
    drag.group.position.copy(next);
    interaction.current.measure({
      id: drag.id,
      translation: { x: next.x, y: next.y, z: next.z },
    });
    draw();
  }
  function finish(event: PointerEvent, commit: boolean) {
    if (!drag || event.pointerId !== drag.pointerId) return;
    const active = drag;
    drag = null;
    event.stopImmediatePropagation();
    controls.enabled = active.orbitEnabled;
    if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
    canvas.style.cursor = "";
    interaction.current.measure(null);
    const distance = active.pointerStart.distanceTo(new Vector2(event.clientX, event.clientY));
    if (commit && distance >= 2 && active.group.position.distanceToSquared(active.start) > 1e-10) {
      const round = (value: number) => Math.round(value * 1000) / 1000;
      const { x, y, z } = active.group.position;
      const translation = { x: round(x), y: round(y), z: round(z) };
      translation[active.axis] = active.start[active.axis];
      active.group.position.set(translation.x, translation.y, translation.z);
      if (!active.group.position.equals(active.start))
        interaction.current.move(active.id, translation);
    } else {
      active.group.position.copy(active.start);
    }
    draw();
  }
  const release = (event: PointerEvent) => finish(event, true);
  const cancel = (event: PointerEvent) => finish(event, false);
  canvas.addEventListener("pointerdown", start, true);
  canvas.addEventListener("pointermove", move, true);
  canvas.addEventListener("pointerup", release, true);
  canvas.addEventListener("pointercancel", cancel, true);
  canvas.addEventListener("lostpointercapture", cancel, true);

  function remove(id: string, visual: Visual) {
    for (const child of visual.group.children) (child as Mesh).geometry.dispose();
    visual.group.removeFromParent();
    visuals.delete(id);
  }
  return {
    update(setup: Setup, entries: { fixture: PositionedFixture; faces: Face[] }[]) {
      root.matrix.makeBasis(vector(setup.x_axis), vector(setup.y_axis), vector(setup.z_axis))
        .setPosition(vector(setup.origin));
      root.matrixWorldNeedsUpdate = true;
      setupFromWorld.copy(root.matrix).invert();
      const ids = new Set(entries.map(({ fixture }) => fixture.instance_id));
      let geometryChanged = false;
      for (const [id, visual] of visuals) {
        if (!ids.has(id)) {
          remove(id, visual);
          geometryChanged = true;
        }
      }
      for (const { fixture, faces } of entries) {
        const id = fixture.instance_id;
        let visual = visuals.get(id);
        if (visual?.faces !== faces) {
          if (visual) remove(id, visual);
          const group = new Group();
          group.name = id;
          for (const face of faces) group.add(new Mesh(faceGeometry(face), material));
          root.add(group);
          visual = { group, faces };
          visuals.set(id, visual);
          geometryChanged = true;
        }
        if (drag?.id === id) continue;
        const { x, y, z } = fixture.rotation_deg;
        const rad = MathUtils.degToRad;
        visual.group.position.copy(vector(fixture.translation));
        visual.group.rotation.set(rad(x), rad(y), rad(z), "ZYX");
      }
      if (geometryChanged) fit();
      draw();
    },
    dispose() {
      canvas.removeEventListener("pointerdown", start, true);
      canvas.removeEventListener("pointermove", move, true);
      canvas.removeEventListener("pointerup", release, true);
      canvas.removeEventListener("pointercancel", cancel, true);
      canvas.removeEventListener("lostpointercapture", cancel, true);
      if (drag) controls.enabled = drag.orbitEnabled;
      for (const [id, visual] of visuals) remove(id, visual);
      material.dispose();
      root.removeFromParent();
      setFitObject(null);
      if (canvas.isConnected) draw();
    },
  };
}

export function FixturePreview({ faces, setup, fixtures, assets, draftId, onTranslate }: Props) {
  const ids = [...new Set(fixtures.map((fixture) =>
    assets.find((asset) => asset.sourceHash === fixture.source_fingerprint)?.id)
    .filter((id): id is string => !!id))].sort().join(",");
  const [loaded, setLoaded] = useState<Record<string, Face[]>>({});
  const [error, setError] = useState("");
  const [plane, setPlane] = useState<keyof typeof lockedAxes>("XY");
  const [picked, setPicked] = useState("");
  const [moving, setMoving] = useState<Position | null>(null);
  const interaction = useRef<Interaction>({
    axis: "z", draftId, select: setPicked, measure: setMoving, move: onTranslate,
  });
  interaction.current = {
    axis: lockedAxes[plane], draftId, select: setPicked, measure: setMoving, move: onTranslate,
  };
  const overlay = useRef<ReturnType<typeof mountFixtures> | null>(null);
  const mountOverlay = useCallback((view: ViewportOverlayContext) => {
    const mounted = mountFixtures(view, interaction);
    overlay.current = mounted;
    return () => {
      mounted.dispose();
      overlay.current = null;
    };
  }, []);

  useEffect(() => {
    const controller = new AbortController();
    setError("");
    const requested = ids.split(",").filter(Boolean);
    void Promise.all(requested.map(async (id) =>
      [id, await json<Face[]>(artifact(id, "mesh.json"), { signal: controller.signal })] as const,
    )).then((meshes) => {
      if (!controller.signal.aborted) setLoaded(Object.fromEntries(meshes));
    }).catch((reason) => {
      if (!controller.signal.aborted) setError(String(reason));
    });
    return () => controller.abort();
  }, [ids]);

  useEffect(() => {
    const entries = fixtures.flatMap((fixture) => {
      const asset = assets.find((item) => item.sourceHash === fixture.source_fingerprint);
      if (!asset || !fixture.instance_id || !loaded[asset.id]?.length) return [];
      return [{ fixture: { ...fixture, instance_id: fixture.instance_id }, faces: loaded[asset.id] }];
    });
    overlay.current?.update(setup, entries);
  }, [faces, setup, fixtures, assets, loaded]);

  const selected = fixtures.find((item) => item.instance_id === (draftId ?? picked)) ?? fixtures[0];
  const translation = moving && moving.id === selected?.instance_id ? moving.translation : selected?.translation;
  const missing = fixtures.filter((fixture) => !assets.some((asset) =>
    asset.sourceHash === fixture.source_fingerprint));
  return (
    <div className="fixturePreview">
      <div className="fixturePlacementTools">
        <label>
          拖动平面
          <select value={plane} onChange={(event) => setPlane(event.target.value as keyof typeof lockedAxes)}>
            <option value="XY">XY（保持 Z 高度）</option>
            <option value="XZ">XZ（可调 Z 高度）</option>
            <option value="YZ">YZ（可调 Z 高度）</option>
          </select>
        </label>
        {translation && (
          <output aria-label="夹具位移">
            {selected?.source_path} · X {translation.x.toFixed(3)} · Y {translation.y.toFixed(3)} · Z {translation.z.toFixed(3)} mm
          </output>
        )}
      </div>
      <p>拖动橙色夹具，空白处可旋转视图。</p>
      {missing.map((fixture) => <p key={fixture.instance_id}>请重新上传 {fixture.source_path} 以预览。</p>)}
      {error && <p role="alert">{error}</p>}
      <div className="fixtureViewport">
        <Viewport faces={faces} highlighted={empty} path={empty}
          onPick={ignorePick} cameraTools mountOverlay={mountOverlay} />
      </div>
    </div>
  );
}
