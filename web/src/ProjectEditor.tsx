import { useState } from "react";
import { families, type Family, type Fixture, type Project, type Job, type Vector } from "./workspace";
import type { Face } from "./Viewport";
import { FixturePreview } from "./FixturePreview";
import type { Cutter } from "./PlanningForm";
import { MachiningParameters } from "./MachiningParameters";
import { MillingToolPicker } from "./MillingToolPicker";
type Props = {
  view: "operations" | "setup";
  setupDirection: string;
  setupFace?: number;
  createSetup: () => void;
  cutters: Cutter[];
  value: Project;
  change: (doc: Project) => void;
  generated: Job[];
  append: (id: string) => void;
  assets: Job[];
  faces: Face[];
  bindStock: (id: string | File) => void;
  loadFixture: (asset: string | File) => Promise<Job | undefined>;
  simulate: (id: string, replay?: boolean) => void;
  confirmSetups: (ids: string[]) => void;
  rebuild: (id: string, tool?: string) => void;
};
export function ProjectEditor({
  value,
  view,
  setupDirection,
  setupFace,
  createSetup,
  change,
  generated,
  cutters,
  append,
  rebuild,
  simulate,
  assets,
  faces,
  bindStock,
  loadFixture,
  confirmSetups,
}: Props) {
  const [appendID, setAppendID] = useState("");
  const [changing, setChanging] = useState("");
  const [replacement, setReplacement] = useState("");
  const [previewSetup, setPreviewSetup] = useState("");
  const [fixtureDraft, setFixtureDraft] = useState<Fixture | null>(null);
  const def = value.job;
  function edit(fn: (d: Project["job"]) => void) {
    const next = structuredClone(value);
    fn(next.job);
    change(next);
  }
  function changeFixture(index: number, change: (model: Fixture) => void) {
    edit((d) => {
      const fixture = d.collision_scene!.models[index];
      change(fixture);
      const setup = d.setups.find((item) => item.id === fixture.setup_id);
      if (setup) setup.confirmation.confirmed = false;
    });
  }
  function removeFixture(index: number) {
    edit((d) => {
      const [fixture] = d.collision_scene!.models.splice(index, 1);
      const setup = d.setups.find((item) => item.id === fixture.setup_id);
      if (setup) setup.confirmation.confirmed = false;
    });
  }
  async function prepareFixture(setupId: string, asset: string | File) {
    const file = await loadFixture(asset);
    if (!file?.sourceHash) return;
    const instanceId = Array.from(crypto.getRandomValues(new Uint8Array(16)),
      (byte) => byte.toString(16).padStart(2, "0")).join("");
    setFixtureDraft({
      instance_id: instanceId,
      setup_id: setupId,
      source_path: file.name || "fixture.step",
      source_fingerprint: file.sourceHash,
      role: 1,
      translation: { x: 0, y: 0, z: 0 },
      rotation_deg: { x: 0, y: 0, z: 0 },
    });
    setPreviewSetup(setupId);
  }
  function addFixture() {
    if (!fixtureDraft) return;
    edit((d) => {
      const setup = d.setups.find((item) => item.id === fixtureDraft.setup_id);
      if (!setup) return;
      const scene = d.collision_scene ??= { confirmed: false, models: [] };
      scene.models.push(fixtureDraft);
      setup.confirmation.confirmed = false;
    });
    setFixtureDraft(null);
  }
  function translateFixture(id: string, translation: Vector) {
    if (fixtureDraft?.instance_id === id) {
      setFixtureDraft({ ...fixtureDraft, translation });
      return;
    }
    const index = def.collision_scene?.models.findIndex((fixture) => fixture.instance_id === id) ?? -1;
    if (index >= 0) changeFixture(index, (fixture) => { fixture.translation = translation; });
  }
  const fixtureRows = (def.collision_scene?.models ?? []).map((fixture, index) => ({ fixture, index }));
  const setups = def.setups.filter(s => s.face === setupFace);
  const ordered = (Object.keys(families) as Family[])
    .flatMap((family) => def[family].map((op) => ({ family, op })))
    .filter(({op}) => setups.some(s => s.id === op.setup_id))
    .sort((a, b) => a.op.sequence - b.op.sequence);
  function move(i: number, j: number) {
    if (!ordered[j]) return;
    edit((d) => {
      const left = ordered[i],
        right = ordered[j];
      d[left.family].find((o) => o.id === left.op.id)!.sequence =
        right.op.sequence;
      d[right.family].find((o) => o.id === right.op.id)!.sequence =
        left.op.sequence;
    });
  }
  return (
    <>
      <section hidden={view !== "setup"} className="setupSection">
        <h3>项目与毛坯</h3>
        <label>
          项目名称
          <input
            value={def.name}
            onChange={(e) =>
              edit((d) => {
                d.name = e.target.value;
              })
            }
          />
        </label>
        <p>零件　{def.part.source_path}</p>
        <label>
          毛坯来源
          <select
            value={def.stock.source_kind}
            onChange={(e) =>
              edit((d) => {
                d.stock.source_kind = +e.target.value;
                d.stock.source_path = "";
                d.stock.source_fingerprint = "";
              })
            }
          >
            <option value={0}>各零件包围盒</option>
            <option value={1}>整体包围盒</option>
            {def.stock.source_kind === 2 && (
              <option value={2}>外部 STEP 毛坯</option>
            )}
          </select>
        </label>
        <details className="setupRow">
          <summary>
            外部 STEP 毛坯
            {def.stock.source_kind === 2 ? " · " + def.stock.source_path : ""}
          </summary>
          <label>
            已上传的毛坯
            <select
              value=""
              onChange={(e) => {
                if (e.target.value) bindStock(e.target.value);
              }}
            >
              <option value="">选择 STEP 并绑定毛坯</option>
              {assets.map((m) => (
                <option key={m.id} value={m.id}>
                  {m.name} · {m.id.slice(0, 6)}
                </option>
              ))}
            </select>
          </label>
          <label className="upload">
            上传并绑定毛坯
            <input
              type="file"
              accept=".stp,.step"
              onChange={(e) => {
                const f = e.target.files?.[0];
                e.target.value = "";
                if (f) bindStock(f);
              }}
            />
          </label>
        </details>
        <div className="docGrid">
          {(["margin_x", "margin_y", "margin_z"] as const).map((k, i) => (
            <label key={k}>
              毛坯余量 {"XYZ"[i]} (mm)
              <input
                type="number"
                min="0"
                step="any"
                disabled={def.stock.source_kind === 2}
                value={def.stock[k]}
                onChange={(e) =>
                  edit((d) => {
                    d.stock[k] = +e.target.value;
                  })
                }
              />
            </label>
          ))}
        </div>
        {!setups.length && <button disabled={setupFace === undefined} onClick={createSetup}>建立 {setupDirection} 装夹并设置夹具</button>}
        {(def.setups.length > 0 || fixtureRows.length > 0) && (
          <section>
            <h3>装夹与工件坐标</h3>
            {fixtureRows.filter(({ fixture }) => !fixture.setup_id).map(({ fixture, index }) => (
              <div className="setupRow" key={index}>
                <p>历史碰撞模型 {fixture.source_path} 尚未绑定装夹。移除后可以在对应装夹中重新选择 STEP。</p>
                <button type="button" onClick={() => removeFixture(index)}>移除历史引用</button>
              </div>
            ))}
            {setups.map((s) => {
              const fixtures = fixtureRows.filter(({ fixture }) => fixture.setup_id === s.id);
              const draft = fixtureDraft?.setup_id === s.id ? fixtureDraft : null;
              const previewFixtures = fixtures.map(({ fixture }) => fixture);
              if (draft) previewFixtures.push(draft);
              return (
              <details key={s.id} className="setupRow" open>
                <summary>
                  {s.work_offset ? "G" + (53 + s.work_offset) : "未分配坐标"} ·{" "}
                  {s.id} · {s.confirmation.confirmed ? "已确认" : "待确认"}
                </summary>
                <p>
                  原点 (mm)　
                  {[s.origin.x, s.origin.y, s.origin.z]
                    .map((v) => v.toFixed(3))
                    .join(", ")}
                </p>
                <p>{s.axis_mapping}</p>
                <p>{s.operator_instruction}</p>
                <button
                  disabled={!s.valid}
                  onClick={() =>
                    confirmSetups(
                      def.setups
                        .filter((item) =>
                          item.id === s.id
                            ? !s.confirmation.confirmed
                            : item.confirmation.confirmed,
                        )
                        .map((item) => item.id),
                    )
                  }
                >
                  {s.confirmation.confirmed
                    ? "撤销装夹确认"
                    : "确认此装夹与坐标"}
                </button>
                <section className="fixtureEditor">
                  <h4>夹具</h4>
                  {fixtures.map(({ fixture, index }) => (
                    <div className="fixtureEntry" key={fixture.instance_id}>
                      <div className="fixtureTitle">
                        <strong>{fixture.source_path}</strong>
                        <button type="button" onClick={() => removeFixture(index)}>移除夹具</button>
                      </div>
                      <FixturePoseFields fixture={fixture} onChange={(kind, axis, value) =>
                        changeFixture(index, (item) => { item[kind][axis] = value; })} />
                    </div>
                  ))}
                  <label>
                    选用已上传的 STEP
                    <select value="" disabled={!s.valid || !!fixtureDraft} onChange={(e) => {
                      if (e.target.value) void prepareFixture(s.id, e.target.value);
                    }}>
                      <option value="">选择夹具 STEP</option>
                      {assets.filter((asset) => asset.sourceHash).map((asset) => (
                        <option key={asset.id} value={asset.id}>{asset.name} · {asset.id.slice(0, 6)}</option>
                      ))}
                    </select>
                  </label>
                  <label className="upload">
                    上传夹具 STEP
                    <input type="file" accept=".stp,.step" disabled={!s.valid || !!fixtureDraft} onChange={(e) => {
                      const file = e.target.files?.[0];
                      e.target.value = "";
                      if (file) void prepareFixture(s.id, file);
                    }} />
                  </label>
                  {!!previewFixtures.length && (
                    <>
                      <p>位姿相对当前装夹坐标系，旋转绕固定 X、Y、Z 轴依次应用。</p>
                      {draft ? <strong>摆放夹具 · {draft.source_path}</strong> : (
                        <button type="button" disabled={!!fixtureDraft}
                          onClick={() => setPreviewSetup(previewSetup === s.id ? "" : s.id)}>
                          {previewSetup === s.id ? "关闭夹具预览" : "预览夹具位置"}
                        </button>
                      )}
                      {(draft || previewSetup === s.id) && <FixturePreview
                        key={s.id}
                        faces={faces}
                        setup={s}
                        fixtures={previewFixtures}
                        assets={assets}
                        draftId={draft?.instance_id}
                        onTranslate={translateFixture}
                      />}
                      {draft && (
                        <>
                          <FixturePoseFields fixture={draft} onChange={(kind, axis, value) =>
                            setFixtureDraft({ ...draft, [kind]: { ...draft[kind], [axis]: value } })} />
                          <div className="fixturePlacementTools">
                            <button type="button" onClick={addFixture}>按此位置添加夹具</button>
                            <button type="button" className="secondary" onClick={() => setFixtureDraft(null)}>取消摆放</button>
                          </div>
                        </>
                      )}
                    </>
                  )}
                </section>
              </details>
              );
            })}
          </section>
        )}
        <details className="setupRow">
          <summary>全项目默认工艺参数</summary>
          {(
            [
              "hole_parameters",
              "pocket_parameters",
              "profile_parameters",
            ] as const
          ).map((key, i) =>
            ["depth", ["hole", "clearing", "profile"][i]].map((group, j) => (
              <MachiningParameters
                key={key + group}
                title={
                  ["孔", "槽腔", "外轮廓"][i] +
                  (j === 0 ? "深度与安全高度" : "工艺")
                }
                values={def[key][group]}
                change={(values) =>
                  edit((d) => {
                    Object.assign(d[key][group], values);
                    for (const op of d[
                      (
                        [
                          "hole_operations",
                          "pocket_operations",
                          "profile_operations",
                        ] as const
                      )[i]
                    ])
                      op.state = 1;
                  })
                }
              />
            )),
          )}
        </details>
      </section>
      <section hidden={view !== "operations"}>
        <h3>{setupDirection} 装夹工序 · {ordered.length}</h3>
        {!ordered.length && (
          <p className="emptyNote">
            尚未添加工序。可在下方规划加工区域，或加入已生成的孔加工。
          </p>
        )}
        {ordered.map(({ op, family }, i) => (
          <article className="opRow" key={op.id}>
            <label>
              <input
                type="checkbox"
                checked={op.enabled}
                onChange={(e) =>
                  edit((d) => {
                    d[family].find((o) => o.id === op.id)!.enabled =
                      e.target.checked;
                  })
                }
              />{" "}
              {i + 1}. {family === "surface_finishing_operations" && op.parameters?.region ?
                ["", "水平面清底", "直壁轮廓", "倒角精修", "缓坡平行精加工", "陡坡等高精加工", "IPW 小刀清根"][Number(op.parameters.region)] : families[family]}
            </label>
            <small>
              {op.setup_id} ·{" "}
              {
                def.tool_controllers.find((c) => c.id === op.tool_controller_id)
                  ?.tool.tool_name
              }
            </small>
            {family === "surface_finishing_operations" && op.parameters?.region && (
              <small>目标残留高度 {Number(op.parameters.cusp_height)} mm · 陡缓分界 {Number(op.parameters.slope_degrees)}°</small>
            )}
            {family === "surface_finishing_operations" && op.parameters && !op.parameters.region && (
              <MachiningParameters
                title="雕刻工艺参数"
                values={op.parameters}
                change={(values) =>
                  edit((d) => {
                    const item = d[family].find((o) => o.id === op.id)!;
                    Object.assign(item.parameters!, values);
                    item.state = 1;
                  })
                }
              />
            )}
            {family === "profile_operations" && op.parameters && ["depth", "profile"].map((group) => (
              <MachiningParameters
                key={group}
                title={group === "depth" ? "本工序深度与安全高度" : "本工序外轮廓参数"}
                values={op.parameters![group]}
                change={(values) => edit((d) => {
                  const item = d.profile_operations.find(o => o.id === op.id)!;
                  Object.assign(item.parameters![group], values);
                  item.state = 1;
                })}
              />
            ))}
            {family === "pocket_operations" && (
              <>
                <p>
                  {[op.target?.root_face_id, op.target?.root_wire_id]
                    .filter(Boolean)
                    .join(" / ")}{" "}
                  ·{" "}
                  {
                    ["偏置", "往复", "螺旋", "FreePath"][
                      (op.parameters || def.pocket_parameters).clearing.pattern
                    ]
                  }{" "}
                  · 层深{" "}
                  {(op.parameters || def.pocket_parameters).depth.step_down} mm
                </p>
                {(["depth", "clearing"] as const).map((group) => (
                  <MachiningParameters
                    key={group}
                    title={
                      group === "depth"
                        ? "此工序深度与安全高度"
                        : "此工序清料与进刀"
                    }
                    values={(op.parameters || def.pocket_parameters)[group]}
                    change={(values) =>
                      edit((d) => {
                        const item = d[family].find((o) => o.id === op.id)!;
                        item.parameters ??= structuredClone(
                          d.pocket_parameters,
                        );
                        Object.assign(item.parameters[group], values);
                        item.state = 1;
                      })
                    }
                  />
                ))}
                {changing === op.id ? (
                  <div>
                    <MillingToolPicker
                      cutters={cutters}
                      label="替换刀具"
                      value={replacement}
                      select={setReplacement}
                    />
                    <button
                      disabled={!op.enabled || !replacement}
                      onClick={() => rebuild(op.id, replacement)}
                    >
                      换刀并重算此工序
                    </button>
                    <button onClick={() => setChanging("")}>取消换刀</button>
                  </div>
                ) : (
                  <button
                    disabled={!op.enabled}
                    onClick={() => {
                      setChanging(op.id);
                      setReplacement("");
                    }}
                  >
                    更换刀具
                  </button>
                )}
              </>
            )}
            <div className="docActions">
              <button disabled={!op.enabled} onClick={() => rebuild(op.id)}>
                重算并预览
              </button>
              <button disabled={!op.enabled} onClick={() => simulate(op.id)}>
                仿真至此工序
              </button>
              <button
                disabled={!op.enabled}
                onClick={() => simulate(op.id, true)}
              >
                回放此工序余料
              </button>
              <button disabled={!i} onClick={() => move(i, i - 1)}>
                上移
              </button>
              <button
                disabled={i === ordered.length - 1}
                onClick={() => move(i, i + 1)}
              >
                下移
              </button>
              <button
                onClick={() =>
                  edit((d) => {
                    d[family] = d[family].filter((o) => o.id !== op.id);
                  })
                }
              >
                移除
              </button>
            </div>
          </article>
        ))}
        {generated.length > 0 && (
          <div>
            <label>
              已生成的孔加工
              <select
                value={appendID}
                onChange={(e) => setAppendID(e.target.value)}
              >
                <option value="">选择要加入的结果</option>
                {generated.map((j) => (
                  <option value={j.id} key={j.id}>
                    {j.name} · {new Date(j.created!).toLocaleString()} ·{" "}
                    {j.id.slice(0, 6)}
                  </option>
                ))}
              </select>
            </label>
            <button disabled={!generated.some(j => j.id === appendID)} onClick={() => append(appendID)}>
              加入项目并保存
            </button>
          </div>
        )}
        {ordered.length > 0 && (
          <details>
            <summary>{setupDirection} 装夹刀具快照</summary>
            {def.tool_controllers.filter(c => ordered.some(({op}) => op.tool_controller_id === c.id)).map(c => (
              <section key={c.id}>
                <h4>{c.tool.tool_name}</h4>
                <div className="docGrid">
                  {(
                    [
                      "vertical_feed",
                      "horizontal_feed",
                      "spindle_speed",
                    ] as const
                  ).map((k, j) => (
                    <label key={k}>
                      {["轴向进给", "水平进给", "主轴转速"][j]}
                      <input
                        type="number"
                        min="0"
                        step="any"
                        value={c.tool[k]}
                        onChange={(e) =>
                          edit((d) => {
                            const uses = (Object.keys(families) as Family[]).flatMap(f => d[f])
                              .filter(op => op.tool_controller_id === c.id);
                            let target = d.tool_controllers.find(item => item.id === c.id)!;
                            if (uses.some(op => !setups.some(s => s.id === op.setup_id))) {
                              target = { ...structuredClone(target), id: "tool-controller-" + crypto.randomUUID() };
                              d.tool_controllers.push(target);
                            }
                            target.tool[k] = +e.target.value;
                            for (const op of uses.filter(op => setups.some(s => s.id === op.setup_id))) {
                              op.tool_controller_id = target.id;
                              op.state = 1;
                            }
                          })
                        }
                      />
                    </label>
                  ))}
                </div>
              </section>
            ))}
          </details>
        )}
      </section>
    </>
  );
}

function FixturePoseFields({ fixture, onChange }: {
  fixture: Fixture;
  onChange: (kind: "translation" | "rotation_deg", axis: keyof Vector, value: number) => void;
}) {
  return (
    <div className="docGrid">
      {(["translation", "rotation_deg"] as const).map((kind) =>
        (["x", "y", "z"] as const).map((axis) => (
          <label key={kind + axis}>
            {kind === "translation" ? "位移" : "旋转"} {axis.toUpperCase()} {kind === "translation" ? "(mm)" : "(°)"}
            <input type="number" step="any" value={fixture[kind][axis]} onChange={(event) => {
              const value = event.currentTarget.valueAsNumber;
              onChange(kind, axis, Number.isFinite(value) ? value : 0);
            }} />
          </label>
        )),
      )}
    </div>
  );
}
