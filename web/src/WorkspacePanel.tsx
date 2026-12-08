import { FolderKanban, Wrench, X, Save } from "lucide-react";
import { useEffect, useRef, useState, type ReactNode } from "react";
import {
  artifact,
  jobStatus,
  JobCancelled,
  isPending,
  json,
  submit,
  waitForJob,
  response,
  type Job,
  type Project,
  type Library,
  type FixtureCheck,
} from "./workspace";
import type { Face } from "./Viewport";
import { NcReview, type NcProgram } from "./NcReview";
import { LibraryEditor } from "./LibraryEditor";
import { ProjectEditor } from "./ProjectEditor";
import { SetupSelector } from "./SetupSelector";
import { PlanningForm, type CamFeature, type Cutter } from "./PlanningForm";

type Props = {
  quality: number;
  qualityPicker: ReactNode;
  mode: "project" | "library";
  model: string;
  setupDirection: string;
  setupFace?: number;
  holes: { id: string }[];
  changeSetup: (direction: string) => void;
  library: string;
  features: CamFeature[];
  faces: Face[];
  cutters: Cutter[];
  close: () => void;
  activate: (id: string) => void;
  preview: (job: Job) => void;
};
export function WorkspacePanel({
  quality,
  qualityPicker,
  mode,
  model,
  setupDirection,
  setupFace,
  holes,
  changeSetup,
  library,
  features,
  faces,
  cutters,
  close,
  activate,
  preview,
}: Props) {
  type Page = "operations" | "setup" | "output" | "files";
  const [page, setPage] = useState<Page>("operations");
  const dialog = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    const el = dialog.current!;
    el.showModal();
    return () => el.close();
  }, []);
  const isLib = mode === "library";
  const key = isLib ? "cam.libraryEditor" : "cam.project." + model;
  const [items, itemsSet] = useState<Job[]>([]);
  const [doc, setDoc] = useState<Library | Project | null>(null);
  type Coverage = {
    covered: number;
    eligible: number;
    input: number;
    issues: string[];
  };
  const [coverage, setCoverage] = useState<Coverage | null>(null);
  const [profilesWithoutDepth, setProfilesWithoutDepth] = useState<string[]>([]);
  type RegionResult = { region: string; tool?: string; status?: string; coverage?: string };
  const [regionResults, setRegionResults] = useState<RegionResult[]>([]);
  const [fixtureChecks, setFixtureChecks] = useState<FixtureCheck[] | null>(null);
  const [wholeProject, setWholeProject] = useState(false);
  const outputDirection = wholeProject ? undefined : setupDirection;
  const [nc, setNC] = useState<{ job: string; setupDirection?: string; programs: NcProgram[] } | null>(
    null,
  );
  const [version, setVersion] = useState("");
  const [dirty, setDirty] = useState(false),
    [busy, setBusy] = useState(false),
    [error, setError] = useState("");
  const [pending, setPending] = useState<Job | null>(null);
  const [cancelled, setCancelled] = useState(false);
  const life = useRef(new AbortController());
  const file = isLib ? "library.oaptl" : "project.oapjob";
  const saved = items.filter((j) =>
    isLib
      ? j.action === "library"
      : j.modelId === model && j.files?.includes("project.oapjob"),
  );
  const generated = items.filter(
    (j) =>
      j.action === "generate" &&
      (j.setupDirection ? j.setupDirection === setupDirection : holes.some(h => h.id === j.hole)) &&
      j.modelId === model &&
      j.files?.includes("project.oapjob"),
  );
  const url = isLib ? "/api/libraries" : "/api/models/" + model + "/projects";
  async function reload() {
    itemsSet(
      await json<Job[]>("/api/workspace", { signal: life.current.signal }),
    );
  }
  async function open(id: string) {
    const value = await json<Library | Project>(artifact(id, file), {
      signal: life.current.signal,
    });
    const details =
      !isLib &&
      (await json<{ setupDirection?: string; holeCoverage?: Coverage; programCount?: number; profilesWithoutDepth?: string[]; finishingRegions?: RegionResult[] }>(
        artifact(id, "result.json"),
        {
          signal: life.current.signal,
        },
      ));
    const scoped = details && details.setupDirection === setupDirection ? details : undefined;
    setCoverage(scoped?.holeCoverage ?? null);
    setRegionResults(scoped?.finishingRegions ?? []);
    setProfilesWithoutDepth(scoped?.profilesWithoutDepth ?? []);
    setFixtureChecks(null);
    if (details && details.programCount) setWholeProject(!details.setupDirection);
    setNC(
      details && details.programCount
        ? {
            job: id,
            setupDirection: details.setupDirection,
            programs: await json<NcProgram[]>(artifact(id, "programs.json"), {
              signal: life.current.signal,
            }),
          }
        : null,
    );
    setDoc(value);
    setVersion(id);
    setDirty(false);
    localStorage.setItem(key, id);
    return details && details.programCount ? "output" : "operations";
  }
  async function work<T>(fn: () => Promise<T>) {
    setBusy(true);
    setError("");
    setCancelled(false);
    try {
      return await fn();
    } catch (e) {
      if (!life.current.signal.aborted) {
        if (e instanceof JobCancelled) setCancelled(true);
        else setError(String(e));
      }
    } finally {
      setPending(null);
      setBusy(false);
    }
  }
  useEffect(() => {
    const ctrl = new AbortController();
    life.current = ctrl;
    void work(async () => {
      await response("/api/session", { signal: ctrl.signal });
      await reload();
      const id = localStorage.getItem(key) || (isLib ? library : "");
      if (id) await open(id);
    });
    return () => ctrl.abort();
  }, []);
  const discard = () => !dirty || window.confirm("放弃当前未保存的修改？");
  function edit(value: Library | Project) {
    setNC(null);
    setFixtureChecks(null);
    setDoc(value);
    setCoverage(null);
    setProfilesWithoutDepth([]);
    setDirty(true);
  }
  function editPost(patch: Partial<Project["job"]["post"]>) {
    if (doc && "job" in doc)
      edit({
        ...doc,
        job: { ...doc.job, post: { ...doc.job.post, ...patch } },
      });
  }
  async function save(value?: Library | Project, appendId?: string) {
    if (isLib && value && "library" in value) {
      const slots = value.library.controllers.map((s) => s.tool_number);
      if (
        slots.some((n) => !Number.isInteger(n) || n < 1) ||
        new Set(slots).size !== slots.length
      )
        throw Error("每个刀位须为唯一的正整数");
    }
    const job = await submit(
      url,
      { document: value, appendId, setupDirection: isLib ? undefined : setupDirection },
      life.current.signal,
      setPending,
    );
    await open(job.id);
    if (!value || !doc) setPage("operations");
    await reload();
  }
  function simulate(operation?: string, replay = false) {
    void work(async () => {
      const j = await submit(
        url + (replay ? "/replay" : "/simulate"),
        { document: doc, operation, quality, setupDirection: operation ? setupDirection : outputDirection },
        life.current.signal,
        setPending,
      );
      localStorage.setItem(key, j.id);
      preview(j);
      close();
    });
  }
  const visible = doc ? page : "files";
  async function stepAsset(asset: string | File) {
    if (typeof asset === "string") {
      const job = items.find((item) => item.id === asset);
      if (!job) throw Error("找不到上传的 STEP");
      return job;
    }
    const signal = life.current.signal;
    return waitForJob(
      await json<Job>("/api/models?name=" + encodeURIComponent(asset.name), {
        method: "POST", body: asset, signal,
      }),
      signal,
      setPending,
    );
  }
  return (
    <dialog
      ref={dialog}
      onCancel={(e) => {
        e.preventDefault();
        if (!busy && discard()) close();
      }}
      className="docPanel"
      role="dialog"
      aria-modal="true"
      aria-label={isLib ? "刀库管理" : "加工项目"}
    >
      <div className="docTitle">
        <h2>
          {isLib ? <Wrench /> : <FolderKanban />}
          {isLib ? "刀库管理" : "加工项目 · " + setupDirection + " 装夹"}
        </h2>
        <button
          className="secondary"
          disabled={busy}
          onClick={() => {
            if (discard()) close();
          }}
        >
          <X size={16} /> 返回工作台
        </button>
      </div>
      <div className="dialogTabs" role="group" aria-label="管理分区">
        {(isLib
          ? [
              ["operations", "刀具目录"],
              ["files", "文件版本"],
            ]
          : [
              ["operations", "加工工序"],
              ["setup", "装夹与毛坯"],
              ["output", "仿真与 NC"],
              ["files", "文件版本"],
            ]
        ).map(([p, label]) => (
          <button
            key={p}
            disabled={busy || (!doc && p !== "files")}
            aria-pressed={visible === p}
            onClick={() => setPage(p as Page)}
          >
            {label}
          </button>
        ))}
      </div>
      <div className="dialogScroll">
        <fieldset disabled={busy}>
          {!isLib && visible !== "files" && (
            <SetupSelector value={setupDirection} disabled={busy || setupFace === undefined} onChange={direction => {
              changeSetup(direction);
              setWholeProject(false);
              setCoverage(null); setRegionResults([]); setProfilesWithoutDepth([]); setFixtureChecks(null);
            }} />
          )}
          <div hidden={visible !== "files"}>
            <h3>{isLib ? "刀库文件" : "项目文件"}</h3>
            <label>
              服务器版本
              <select
                value={version}
                onChange={(e) => {
                  if (e.target.value && discard())
                    void work(async () => {
                      setPage(await open(e.target.value));
                    });
                }}
              >
                <option value="">选择已保存版本</option>
                {version && !saved.some((j) => j.id === version) && (
                  <option value={version}>当前版本</option>
                )}
                {saved.map((j) => (
                  <option key={j.id} value={j.id}>
                    {j.name || j.id.slice(0, 8)} ·{" "}
                    {j.created ? new Date(j.created).toLocaleString() : ""} ·{" "}
                    {j.id.slice(0, 6)}
                  </option>
                ))}
              </select>
            </label>
            <div className="docActions">
              <button
                onClick={() => {
                  if (discard()) void work(() => save());
                }}
              >
                {isLib ? "从内置刀库新建" : "新建项目"}
              </button>
              <label className="upload">
                导入 {isLib ? ".oaptl" : ".oapjob"}
                <input
                  aria-label="导入文件"
                  type="file"
                  accept={isLib ? ".oaptl,.fftl" : ".oapjob,.ffjob"}
                  onChange={(e) => {
                    const f = e.target.files?.[0];
                    e.target.value = "";
                    if (f && discard())
                      void work(async () => {
                        if (f.size > 32 * 1024 * 1024)
                          throw Error("文件超过 32 MiB");
                        await save(JSON.parse(await f.text()));
                      });
                  }}
                />
              </label>
            </div>
          </div>
          {!isLib &&
            doc &&
            (visible === "output" || visible === "operations") &&
            qualityPicker}
          {coverage && visible === "operations" && (
            <section role="status">
              <h3>孔覆盖审计</h3>
              <p>
                本次规划识别 {coverage.input} 个孔段，已覆盖{" "}
                {coverage.covered} / {coverage.eligible}。
              </p>
              {coverage.issues.map((message, i) => (
                <p key={i}>{message}</p>
              ))}
            </section>
          )}
          {regionResults.length > 0 && visible === "operations" && (
            <ul>{regionResults.map(r => <li key={r.region}>{r.region} · {r.status || r.tool}{r.coverage && " · " + r.coverage}</li>)}</ul>
          )}
          {profilesWithoutDepth.length > 0 && visible === "operations" && (
            <p role="status">
              以下外轮廓的侧壁沿加工方向没有正深度，已跳过 {profilesWithoutDepth.length} 个候选：
              {profilesWithoutDepth.join("、")}
            </p>
          )}
          {doc && (
            <>
              {isLib ? (
                <div hidden={visible !== "operations"}>
                  <LibraryEditor
                    value={doc as Library}
                    change={edit}
                    versions={saved.filter((j) => j.id !== version)}
                  />
                </div>
              ) : (
                <div hidden={visible !== "operations" && visible !== "setup"}>
                  <ProjectEditor
                    key={version + setupDirection}
                    setupFace={setupFace}
                    setupDirection={setupDirection}
                    createSetup={() => void work(() => save(doc))}
                    view={visible === "setup" ? "setup" : "operations"}
                    value={doc as Project}
                    faces={faces}
                    change={edit}
                    cutters={cutters}
                    assets={items.filter((j) => j.action === "analyze")}
                    bindStock={(asset) =>
                      void work(async () => {
                        const signal = life.current.signal;
                        const stockId = (await stepAsset(asset)).id;
                        const j = await submit(
                          url + "/stock",
                          { document: doc, stockId },
                          signal,
                          setPending,
                        );
                        await open(j.id);
                        await reload();
                      })
                    }
                    loadFixture={(asset) =>
                      work(async () => {
                        const file = await stepAsset(asset);
                        if (!file.sourceHash) throw Error("夹具缺少文件指纹，请重新上传 STEP");
                        await reload();
                        return file;
                      })
                    }
                    simulate={simulate}
                    confirmSetups={(confirmedSetups) =>
                      void work(async () => {
                        const j = await submit(
                          url + "/setups",
                          { document: doc, confirmedSetups },
                          life.current.signal,
                          setPending,
                        );
                        await open(j.id);
                        await reload();
                      })
                    }
                    generated={generated}
                    append={(id) => void work(() => save(doc, id))}
                    rebuild={(operation, tool) =>
                      void work(async () => {
                        const j = await submit(
                          url + "/rebuild",
                          {
                            document: doc,
                            setupDirection,
                            operation,
                            tool,
                            libraryId: tool ? library : undefined,
                          },
                          life.current.signal,
                          setPending,
                        );
                        localStorage.setItem(key, j.id);
                        preview(j);
                        close();
                      })
                    }
                  />
                </div>
              )}
              <div className="docActions">
                {"job" in doc && visible === "setup" && doc.job.collision_scene?.models.some(f =>
                  doc.job.setups.find(s => s.id === f.setup_id)?.face === setupFace) && (
                  <section>
                    <button onClick={() => void work(async () => {
                      setFixtureChecks(null);
                      const signal = life.current.signal;
                      const job = await submit(url + "/fixtures/check", { document: doc, setupDirection }, signal, setPending);
                      const report = await json<{ fixtureChecks: FixtureCheck[] }>(artifact(job.id, "result.json"), { signal });
                      setFixtureChecks(report.fixtureChecks);
                    })}>检查夹具碰撞</button>
                    {fixtureChecks && (
                      <div role="status">
                        {fixtureChecks.length === 0 && <p>没有使用已绑定夹具的启用工序。</p>}
                        {fixtureChecks.map((check) => (
                          <p key={check.operation}>
                            {check.setupId} · {check.operation} · {
                              check.status === "unchecked" ? "未检查" :
                                (check.kind === "profile" ? "外轮廓刀路" : "孔刀路") +
                                "夹具检查" + (check.status === "clear" ? "通过" : "失败")
                            }{check.message && " · " + check.message}
                          </p>
                        ))}
                      </div>
                    )}
                  </section>
                )}
                {!isLib && visible === "operations" && (
                  <PlanningForm
                    key={library + setupDirection}
                    features={features}
                    faces={faces}
                    cutters={cutters}
                    plan={(options) =>
                      void work(async () => {
                        const j = await submit(
                          url + "/plan",
                          { document: doc, setupDirection, libraryId: library, ...options },
                          life.current.signal,
                          setPending,
                        );
                        await open(j.id);
                        await reload();
                      })
                    }
                  />
                )}
                {"job" in doc && visible === "output" && (
                  <div className="outputActions">
                    <label>仿真、回放与 NC 范围
                      <select value={wholeProject ? "project" : "setup"} onChange={e => setWholeProject(e.target.value === "project")}>
                        <option value="setup">当前 {setupDirection} 装夹</option>
                        <option value="project">整个项目</option>
                      </select>
                    </label>
                    <h3>余料仿真</h3>
                    <p>从项目毛坯开始，按顺序计算所选范围内已启用的工序。</p>
                    <button onClick={() => simulate()}>仿真已启用工序</button>
                    <button onClick={() => simulate(undefined, true)}>
                      回放已启用工序
                    </button>
                    <h3>参考 NC</h3>
                    <label>
                      参考 NC 程序名
                      <input
                        value={doc.job.post.program_name}
                        onChange={(e) =>
                          editPost({ program_name: e.target.value })
                        }
                      />
                    </label>
                    <label>
                      <input
                        type="checkbox"
                        checked={doc.job.post.coolant}
                        onChange={(e) =>
                          editPost({ coolant: e.target.checked })
                        }
                      />{" "}
                      输出冷却液指令
                    </label>
                    <p>核对各工序的装夹后，生成程序并逐文件审查。</p>
                    <button
                      onClick={() =>
                        void work(async () => {
                          setNC(null);
                          const j = await submit(
                            url + "/export",
                            { document: doc, setupDirection: outputDirection },
                            life.current.signal,
                            setPending,
                          );
                          await open(j.id);
                          await reload();
                        })
                      }
                    >
                      生成{wholeProject ? "项目" : " " + setupDirection + " 装夹"}参考 NC 并审查
                    </button>
                  </div>
                )}
              </div>
            </>
          )}
        </fieldset>
        {nc && nc.setupDirection === outputDirection && visible === "output" && <NcReview key={nc.job} {...nc} />}
      </div>
      <div className="dialogBottom">
        <small>
          {dirty
            ? "有未保存的修改"
            : version
              ? "版本 " + version.slice(0, 8)
              : "尚未打开版本"}
        </small>
        <fieldset disabled={busy} className="docActions">
          {doc && (
            <>
              <button
                className="primary"
                disabled={!dirty}
                onClick={() => void work(() => save(doc))}
              >
                <Save size={15} />
                保存新版本
              </button>
              {version && !dirty && (
                <a href={artifact(version, file)} download={file}>
                  下载 {isLib ? ".oaptl" : ".oapjob"}
                </a>
              )}
              {isLib && (
                <button
                  disabled={dirty || !version}
                  onClick={() => {
                    activate(version);
                    close();
                  }}
                >
                  用于加工
                </button>
              )}
            </>
          )}
        </fieldset>
      </div>
      {busy && (
        <p role="status">
          {pending ? pending.state === "done" ? "正在读取任务结果" : jobStatus(pending) : "正在处理请求"}{" "}
          {isPending(pending) && (
            <button
              onClick={() =>
                void response("/api/jobs/" + pending.id, {
                  method: "DELETE",
                  signal: life.current.signal,
                }).catch((e) => setError(String(e)))
              }
            >
              取消任务
            </button>
          )}
        </p>
      )}
      {cancelled && <p role="status">任务已取消</p>}
      {error && <pre role="alert">{error}</pre>}
    </dialog>
  );
}
