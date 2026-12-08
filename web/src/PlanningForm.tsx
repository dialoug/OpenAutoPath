import { useState } from "react";
import { Viewport, type Face } from "./Viewport";
import { MillingToolPicker } from "./MillingToolPicker";
export type CamFeature = {
  setupDirection?: string;
  setupFace?: number;
  id: string;
  kind: "pocket" | "profile" | "engrave";
  faces: string[];
};
export type Cutter = {
  id: string;
  name: string;
  type: string;
  diameter: number;
  feed?: number;
  rpm?: number;
};
export type PlanOptions = {
  feature: string;
  tool: string;
  step: number;
  strategy: string;
  autoTool?: boolean;
  regionalFinish?: {
    cuspHeight: number; slopeDegrees: number; rest: boolean;
    tools?: { flat?: string; ball?: string; rest?: string };
  };
  stockRoughing?: {
    wholeSetup: boolean;
    sideAllowance: number;
    floorAllowance: number;
    localMargin: number;
  };
};
const names = { pocket: "槽腔", profile: "外轮廓", engrave: "雕刻装夹" };
const patterns = {
  pocket: [
    ["offset", "偏置"],
    ["zigzag", "往复"],
    ["spiral", "螺旋"],
    ["freepath", "FreePath"],
  ],
  profile: [
    ["external", "外部清料"],
    ["stock-rough", "从毛坯分层开粗"],
    ["contour", "轮廓精加工"],
  ],
  engrave: [
    ["finish", "仅精雕"],
    ["rough", "毛坯分层开粗及精雕"],
    ["regional", "按曲面分区精加工"],
  ],
};
export function PlanningForm({
  features,
  cutters,
  faces,
  plan,
}: {
  features: CamFeature[];
  faces: Face[];
  cutters: Cutter[];
  plan: (o: PlanOptions) => void;
}) {
  const [expanded, setExpanded] = useState(false);
  const [picked, setPicked] = useState("");
  const [id, setId] = useState("");
  const chosen = features.find((f) => f.id === id);

  const candidates = picked
    ? features.filter((f) => f.faces.includes(picked))
    : [];
  return (
    <details
      className="regionPlanner"
      onToggle={(e) => setExpanded(e.currentTarget.open)}
    >
      <summary>规划槽腔、外轮廓或雕刻工序</summary>
      {expanded && faces.length > 0 && (
        <>
          <Viewport
            faces={faces}
            highlighted={chosen?.faces || []}
            path={[]}
            onPick={(face) => {
              setPicked(face);
              const matches = features.filter((f) => f.faces.includes(face));
              if (matches.length === 1) {
                setId(matches[0].id);
              } else {
                setId("");
              }
            }}
          />
          {picked && (
            <div>
              所选面 {picked} · {candidates.length} 个加工区域
              {candidates.length > 1 &&
                candidates.map((f) => (
                  <button
                    key={f.id}
                    onClick={() => {
                      setId(f.id);
                    }}
                  >
                    {names[f.kind]} · {f.kind === "engrave" ? f.setupDirection : f.id}
                  </button>
                ))}
            </div>
          )}
        </>
      )}
      <label>
        加工区域
        <select
          value={id}
          onChange={(e) => {
            setPicked("");
            setId(e.target.value);
          }}
        >
          <option value="">选择当前装夹的区域</option>
          {features.map((f) => (
            <option key={f.id} value={f.id}>
              {names[f.kind]} · {f.kind === "engrave" ? f.setupDirection : f.id}
            </option>
          ))}
        </select>
      </label>
      {chosen && (
        <>
          <PlanningControls
            key={chosen.id}
            feature={chosen}
            cutters={cutters}
            plan={plan}
          />
        </>
      )}
    </details>
  );
}

export function PlanningControls({
  feature,
  cutters,
  plan,
}: {
  feature: CamFeature;
  cutters: Cutter[];
  plan: (o: PlanOptions) => void;
}) {
  const [all, setAll] = useState(false);
  const [autoTool, setAutoTool] = useState(false);
  const [autoRegional, setAutoRegional] = useState(true);
  const [flatId, setFlatId] = useState("");
  const [ballId, setBallId] = useState("");
  const [restId, setRestId] = useState("");
  const [strategy, setStrategy] = useState("");
  const [tool, setTool] = useState("");
  const [step, setStep] = useState(1);
  const [cuspHeight, setCuspHeight] = useState(0.02);
  const [slopeDegrees, setSlopeDegrees] = useState(45);
  const [rest, setRest] = useState(true);
  const regional = feature.kind === "engrave" && strategy === "regional";
  const [wholeSetup, setWholeSetup] = useState(true);
  const [sideAllowance, setSideAllowance] = useState(0.2);
  const [floorAllowance, setFloorAllowance] = useState(0.2);
  const [localMargin, setLocalMargin] = useState(3);
  const stockRoughing = feature.kind === "profile" && strategy === "stock-rough";
  const canAuto =
    feature.kind === "pocket" ||
    feature.kind === "engrave" ||
    (feature.kind === "profile" && strategy !== "contour");
  const automatic = regional ? autoRegional : canAuto && autoTool;
  const flats = cutters.filter((c) => c.type === "end_mill");
  const balls = cutters.filter((c) => c.type === "ball_end_mill");
  const flat = flats.find((c) => c.id === flatId);
  const ball = balls.find((c) => c.id === ballId);
  const restBalls = balls.filter((c) => c.diameter < (ball?.diameter ?? flat?.diameter ?? 0));
  const restBall = restBalls.find((c) => c.id === restId);
  const manualRegional = regional && !automatic;
  const regionalToolsReady = (flat || ball) && (!flatId || (flat && flat.diameter > 2 * cuspHeight)) &&
    (!ballId || (ball && ball.diameter > 2 * cuspHeight)) && (!rest || (restBall && restBall.diameter > 2 * cuspHeight));
  return (
    <>
      {" "}
      <label>
        加工策略
        <select
          value={strategy || patterns[feature.kind][0][0]}
          onChange={(e) => {
            setStrategy(e.target.value);
            if (e.target.value === "stock-rough" && cutters.find((c) => c.id === tool)?.type !== "end_mill")
              setTool("");
          }}
        >
          {patterns[feature.kind].map(([v, l]) => (
            <option value={v} key={v}>
              {l}
            </option>
          ))}
        </select>
      </label>
      {stockRoughing && (
        <>
          <label>
            <input type="checkbox" checked={wholeSetup} onChange={(e) => setWholeSetup(e.target.checked)} /> 合并当前装夹的全部外轮廓
          </label>
          <label>
            侧壁留量 (mm)
            <input type="number" min="0" step="any" value={sideAllowance} onChange={(e) => setSideAllowance(+e.target.value)} />
          </label>
          <label>
            底部留量 (mm)
            <input type="number" min="0" step="any" value={floorAllowance} onChange={(e) => setFloorAllowance(+e.target.value)} />
          </label>
          {!wholeSetup && (
            <label>
              所选轮廓加工范围外扩 (mm)
              <input type="number" min="0" step="any" value={localMargin} onChange={(e) => setLocalMargin(+e.target.value)} />
            </label>
          )}
        </>
      )}
      {!stockRoughing && feature.kind !== "engrave" && !feature.id.startsWith("manual-") && (
        <label>
          <input
            type="checkbox"
            checked={all}
            onChange={(e) => setAll(e.target.checked)}
          />{" "}
          重新规划当前装夹的全部{names[feature.kind]}区域
        </label>
      )}
      {feature.kind === "engrave" ? (
        <label>
          选刀方式
          <select value={automatic ? "auto" : "manual"}
            onChange={(e) => (regional ? setAutoRegional : setAutoTool)(e.target.value === "auto")}>
            <option value="auto">自动选刀（活动刀库）</option>
            <option value="manual">手动选刀</option>
          </select>
        </label>
      ) : canAuto && (
        <label>
          <input
            type="checkbox"
            checked={autoTool}
            onChange={(e) => setAutoTool(e.target.checked)}
          />{" "}
          由活动刀库自动选刀
        </label>
      )}
      {regional && <>
        <label>目标残留高度 (mm)
          <input type="number" min=".001" max="1" step="any" value={cuspHeight} onChange={e => setCuspHeight(+e.target.value)} />
        </label>
        <label>陡缓分界角 (°)
          <input type="number" min="1" max="89" step="any" value={slopeDegrees} onChange={e => setSlopeDegrees(+e.target.value)} />
        </label>
        <label><input type="checkbox" checked={rest} onChange={e => setRest(e.target.checked)} />按前序余料追加小球刀清根</label>
        {manualRegional ? <>
          <small>至少选择一把主刀。留空的刀型会跳过对应区域。</small>
          <MillingToolPicker label="平面与直壁 · 平底刀" cutters={flats} value={flatId} select={setFlatId} />
          <MillingToolPicker label="倒角与曲面 · 球刀" cutters={balls} value={ballId} select={setBallId} />
          {rest && <MillingToolPicker label="清根 · 小球刀" cutters={restBalls} value={restBall?.id ?? ""} select={setRestId} />}
          {([flat, ball, rest && restBall].some((c) => c && c.diameter <= 2 * cuspHeight)) &&
            <small>所选刀具的半径须大于目标残留高度。</small>}
        </> : <small>从活动刀库已分配的刀位选刀。平底刀加工水平面与直壁，球刀加工倒角与曲面。</small>}
      </>}
      {!automatic && !regional && (
        <MillingToolPicker
          label="规划刀具"
          cutters={stockRoughing ? cutters.filter((c) => c.type === "end_mill") : cutters}
          value={tool}
          select={setTool}
        />
      )}
      <label>
        {regional ? "平面行距与直壁层距上限" : feature.kind === "engrave" ? "扫描行距" : "每层切深"} (mm)
        <input
          type="number"
          min=".001"
          step="any"
          value={step}
          onChange={(e) => setStep(+e.target.value)}
        />
      </label>
      <button
        className="primary"
        disabled={(!automatic && (regional ? !regionalToolsReady : !cutters.some((c) => c.id === tool))) || step <= 0 || (regional && (cuspHeight < .001 || cuspHeight > 1 || slopeDegrees < 1 || slopeDegrees > 89)) || (stockRoughing && (sideAllowance < 0 || floorAllowance < 0 || (!wholeSetup && localMargin < 0)))}
        onClick={() =>
          plan({
            feature: all && !stockRoughing ? feature.kind + "-all" : feature.id,
            tool: automatic || regional ? "" : tool,
            autoTool: automatic,
            step,
            strategy: strategy || patterns[feature.kind][0][0],
            ...(stockRoughing && {stockRoughing: {wholeSetup, sideAllowance, floorAllowance, localMargin}}),
            ...(regional && {regionalFinish: {cuspHeight, slopeDegrees, rest,
              ...(manualRegional && {tools: {flat: flat?.id, ball: ball?.id, rest: rest ? restBall?.id : undefined}}),
            }}),
          })
        }
      >
        {regional ? "追加分区精加工工序" : stockRoughing ? "更新本装夹的外轮廓开粗工序" : all
          ? "更新本装夹全部" + names[feature.kind] + "工序"
          : feature.kind === "engrave"
            ? "追加雕刻工序"
            : feature.kind === "pocket"
              ? "追加槽腔工序"
              : "更新本装夹的外轮廓工序"}
        并保存新版本
      </button>
    </>
  );
}
