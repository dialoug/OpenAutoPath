#include "RegionalPlanning.h"
#include "Progress.h"
#include "manufacturing/job/MachiningOperationService.h"
#include "tooling/adapter/AssignedToolContext.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace oap::worker {
using namespace manufacturing;
namespace {
using Region = toolpath::FinishRegion;
using Cutter = toolpath::ToolpathToolContext;

// A single flat cutter must fit the limiting visible floor strip or internal
// cylindrical wall. For a rectangle 2A/P is a conservative transverse width.
double flatDiameterLimit(const TopoDS_Shape &part, const gp_Ax3 &setup) {
    double limit = std::numeric_limits<double>::infinity();
    for (TopExp_Explorer it(part, TopAbs_FACE); it.More(); it.Next()) {
        const auto face = TopoDS::Face(it.Current());
        BRepAdaptor_Surface surface(face);
        if (surface.GetType() == GeomAbs_Cylinder && face.Orientation() == TopAbs_REVERSED &&
            surface.Cylinder().Axis().Direction().IsParallel(setup.Direction(), 1e-6))
            limit = std::min(limit, 2 * surface.Cylinder().Radius());
        if (surface.GetType() != GeomAbs_Plane)
            continue;
        double nz = surface.Plane().Axis().Direction().Dot(setup.Direction());
        if (face.Orientation() == TopAbs_REVERSED)
            nz = -nz;
        if (nz < 1 - 1e-9)
            continue;
        GProp_GProps area, perimeter;
        BRepGProp::SurfaceProperties(face, area);
        BRepGProp::LinearProperties(face, perimeter);
        if (perimeter.Mass() > 1e-8 && area.Mass() > 1e-8)
            limit = std::min(limit, 2 * area.Mass() / perimeter.Mass());
    }
    return limit;
}

const char *label(Region r) {
    switch (r) {
    case Region::Floor:
        return "水平面清底";
    case Region::Wall:
        return "直壁轮廓";
    case Region::Chamfer:
        return "倒角精修";
    case Region::Shallow:
        return "缓坡平行精加工";
    case Region::Steep:
        return "陡坡等高精加工";
    default:
        return "IPW 小刀清根";
    }
}
} // namespace

oap::JsonArray planRegionalFinishing(MachiningJob &job, const oap::JsonObject &request, const Model &model,
                                     const StepIndexer &index, const tooling::ToolLibrary &library,
                                     const toolpath::MoldSetupWorkFrames &frames, const TopoDS_Shape &part,
                                     const RestStockWithPrefix &restStock) {
    const auto feature = request["feature"].toString();
    MoldSetupFace face = MoldSetupFace::Unresolved;
    for (auto f : {MoldSetupFace::PositiveX, MoldSetupFace::NegativeX, MoldSetupFace::PositiveY,
                   MoldSetupFace::NegativeY, MoldSetupFace::PositiveZ, MoldSetupFace::NegativeZ})
        if (feature == std::string("engrave-") + moldSetupFaceName(f))
            face = f;
    auto *setup = frames.forFace(face);
    if (!setup || !setup->valid)
        throw std::runtime_error("分区精加工需要选择一个有效装夹");
    const auto options = request["regionalFinish"].toObject();
    const bool automatic = request["autoTool"].toBool();
    const bool restEnabled = options["rest"].toBool();
    const auto tools = options["tools"].toObject();
    if (automatic && options.contains("tools"))
        throw std::runtime_error("自动选刀模式下不能同时指定分区刀具");
    if (!automatic && (!request["tool"].toString().empty() || restEnabled != !tools["rest"].toString().empty()))
        throw std::runtime_error("请按加工区域指定刀具，并在开启清根时指定小球刀");
    const double cusp = options["cuspHeight"].toDouble();
    const double slope = options["slopeDegrees"].toDouble();
    const double step = request["step"].toDouble();
    if (!(cusp >= .001 && cusp <= 1 && slope >= 1 && slope <= 89 && step > 0 && step <= 1000))
        throw std::runtime_error("分区精加工残留高度、分界角或步距无效");
    reportStage("regional_finishing");
    SurfaceFinishingJobCaptureRequest capture;
    capture.setupFrames = &frames;
    capture.setupFace = face;
    capture.libraryId = library.id();
    std::vector<TopoDS_Shape> units;
    for (const auto &u : model.units) {
        if (const auto *shape = index.shapeForUnit(u.unit_id)) {
            units.push_back(*shape);
            capture.unitIds.push_back(u.unit_id);
        }
    }
    std::string error;
    auto stock = SurfaceFinishingMachiningJobService::buildPlanningStock(
        job.definition().stock, units, &error, nullptr, request["stockFile"].toString());
    if (stock.IsNull())
        throw std::runtime_error(error);
    std::vector<Cutter> flats, balls;
    for (const auto &assigned : library.assignedTools()) {
        if (!tooling::hasSupportedMillingGeometry(assigned.tool))
            continue;
        auto t = tooling::makeToolpathToolContext(assigned);
        if (!t.valid || t.diameter <= 2 * cusp || t.horizontalFeed <= 0 || t.verticalFeed <= 0)
            continue;
        if (assigned.tool.type == tooling::ToolType::EndMill)
            flats.push_back(t);
        if (assigned.tool.type == tooling::ToolType::BallEndMill)
            balls.push_back(t);
    }
    auto largerFirst = [](const Cutter &a, const Cutter &b) {
        if (a.diameter != b.diameter)
            return a.diameter > b.diameter;
        if (a.cuttingEdgeLength != b.cuttingEdgeLength)
            return a.cuttingEdgeLength > b.cuttingEdgeLength;
        return a.toolNumber < b.toolNumber;
    };
    std::sort(flats.begin(), flats.end(), largerFirst);
    std::sort(balls.begin(), balls.end(), largerFirst);
    auto restBalls = balls;
    if (!automatic) {
        const auto restrictTo = [](std::vector<Cutter>& candidates, const std::string& id, const char* role) {
            std::erase_if(candidates, [&](const Cutter& t){ return t.toolId != id; });
            if (!id.empty() && candidates.empty())
                throw std::runtime_error(std::string(role) + "不在活动刀库有效刀位中，或刀型、刀径、切削参数不适用：" + id);
        };
        restrictTo(flats, tools["flat"].toString(), "平底刀");
        restrictTo(balls, tools["ball"].toString(), "曲面球刀");
        if (flats.empty() && balls.empty()) throw std::runtime_error("手动分区精加工需指定平底刀或曲面球刀");
        if (restEnabled) {
            restrictTo(restBalls, tools["rest"].toString(), "清根球刀");
            const double reference = balls.empty() ? flats.front().diameter : balls.front().diameter;
            if (restBalls.empty() || restBalls.front().diameter >= reference)
                throw std::runtime_error("请指定直径小于主刀的清根球刀");
        }
    }
    toolpath::RegionalFinishingCache geometry;
    oap::JsonArray report;
    int added = 0;
    double mainBall = 0, mainFlat = 0;
    // Start with the largest tool fitting the narrow geometry. Open areas
    // can still be reached by an oversize tool if the shorter tools fail.
    if (automatic) {
        const double flatLimit = flatDiameterLimit(part, setup->setupWorkFrame);
        std::stable_partition(flats.begin(),flats.end(),[&](const Cutter& t){ return t.diameter <= flatLimit; });
    }
    for (auto region :
         {Region::Floor, Region::Wall, Region::Chamfer, Region::Shallow, Region::Steep, Region::Rest}) {
        if (region == Region::Rest && !restEnabled)
            continue;
        const bool flat = region == Region::Floor || region == Region::Wall;
        auto candidates = flat ? flats : region == Region::Rest ? restBalls : balls;
        toolpath::RestMaterialQuery material;
        std::string status = "无适用的已分配刀具";
        if (!automatic && candidates.empty()) status = flat ? "未指定平底刀" : "未指定曲面球刀";
        const double reference = mainBall > 0 ? mainBall : mainFlat;
        if (region == Region::Rest) {
            status = "没有比已加工参考刀更小的清根球刀";
            std::erase_if(candidates, [&](const Cutter& t) { return t.diameter >= reference; });
        }
        std::vector<toolpath::SurfaceFinishingParams> parameters;
        for (const auto &t : candidates) {
            toolpath::SurfaceFinishingParams p;
            p.region = region;
            p.cuspHeight = cusp;
            p.slopeDegrees = slope;
            p.cutterKind = flat ? toolpath::FinishingCutterKind::Flat : toolpath::FinishingCutterKind::Ball;
            p.diameter = t.diameter;
            p.cuttingLength = t.cuttingEdgeLength;
            p.cornerRadius = t.cornerRadius;
            p.feed = t.horizontalFeed;
            p.plungeFeed = t.verticalFeed;
            p.meshDeflection = std::min(0.05, cusp / 2);
            p.stepOver = std::min(step, t.diameter / 2);
            p.sampleSpacing = std::min({0.5, p.stepOver, t.diameter / 4, std::sqrt(cusp * t.diameter)});
            if (region == Region::Rest) {
                p.previousFlat = mainBall == 0;
                p.previousDiameter = reference;
            }
            parameters.push_back(p);
        }
        if (region == Region::Rest && !parameters.empty()) {
            SurfaceFinishingOperationDefinition next;
            const int lastSequence = MachiningOperationService::operations(job.definition()).back().sequence;
            if (lastSequence == std::numeric_limits<int>::max())
                throw std::runtime_error("工序顺序超出范围");
            next.sequence = lastSequence + 1;
            next.parameters = parameters.front();
            next.setupId = job.definition().finishingOperations.back().setupId;
            material = restStock(next, job.currentFinishingResult());
        }
        std::vector<std::size_t> order(candidates.size());
        std::iota(order.begin(), order.end(), std::size_t{0});
        toolpath::RegionalToolCoverage comparison;
        if (automatic && !flat && candidates.size() > 1) {
            comparison = geometry.compareBallTools(part, setup->setupWorkFrame, parameters, material);
            const auto& hits = comparison.reachable;
            const auto best = *std::max_element(hits.begin(), hits.end());
            // Prefer the larger mill within 2% of the best attainable coverage.
            // If the probes miss a narrow feature, full path generation still tries each tool.
            const auto threshold = best - best / 50;
            std::stable_sort(order.begin(), order.end(), [&](auto a, auto b) {
                if (hits[a] >= threshold && hits[b] >= threshold) return false;
                return hits[a] > hits[b];
            });
        }
        for (auto i : order) {
            const auto& t = candidates[i];
            const auto& p = parameters[i];
            auto result = toolpath::SurfaceFinishing().generate(part, setup->setupWorkFrame, p, nullptr,
                                                                &stock, material, geometry);
            if (result.emptyRegion) {
                status = result.metrics.regionTriangles == 0 ? "无对应区域"
                         : region == Region::Rest            ? "无该刀可去除的已确认残料"
                                                             : "无可达切削段";
                if (result.metrics.regionTriangles == 0)
                    break;
                continue;
            }
            if (!result.ok)
                throw std::runtime_error(result.error);
            capture.tool = &t;
            capture.result = &result;
            if (!SurfaceFinishingMachiningJobService().capture(job, capture, &error))
                throw std::runtime_error(error);
            if (flat)
                mainFlat = std::max(mainFlat, t.diameter);
            else if (region != Region::Rest)
                mainBall = std::max(mainBall, t.diameter);
            auto coverage = result.warning;
            if (comparison.contacts)
                coverage = std::string(region == Region::Rest ? "IPW 余料抽样可补切 " : "选刀抽样可达 ") +
                    std::to_string(comparison.reachable[i]) + "/" + std::to_string(comparison.contacts) +
                    " 点 · " + coverage;
            report.append(oap::JsonObject{{"region", label(region)},
                                          {"tool", t.toolName},
                                          {"coverage", coverage},
                                          {"operation", job.definition().finishingOperations.back().id},
                                          {"moves", int(result.moves.size())}});
            ++added;
            status.clear();
            break;
        }
        if (!status.empty())
            report.append(oap::JsonObject{{"region", label(region)}, {"status", status}});
    }
    if (!added)
        throw std::runtime_error("所选装夹及已分配刀库无法生成可达的分区精加工刀路");
    return report;
}
} // namespace oap::worker
