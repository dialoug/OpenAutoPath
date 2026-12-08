#include "support/Json.h"
#include <vector>
#include <string>
#include "Planning.h"
#include "Progress.h"
#include "analysis/ModelIndex.h"
#include "analysis/MoldSurfaceClassifier.h"
#include "manufacturing/finishing/SurfaceFinishingMachiningJobService.h"
#include "manufacturing/pocket/PocketMachiningJobService.h"
#include "manufacturing/profile/ProfileMachiningJobService.h"
#include "recognition/FeatureRecognizer.h"
#include "tooling/adapter/AssignedToolContext.h"
#include "tooling/adapter/pocket/PocketAutomaticToolpath.h"
#include "tooling/adapter/profile/ProfileAutomaticToolpath.h"
#include "toolpath/core/PocketToolBinding.h"
#include "toolpath/profile/geometry/ProfileRegionBuilder.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>
#include "analysis/SurfaceClassify.h"

namespace oap::worker
{
using namespace manufacturing;

ThreeAxisWireTraceUseCaseResult traceRegions(const Model &model, const StepIndexer &index,
                                             const std::vector<RecognizedHoleGeometry> &holes)
{
    reportStage("recognizing_regions");
    ModelIndex lookup;
    lookup.build(model);
    ThreeAxisWireTraceRequest request;
    request.model = &model;
    request.stepIndexer = &index;
    request.modelIndex = &lookup;
    for (const auto &h : holes)
        request.recognizedHoleFaceIds.insert(h.sourceFaceIds.begin(), h.sourceFaceIds.end());
    return ThreeAxisWireTraceUseCase().execute(request);
}

namespace
{
const char* direction(const gp_Dir& axis)
{
    if (std::abs(axis.Z()) > .999999) return axis.Z() > 0 ? "+Z" : "-Z";
    if (std::abs(axis.X()) > .999999) return axis.X() > 0 ? "+X" : "-X";
    if (std::abs(axis.Y()) > .999999) return axis.Y() > 0 ? "+Y" : "-Y";
    return "";
}

std::string featureId(const char *kind, const std::string &face, const std::string &wire)
{
    return std::string(kind) + "-" + face + "-" + wire;
}

template <class Source> oap::JsonObject wireFeature(const char *kind, const Source &source, const StepIndexer& index)
{
    oap::JsonArray faces;
    for (const auto &id : source.sourceFaceIds)
        faces.append(id);
    const auto* root = index.faceForId(source.rootFaceId);
    return {{"kind", kind}, {"id", featureId(kind, source.rootFaceId, source.rootWireId)}, {"faces", faces},
            {"setupDirection", root ? faceDirection(*root) : ""}};
}

toolpath::ToolpathToolContext automaticEngravingTool(const tooling::ToolLibrary& library, double step, bool rough)
{
    toolpath::ToolpathToolContext best;
    const auto preferred = rough ? tooling::ToolType::EndMill : tooling::ToolType::BallEndMill;
    std::tuple<int, bool, double, double, int> bestRank;
    for (const auto& assigned : library.assignedTools()) {
        if (!tooling::hasSupportedMillingGeometry(assigned.tool)) continue;
        auto tool = tooling::makeToolpathToolContext(assigned);
        if (!tool.valid || tool.diameter < step || tool.cuttingEdgeLength < step ||
            (rough && tool.cuttingEdgeLength < toolpath::SurfaceFinishingParams{}.maxStepDown) ||
            tool.horizontalFeed <= 0 || tool.verticalFeed <= 0 || tool.spindleSpeed <= 0) continue;
        const int kind = assigned.tool.type == preferred ? 0 : assigned.tool.type == tooling::ToolType::BullNose ? 1 : 2;
        // Prefer a diameter covering two scan pitches within the preferred family.
        const auto rank = std::tuple{kind, tool.diameter < 2 * step, std::abs(tool.diameter - 2 * step),
                                     -tool.cuttingEdgeLength, tool.toolNumber};
        if (!best.valid || rank < bestRank) {
            bestRank = rank;
            best = std::move(tool);
        }
    }
    if (!best.valid) throw std::runtime_error("活动刀库没有满足扫描行距、刃长和切削参数的已分配雕刻铣刀");
    return best;
}
} // namespace

std::string faceDirection(const TopoDS_Face& face)
{
    gp_Pln plane;
    if (!effectivePlane(face, plane)) return {};
    auto normal = plane.Axis().Direction();
    if (face.Orientation() == TopAbs_REVERSED) normal.Reverse();
    return direction(normal);
}

std::string setupDirection(const toolpath::MoldSetupWorkFrames& frames, MoldSetupFace face)
{
    const auto* setup = frames.forFace(face);
    return setup && setup->valid ? direction(setup->setupWorkFrame.Direction()) : "";
}

MoldSetupFace requestedSetup(const oap::JsonObject& request, const toolpath::MoldSetupWorkFrames& frames)
{
    if (!request.contains("setupDirection")) return MoldSetupFace::Unresolved;
    const auto name = request["setupDirection"].toString();
    for (int i = 0; !name.empty() && i < 6; ++i) {
        const auto face = static_cast<MoldSetupFace>(i);
        if (setupDirection(frames, face) == name) return face;
    }
    throw std::runtime_error("无效的 STEP 装夹方向");
}

oap::JsonArray planningFeatures(const ThreeAxisWireTraceUseCaseResult &trace, const StepIndexer& index,
                               const toolpath::MoldSetupWorkFrames& frames)
{
    oap::JsonArray features;
    for (const auto &s : trace.pocketSources)
        features.append(wireFeature("pocket", s, index));
    for (const auto &s : trace.profileSources)
        features.append(wireFeature("profile", s, index));
    for (const auto f : {MoldSetupFace::PositiveZ, MoldSetupFace::NegativeZ, MoldSetupFace::PositiveX,
                         MoldSetupFace::NegativeX, MoldSetupFace::PositiveY, MoldSetupFace::NegativeY})
        features.append(oap::JsonObject{{"kind", "engrave"},
                                    {"id", std::string("engrave-") + moldSetupFaceName(f)},
                                    {"setupDirection", setupDirection(frames, f)}, {"setupFace", static_cast<int>(f)},
                                    {"faces", oap::JsonArray{}}});
    return features;
}

void planFeature(MachiningJob &job, const oap::JsonObject &request, const Model &model, const StepIndexer &index,
                 const tooling::ToolLibrary &library, const toolpath::MoldSetupWorkFrames &frames,
                 const TopoDS_Shape &part, oap::JsonArray &profilesWithoutDepth)
{
    const auto feature = request["feature"].toString();
    const auto selected = requestedSetup(request, frames);
    const bool scoped = selected != MoldSetupFace::Unresolved;
    const auto inSetup = [&](const auto& source) {
        const auto* root = index.faceForId(source.rootFaceId);
        return !scoped || (root && faceDirection(*root) == request["setupDirection"].toString());
    };
    const auto toolId = request["tool"].toString();
    const auto *bit = library.toolById(toolId);
    const auto *slot = library.slotForTool(toolId);
    const bool automatic = request["autoTool"].toBool();
    const bool stockRoughing = feature.starts_with("profile-") && request["strategy"] == "stock-rough";
    const auto stockOptions = request["stockRoughing"].toObject();
    const bool wholeSetup = stockRoughing && stockOptions["wholeSetup"].toBool(true);
    if (automatic && feature.starts_with("profile-") && request["strategy"] == "contour")
        throw std::runtime_error("此策略需要指定铣刀");
    if (!automatic && (!bit || !slot || !tooling::hasSupportedMillingGeometry(*bit)))
        throw std::runtime_error("请选择有有效刀位的铣刀");
    if (stockRoughing && !automatic && bit->type != tooling::ToolType::EndMill)
        throw std::runtime_error("毛坯分层开粗需要平底立铣刀");
    auto tool =
        automatic ? toolpath::ToolpathToolContext{} : tooling::makeToolpathToolContext({*bit, *slot});
    const double step = request["step"].toDouble(1);
    if (!(step > 0 && (automatic || step <= bit->geometry.cuttingEdgeLength)))
        throw std::runtime_error("步距或层深超出刀具范围");
    const auto libraryId = library.id();
    std::string error;
    if (feature.starts_with("engrave-"))
    {
        reportStage("engraving");
        const bool allFaces = feature == "engrave-all";
        const bool rough = request["strategy"] == "rough";
        if (automatic) tool = automaticEngravingTool(library, step, rough);
        std::vector<toolpath::SurfaceFinishingResult> results;
        results.reserve(6);
        std::vector<SurfaceFinishingJobCaptureRequest> captures;
        for (const auto face : {MoldSetupFace::PositiveZ, MoldSetupFace::NegativeZ, MoldSetupFace::PositiveX,
                                MoldSetupFace::NegativeX, MoldSetupFace::PositiveY, MoldSetupFace::NegativeY})
        {
            if (!allFaces && feature != std::string("engrave-") + moldSetupFaceName(face))
                continue;
            const auto *frame = frames.forFace(face);
            if (!frame || !frame->valid)
                throw std::runtime_error("无效雕刻装夹");
            toolpath::SurfaceFinishingParams p;
            p.cutterKind = tool.toolType == "ball_end_mill" ? toolpath::FinishingCutterKind::Ball
                           : tool.toolType == "bull_nose"   ? toolpath::FinishingCutterKind::Bull
                                                           : toolpath::FinishingCutterKind::Flat;
            p.diameter = tool.diameter;
            p.cuttingLength = tool.cuttingEdgeLength;
            p.cornerRadius = tool.cornerRadius;
            p.stepOver = step;
            p.sampleSpacing = std::min(0.5, step);
            p.feed = tool.horizontalFeed;
            p.plungeFeed = tool.verticalFeed;
            SurfaceFinishingJobCaptureRequest capture;
            capture.setupFrames = &frames;
            capture.setupFace = face;
            capture.tool = &tool;
            capture.libraryId = libraryId;
            std::vector<TopoDS_Shape> targets;
            for (const auto &u : model.units)
            {
                if (const auto *shape = index.shapeForUnit(u.unit_id))
                {
                    targets.push_back(*shape);
                    capture.unitIds.push_back(u.unit_id);
                }
            }
            TopoDS_Shape stock;
            if (rough)
            {
                p.mode = toolpath::EngravingMachiningMode::StockRoughingAndFinishing;
                stock = SurfaceFinishingMachiningJobService::buildPlanningStock(
                    job.definition().stock, targets, &error, nullptr,
                    request["stockFile"].toString());
                if (stock.IsNull())
                    throw std::runtime_error(error);
            }
            auto result = toolpath::SurfaceFinishing().generate(part, frame->setupWorkFrame, p, nullptr,
                                                                stock.IsNull() ? nullptr : &stock);
            if (!result.ok)
                throw std::runtime_error(result.error);
            if (allFaces)
            {
                results.push_back(std::move(result));
                capture.result = &results.back();
                captures.push_back(std::move(capture));
                continue;
            }
            capture.result = &result;
            if (!SurfaceFinishingMachiningJobService().capture(job, capture, &error))
                throw std::runtime_error(error);
            return;
        }
        if (!allFaces)
            throw std::runtime_error("未找到雕刻装夹");
        if (!SurfaceFinishingMachiningJobService().replaceFamily(job, captures, &error))
            throw std::runtime_error(error);
        return;
    }
    reportStage("recognizing_holes");
    const auto holes = FeatureRecognizer().recognizeHoleGeometries(model, index);
    const auto trace = traceRegions(model, index, holes.geometries);
    if (!trace.ok())
        throw std::runtime_error(trace.error);
    reportStage("generating");
    tooling::ToolLibrary single(library.id(), library.name());
    if (!automatic && (!single.upsertTool(*bit) || !single.assignToolToSlot(*slot)))
        throw std::runtime_error("刀位无效");
    const auto &planningLibrary = automatic ? library : single;
    const auto frame = MoldCoordinateFrame::fromModel(model);
    const auto capturePocket = [&](const std::vector<toolpath::PocketRegion> &regions,
                                   const std::vector<PocketTargetReference> &sources) {
        auto p = job.definition().pocketParameters;
        if (scoped && std::any_of(regions.begin(), regions.end(), [&](const auto& region) {
                return classifyMoldSetupFace(frame, gp_Vec(region.openDir)) != selected;
            })) throw std::runtime_error("槽腔开口与所选装夹方向不符");
        p.depth.stepDown = step;
        const auto strategy = request["strategy"].toString();
        if (strategy == "zigzag")
            p.clearing.pattern = toolpath::ClearingPattern::ZigZag;
        else if (strategy == "spiral")
            p.clearing.pattern = toolpath::ClearingPattern::Spiral;
        else if (strategy == "freepath")
            p.clearing.pattern = toolpath::ClearingPattern::FreePath;
        else
            p.clearing.pattern = toolpath::ClearingPattern::Offset;
        auto planned = tooling::PocketAutomaticToolpath().generate(planningLibrary, regions, p);
        if (!planned.ok())
            throw std::runtime_error(planned.error.empty() ? "清腔规划失败" : planned.error);
        std::vector<PocketTargetReference> targets;
        for (auto &op : planned.batch.operations)
        {
            const auto sourceIndex = static_cast<std::size_t>(op.sourceRegionIndex);
            targets.push_back(sources.at(sourceIndex));
            targets.back().floorFaceId = regions.at(sourceIndex).floorFaceId;
            op.setupFace = classifyMoldSetupFace(frame, gp_Vec(regions.at(sourceIndex).openDir));
            op.setupIndex = static_cast<int>(op.setupFace);
        }
        PocketJobCaptureRequest capture{&planned.batch.operations, &targets, &planned.batch.effectiveParams,
                                        &frames, libraryId};
        capture.append = feature != "pocket-all";
        if (!capture.append) capture.replaceSetup = selected;
        if (!PocketMachiningJobService().capture(job, capture, &error))
            throw std::runtime_error(error);
    };
    if (feature.starts_with("manual-pocket-") || feature.starts_with("manual-slot-"))
    {
        FeatureInstance instance;
        instance.manual = true;
        instance.kind = feature.starts_with("manual-slot-") ? FeatureKind::Slot : FeatureKind::Pocket;
        const std::string_view prefix = instance.kind == FeatureKind::Slot ? "manual-slot-" : "manual-pocket-";
        instance.floorFaceId = feature.substr(prefix.size());
        instance.faceIds =
            toolpath::PocketRegionBuilder::expandManualFloorSeed(instance.floorFaceId, model, &error);
        if (instance.faceIds.empty())
            throw std::runtime_error(error);
        const auto region = toolpath::PocketRegionBuilder().buildInstance(instance, index, {}, &error);
        if (!region)
            throw std::runtime_error(error);
        PocketTargetReference target;
        target.kind = instance.kind;
        target.sourceFaceIds = instance.faceIds;
        capturePocket({*region}, {std::move(target)});
        return;
    }
    std::vector<toolpath::PocketRegion> pockets;
    std::vector<PocketTargetReference> pocketTargets;
    for (const auto &s : trace.pocketSources)
    {
        if (!inSetup(s)) continue;
        if (feature != "pocket-all" && feature != featureId("pocket", s.rootFaceId, s.rootWireId))
            continue;
        toolpath::RootInnerWirePocketSource source{s.kind,
                                                   s.sourceFaceIds,
                                                   s.rootFaceId,
                                                   s.rootWireId,
                                                   s.allowOpenSectionContours,
                                                   s.openBoundaryFaceCount};
        const auto regions = toolpath::PocketRegionBuilder().buildRootInnerWireRegions({source}, index);
        if (regions.empty())
            throw std::runtime_error("无法建立清腔区域");
        PocketTargetReference target;
        target.sourceKind = PocketRegionSourceKind::RootInnerWire;
        target.kind = s.kind;
        target.sourceFaceIds = s.sourceFaceIds;
        target.rootFaceId = s.rootFaceId;
        target.rootWireId = s.rootWireId;
        target.allowOpenSectionContours = s.allowOpenSectionContours;
        target.openBoundaryFaceCount = s.openBoundaryFaceCount;
        pockets.push_back(regions.front());
        pocketTargets.push_back(std::move(target));
    }
    if (!pockets.empty())
    {
        capturePocket(pockets, pocketTargets);
        return;
    }
    std::vector<toolpath::ProfileRegion> profiles;
    std::vector<ProfileTargetReference> sources;
    const auto seed = std::find_if(trace.profileSources.begin(), trace.profileSources.end(), [&](const auto& s) {
        return feature == featureId("profile", s.rootFaceId, s.rootWireId);
    });
    if (stockRoughing && seed == trace.profileSources.end())
        throw std::runtime_error("请选择一个外轮廓来确定开粗装夹");
    if (seed != trace.profileSources.end() && !inSetup(*seed))
        throw std::runtime_error("外轮廓与所选装夹方向不符");
    for (const auto &s : trace.profileSources)
    {
        if (!inSetup(s)) continue;
        const auto id = featureId("profile", s.rootFaceId, s.rootWireId);
        if (wholeSetup ? (s.axisLabel != seed->axisLabel || s.normalDirection != seed->normalDirection)
                       : (feature != "profile-all" && feature != id))
            continue;
        toolpath::RootOuterWireProfileSource source{
            s.unitId,        s.axisLabel,        s.normalDirection, s.rootFaceId,      s.rootWireId,
            s.sourceFaceIds, s.machiningFaceIds, s.terminalFaceIds, s.mainOuterFaceIds};
        toolpath::ProfileRegionBuildOptions opts;
        opts.useProjectStockDepth = stockRoughing;
        const auto &stock = job.definition().stock;
        opts.stockMarginX = stock.marginX;
        opts.stockMarginY = stock.marginY;
        opts.stockMarginZ = stock.marginZ;
        bool noCuttingDepth = false;
        auto region = toolpath::ProfileRegionBuilder().buildOne(source, index, opts, &error, noCuttingDepth);
        if (!region)
        {
            if (noCuttingDepth && (wholeSetup || feature == "profile-all"))
            {
                profilesWithoutDepth.append(id);
                continue;
            }
            throw std::runtime_error(id + " 无法建立外轮廓区域：" +
                                     (noCuttingDepth ? "侧壁沿加工方向没有正深度" : error));
        }
        ProfileTargetReference target;
        target.axisLabel = s.axisLabel;
        target.normalDirection = s.normalDirection;
        target.sourceFaceIds = s.sourceFaceIds;
        target.machiningFaceIds = s.machiningFaceIds;
        target.terminalFaceIds = s.terminalFaceIds;
        target.mainOuterFaceIds = s.mainOuterFaceIds;
        target.rootFaceId = s.rootFaceId;
        target.rootWireId = s.rootWireId;
        profiles.push_back(std::move(*region));
        sources.push_back(std::move(target));
    }
    if (!profiles.empty())
    {
        auto p = job.definition().profileParameters;
        p.depth.stepDown = step;
        p.profile.machiningMode = request["strategy"].toString() == "contour"
                                      ? toolpath::ProfileMachiningMode::ContourOnly
                                      : toolpath::ProfileMachiningMode::ExternalClearing;
        if (stockRoughing) {
            p.profile.machiningMode = toolpath::ProfileMachiningMode::StockLayerRoughing;
            p.profile.finishPass = false;
            p.depth.useFeatureDepth = true;
            p.depth.finishDepth = 0;
            p.profile.wholeSetup = wholeSetup;
            p.profile.sideAllowance = 0;
            p.profile.roughingAllowance = stockOptions["sideAllowance"].toDouble(0.2);
            p.profile.floorAllowance = stockOptions["floorAllowance"].toDouble(0.2);
            p.profile.localMargin = stockOptions["localMargin"].toDouble(3.0);
            p.profile.leadInLength = p.profile.leadOutLength = 0;
            p.clearing.pattern = toolpath::ClearingPattern::Offset;
            if (!std::isfinite(p.profile.roughingAllowance) || p.profile.roughingAllowance < 0)
                throw std::runtime_error("侧壁留量必须为非负数");

            const auto face = classifyMoldSetupFace(frame, gp_Vec(profiles.front().openDir));
            const auto* setup = frames.forFace(face);
            if (!setup || !setup->valid) throw std::runtime_error("外轮廓开粗装夹无效");
            const auto& axes = setup->setupWorkFrame;
            const gp_Vec normal(axes.Direction());
            std::size_t deepest = 0;
            const auto floor = [&](std::size_t i) {
                return gp_Vec(axes.Location(), profiles[i].frame.Location()).Dot(normal);
            };
            for (std::size_t i = 0; i < profiles.size(); ++i) {
                if (normal.Dot(gp_Vec(profiles[i].openDir)) < 1.0-1.e-6)
                    throw std::runtime_error("选中的外轮廓没有共享同一固定刀轴");
                if (floor(i) < floor(deepest)) deepest = i;
            }
            auto region = std::move(profiles[deepest]);
            auto target = std::move(sources[deepest]);
            ProfileMachiningJobService::prepareStockRoughing(region, index, job.definition().stock,
                axes, p.profile, request["stockFile"].toString());
            profiles.clear();
            profiles.push_back(std::move(region));
            sources.clear();
            sources.push_back(std::move(target));
        } else if (job.definition().profileParameters.profile.machiningMode ==
                   toolpath::ProfileMachiningMode::StockLayerRoughing) {
            p.profile.finishPass = true;
        }
        tooling::ProfileAutomaticToolpathResult planned;
        if (p.profile.machiningMode == toolpath::ProfileMachiningMode::ContourOnly)
        {
            const auto effective = toolpath::bindPocketToolParameters(p, tool);
            planned.batch = toolpath::ProfileToolpathService().generate(profiles, effective, "PROFILE_");
            planned.validation = planned.batch.safetyValidation;
            if (!planned.batch.safetyValidationPerformed)
                throw std::runtime_error("轮廓安全验证未完成");
            if (!planned.batch.failures.empty())
                throw std::runtime_error(planned.batch.failures.front().contour.error);
            for (auto &op : planned.batch.operations)
            {
                op.tool = tool;
                op.finishPass = effective.profile.finishPass;
                op.restMachiningPreviousToolDiameter = effective.clearing.restMachiningPreviousToolDiameter;
            }
        }
        else
            planned = tooling::ProfileAutomaticToolpath().generate(planningLibrary, profiles, p);
        if (!planned.ok())
            throw std::runtime_error(planned.error.empty() ? "外轮廓规划失败" : planned.error);
        std::vector<ProfileTargetReference> targets;
        for (auto &op : planned.batch.operations)
        {
            const auto sourceIndex = static_cast<std::size_t>(op.sourceRegionIndex);
            targets.push_back(sources.at(sourceIndex));
            op.setupFace = classifyMoldSetupFace(frame, gp_Vec(profiles.at(sourceIndex).openDir));
            op.setupIndex = static_cast<int>(op.setupFace);
        }
        ProfileJobCaptureRequest capture{&planned.batch.operations, &targets, &planned.batch.effectiveParams,
                                         &frames, libraryId};
        capture.replaceSetup = selected;
        if (!ProfileMachiningJobService().capture(job, capture, &error))
            throw std::runtime_error(error);
        return;
    }
    if (!profilesWithoutDepth.empty())
        throw std::runtime_error("全部外轮廓候选的侧壁沿加工方向均没有正深度，首个候选为 " +
                                 profilesWithoutDepth.at(0).toString());
    throw std::runtime_error("在此模型中找不到所选加工区域");
}
} // namespace oap::worker
