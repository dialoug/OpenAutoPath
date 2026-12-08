#include "support/Files.h"
#include "support/Utf8Path.h"
#include <format>
#include "support/Json.h"
#include "support/Identity.h"
#include <vector>
#include <string>
#include "Project.h"
#include "Planning.h"
#include "RegionalPlanning.h"
#include "ProfileSimulationCache.h"
#include "Progress.h"
#include "Simulation.h"
#include "toolpath/pocket/simulation/IpwQuality.h"
#include "toolpath/pocket/simulation/StockTargetCache.h"
#include "recognition/FeatureRecognizer.h"
#include "tooling/adapter/hole/HoleMachiningInputMapper.h"
#include "manufacturing/program/MachiningProgramPartitioner.h"
#include "NcReview.h"
#include "toolpath/program/validation/ToolpathProgramValidator.h"
#include "toolpath/core/PocketToolBinding.h"
#include "toolpath/core/simulation/StockModelLoader.h"
#include "toolpath/hole/HoleMachining.h"
#include "toolpath/pocket/program/PocketToolpathExport.h"
#include <map>
#include <memory>
#include <sstream>
#include "manufacturing/finishing/SurfaceFinishingMachiningJobService.h"
#include "manufacturing/hole/HoleMachiningJobService.h"
#include "manufacturing/ipw/IpwExecutor.h"
#include "manufacturing/job/MachiningJobApplicationService.h"
#include "manufacturing/job/MachiningJobStorage.h"
#include "manufacturing/job/MachiningOperationService.h"
#include "manufacturing/pocket/PocketMachiningJobService.h"
#include "manufacturing/profile/ProfileMachiningJobService.h"
#include "toolpath/program/ToolpathProgramExport.h"
#include "tooling/adapter/AssignedToolContext.h"
#include <TopoDS_Iterator.hxx>
#include <TopLoc_Location.hxx>
#include <TopExp_Explorer.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <gp_Quaternion.hxx>
#include <set>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string_view>

namespace oap::worker
{
namespace
{
using namespace manufacturing;
std::string modelHash(const oap::JsonObject &request)
{
    std::string error;
    auto hash = MachiningJobStorage::sourceFileFingerprint(request["model"].toString(), &error);
    if (hash.empty())
        throw std::runtime_error(error);
    return hash;
}
void saveDefinition(const MachiningJobDefinition &def)
{
    reportStage("saving_project");
    std::string error;
    if (!MachiningJobStorage::save("project.oapjob", def, &error))
        throw std::runtime_error(error);
}

// Generated Web operations have one recognized hole and one physical hole.
// Remap the batch-local indices before installing it into the project's global order.
void appendGeneratedHole(MachiningJobDefinition &def, const std::string &file, MoldSetupFace selected)
{
    MachiningJob source;
    auto &add = source.definition();
    std::string error;
    if (!MachiningJobStorage::load(file, add, &error))
        throw std::runtime_error(error);
    if (add.part.sourceFingerprint != def.part.sourceFingerprint || add.recognizedHoles.size() != 1 ||
        add.recognizedPhysicalHoleCount != 1 || add.holeOperations.empty())
        throw std::runtime_error("工序与项目的零件或识别结果不匹配");
    const std::string prefix = oap::randomUuid() + "-";
    const auto operations = MachiningOperationService::operations(def);
    int sequence = operations.empty() ? 0 : operations.back().sequence + 1;
    int holeIndex = -1, physicalIndex = -1;
    const auto &incoming = add.holeOperations.front().targets.at(0);
    for (const auto &op : def.holeOperations)
        for (const auto &target : op.targets)
            if (target.geometryFingerprint == incoming.geometryFingerprint &&
                target.featureId == incoming.featureId)
            {
                holeIndex = target.sourceHoleIndex;
                physicalIndex = target.physicalHoleIndex;
            }
    if (holeIndex < 0)
    {
        holeIndex = static_cast<int>(def.recognizedHoles.size());
        physicalIndex = def.recognizedPhysicalHoleCount++;
        def.recognizedHoles.push_back(add.recognizedHoles.front());
    }
    for (auto controller : add.toolControllers)
    {
        controller.id = prefix + controller.id;
        def.toolControllers.push_back(std::move(controller));
    }
    for (auto op : add.holeOperations)
    {
        const auto *setup = source.setupById(op.setupId);
        if (!setup || (selected != MoldSetupFace::Unresolved && setup->face != selected))
            throw std::runtime_error("工序缺少装夹定义");
        const auto existing = std::find_if(def.setups.begin(), def.setups.end(),
                                           [&](const auto &s) { return s.face == setup->face; });
        if (existing == def.setups.end())
        {
            auto copy = *setup;
            copy.id = prefix + copy.id;
            def.setups.push_back(copy);
            op.setupId = copy.id;
        }
        else
            op.setupId = existing->id;
        op.id = prefix + op.id;
        op.toolControllerId = prefix + op.toolControllerId;
        op.sequence = sequence++;
        op.state = JobOperationState::Dirty;
        for (auto &target : op.targets)
        {
            target.sourceHoleIndex = holeIndex;
            target.physicalHoleIndex = physicalIndex;
            for (auto &covered : target.coveredSourceHoleIndices)
                covered = holeIndex;
        }
        def.holeOperations.push_back(std::move(op));
    }
}
void changePocketTool(MachiningJob& job, const oap::JsonObject& request, const tooling::ToolLibrary& library)
{
    auto& def = job.definition();
    const auto id = request["operation"].toString();
    auto op = std::find_if(def.pocketOperations.begin(), def.pocketOperations.end(),
                           [&](const auto& item) { return item.id == id && item.enabled; });
    if (op == def.pocketOperations.end())
        throw std::runtime_error("请选择已启用的槽腔工序");
    const auto toolId = request["tool"].toString();
    const auto* bit = library.toolById(toolId);
    const auto* slot = library.slotForTool(toolId);
    if (!bit || !slot || !tooling::hasSupportedMillingGeometry(*bit))
        throw std::runtime_error("请选择已分配刀位的铣刀");
    const auto replacement = tooling::makeToolpathToolContext({*bit, *slot});
    const auto& params = op->parameters ? *op->parameters : def.pocketParameters;
    if (params.depth.stepDown > replacement.cuttingEdgeLength)
        throw std::runtime_error("工序层深超过所选刀具刃长");
    const auto oldId = op->toolControllerId;
    op->toolControllerId = "tool-controller-pocket-" + oap::randomUuid();
    def.toolControllers.push_back({op->toolControllerId, library.id(), replacement});
    const auto all = MachiningOperationService::operations(def);
    if (std::none_of(all.begin(), all.end(), [&](const auto& item){return item.toolControllerId == oldId;}))
        std::erase_if(def.toolControllers, [&](const auto& item){return item.id == oldId;});
    op->state = JobOperationState::Dirty;
}

template <class T> void selectOperation(std::vector<T> &operations, const std::string &id)
{
    for (auto &op : operations)
        op.enabled = op.enabled && op.id == id;
}
struct RebuiltOperation
{
    toolpath::ToolpathProgram program;
    toolpath::ToolpathParams params;
    toolpath::ToolpathValidationReport report;
};

RebuiltOperation rebuildFamily(MachiningJob &job, JobOperationKind kind, const StepIndexer &index,
                               const toolpath::HoleRapidPlanningContext &context,
                               const std::string &stockPath, ProfileSimulationCache* cache = nullptr,
                               const RestStockWithPrefix& restStock = {})
{
    reportStage("rebuilding");
    toolpath::ToolpathProgram program;
    toolpath::ToolpathParams params;
    toolpath::ToolpathValidationReport report;
    switch (kind)
    {
    case JobOperationKind::Hole: {
        const auto batch = HoleMachiningJobService().regenerate(job, &context);
        report = batch.validation;
        program = batch.toProgram();
        params = batch.effectiveParams;
        break;
    }
    case JobOperationKind::Pocket: {
        const auto batch = PocketMachiningJobService().regenerate(job, index);
        if (!job.currentPocketResult())
            throw std::runtime_error("槽腔工序重建或验证失败");
        report = batch.validation;
        program = batch.toProgram();
        params = batch.effectiveParams;
        break;
    }
    case JobOperationKind::Profile: {
        ProfileMachiningJobService::SimulationPathLookup lookup;
        if (cache && cache->enabled())
            lookup = [&](const auto& op) { return cache->load(job, op); };
        const auto batch = ProfileMachiningJobService().regenerate(job, index, nullptr, lookup, stockPath);
        if (!batch.failures.empty())
            throw std::runtime_error("外轮廓工序重建失败：" + batch.failures.front().contour.error);
        if (batch.cancelled || !job.hasProfileResult() || !batch.safetyValidation.ok())
            throw std::runtime_error("外轮廓工序重建或验证失败");
        if (cache) cache->store(job);
        report = batch.safetyValidation;
        program = batch.toProgram();
        params = batch.effectiveParams;
        break;
    }
    case JobOperationKind::SurfaceFinishing: {
        const auto batch = SurfaceFinishingMachiningJobService().regenerateWithPrefix(job, index, nullptr, stockPath, restStock);
        if (!job.currentFinishingResult())
            throw std::runtime_error("曲面工序重建失败：" + (batch.validation.issues.empty() ? batch.validation.summary() : batch.validation.issues.front().message));
        report = batch.validation;
        program = batch.toProgram();
        params = batch.effectiveParams;
        break;
    }
    }
    if (program.empty() || !report.ok())
        throw std::runtime_error("工序无有效刀路: " + report.summary());
    return {std::move(program), params, std::move(report)};
}

oap::JsonArray point(const gp_Pnt &p)
{
    return {p.X(), p.Y(), p.Z()};
}

using FixtureReferences = std::vector<const CollisionModelReference*>;

// Older planning jobs could prune a setup while retaining its fixture records.
// A generated setup ID identifies the original face even after that setup is lost.
void recoverFixtureSetups(MachiningJob &job, const toolpath::MoldSetupWorkFrames &frames)
{
    constexpr std::array<std::string_view, 6> faceTokens{
        "posz", "posx", "posy", "negx", "negy", "negz"};
    auto &definition = job.definition();
    std::array<bool, 6> usedIndices{};
    for (const auto &setup : definition.setups)
        usedIndices.at(setup.setupIndex) = true;
    for (const auto &fixture : definition.collisionScene.models)
    {
        const std::string_view id = fixture.setupId;
        const auto prefix = id.rfind("setup-");
        if (prefix == std::string_view::npos || (prefix && id[prefix - 1] != '-') ||
            job.setupById(fixture.setupId))
            continue;
        const auto suffix = id.substr(prefix + 6);
        if (suffix.size() != 6 || suffix[0] < '1' || suffix[0] > '6' || suffix[1] != '-')
            continue;
        const auto token = std::ranges::find(faceTokens, suffix.substr(2));
        if (token == faceTokens.end())
            continue;
        const auto face = static_cast<MoldSetupFace>(token - faceTokens.begin());
        const auto *frame = frames.forFace(face);
        if (!frame || !frame->valid)
            continue;
        auto index = static_cast<std::size_t>(suffix[0] - '1');
        if (usedIndices[index])
        {
            const auto freeIndex = std::ranges::find(usedIndices, false);
            if (freeIndex == usedIndices.end())
                continue;
            index = static_cast<std::size_t>(freeIndex - usedIndices.begin());
        }
        usedIndices[index] = true;
        SetupDefinition setup;
        setup.id = fixture.setupId;
        setup.setupIndex = static_cast<int>(index);
        setup.face = face;
        definition.setups.push_back(std::move(setup));
    }
}

FixtureReferences fixturesForSetup(const MachiningJobDefinition &definition, const std::string &setupId)
{
    FixtureReferences result;
    for (const auto &fixture : definition.collisionScene.models)
        if (!fixture.setupId.empty() && fixture.setupId == setupId)
            result.push_back(&fixture);
    return result;
}

toolpath::HoleRapidPlanningContext fixtureContext(
    const FixtureReferences &fixtures, const toolpath::MoldFaceSetupWorkFrame &frame,
    const oap::JsonObject &files, std::map<std::string, TopoDS_Shape> &shapes)
{
    toolpath::HoleRapidPlanningContext context;
    for (const auto *fixture : fixtures)
    {
        const auto &hash = fixture->sourceFingerprint;
        auto shape = shapes.find(hash);
        if (shape == shapes.end())
        {
            const auto path = files[hash].toString();
            if (path.empty())
                throw std::runtime_error("请上传与项目指纹匹配的夹具 STEP：" + fixture->sourcePath);
            if (MachiningJobStorage::sourceFileFingerprint(path) != hash)
                throw std::runtime_error("夹具 STEP 指纹校验失败：" + fixture->sourcePath);
            const auto loaded = toolpath::StockModelLoader().loadStep(path);
            if (!loaded.ok() || !TopExp_Explorer(loaded.shape, TopAbs_SOLID).More() ||
                !BRepCheck_Analyzer(loaded.shape).IsValid())
                throw std::runtime_error("夹具 STEP 缺少有效的三维实体：" + fixture->sourcePath);
            shape = shapes.emplace(hash, loaded.shape).first;
        }
        constexpr double radians = std::numbers::pi / 180.0;
        gp_Quaternion rotation;
        rotation.SetEulerAngles(gp_Extrinsic_XYZ, fixture->rotationDeg.x * radians,
                                fixture->rotationDeg.y * radians, fixture->rotationDeg.z * radians);
        gp_Trsf pose;
        pose.SetRotation(rotation);
        pose.SetTranslationPart(gp_Vec(fixture->translation.x, fixture->translation.y, fixture->translation.z));
        const auto world = frame.worldToSetupTransform.Inverted() * pose;
        context.collisionScene.addBody(fixture->sourcePath + " [" + fixture->instanceId + "]",
                                       toolpath::CollisionBodyRole::Fixture,
                                       shape->second.Moved(TopLoc_Location(world)));
    }
    return context;
}

struct FixtureAudit {
    oap::JsonArray checks;
    std::string firstFailure;
};

bool supportsFixtureAudit(JobOperationKind kind)
{
    return kind == JobOperationKind::Hole || kind == JobOperationKind::Profile;
}

std::set<JobOperationKind> fixtureAuditFamilies(const MachiningJobDefinition &definition)
{
    std::set<JobOperationKind> kinds;
    for (const auto &op : MachiningOperationService::operations(definition))
        if (op.enabled && supportsFixtureAudit(op.kind) && !fixturesForSetup(definition, op.setupId).empty())
            kinds.insert(op.kind);
    return kinds;
}

FixtureAudit auditFixtures(const MachiningJob &job, std::span<const RebuiltOperation> rebuilt,
                           const oap::JsonObject &request, const toolpath::MoldSetupWorkFrames &frames,
                           const std::string &onlyOperation = {})
{
    FixtureAudit audit;
    const auto operations = MachiningOperationService::operations(job.definition());
    struct PathToCheck {
        const toolpath::ToolpathOperation* operation;
        const toolpath::ToolpathParams* params;
    };
    std::map<std::string, std::vector<PathToCheck>> pathsByOperation;
    for (const auto &family : rebuilt)
        for (const auto &path : family.program.operations)
            pathsByOperation[MachiningOperationService::formalOperationIdForRuntime(job.definition(), path.operationId)]
                .push_back({&path, &family.params});
    const auto files = request["fixtureFiles"].toObject();
    std::map<std::string, TopoDS_Shape> shapes;
    std::map<std::string, toolpath::HoleRapidPlanningContext> contexts;
    for (const auto &op : operations)
    {
        if (!op.enabled || (!onlyOperation.empty() && op.id != onlyOperation))
            continue;
        const auto fixtures = fixturesForSetup(job.definition(), op.setupId);
        if (fixtures.empty())
            continue;
        std::string message;
        std::string status = "unchecked";
        if (!supportsFixtureAudit(op.kind))
            message = "当前夹具扫掠检查支持孔加工和外轮廓";
        else if (!pathsByOperation.contains(op.id))
        {
            message = "工序没有重建出可检查的刀路";
            status = "failed";
        }
        else
        {
            const auto *setup = job.setupById(op.setupId);
            const auto *frame = setup ? frames.forFace(setup->face) : nullptr;
            if (!frame || !frame->valid)
                throw std::runtime_error("夹具绑定的装夹坐标无效：" + op.setupId);
            auto context = contexts.find(op.setupId);
            if (context == contexts.end())
                context = contexts.emplace(op.setupId, fixtureContext(fixtures, *frame, files, shapes)).first;
            const gp_Vec inward = gp_Vec(frame->setupWorkFrame.Direction()).Reversed();
            for (const auto &path : pathsByOperation.at(op.id))
            {
                message = toolpath::checkFixedAxisFixtureClearance(
                    *path.operation, inward, context->second, *path.params);
                if (!message.empty())
                    break;
            }
            status = message.empty() ? "clear" : "failed";
        }
        if (!message.empty() && audit.firstFailure.empty())
            audit.firstFailure = "装夹 " + op.setupId + "，工序 " + op.id + "：" + message;
        audit.checks.append(oap::JsonObject{
            {"setupId", op.setupId}, {"operation", op.id}, {"kind", jobOperationKindId(op.kind)},
            {"status", status}, {"message", message}});
    }
    return audit;
}

ipw::IpwExecutionResult executeProject(MachiningJob &job, const StepIndexer &index,
                                       const toolpath::HoleRapidPlanningContext &context,
                                       std::map<JobOperationKind, toolpath::ToolpathParams> &parameters,
                                       const std::string &stockPath, const ipw::IpwExecutionOptions &options,
                                       const oap::JsonObject &request, const toolpath::MoldSetupWorkFrames &frames,
                                       bool checkFixtures, ProfileSimulationCache* cache, const RestStockWithPrefix& restStock = {},
                                       const toolpath::SurfaceFinishingBatch* completedFinishing = nullptr)
{
    std::set<JobOperationKind> kinds;
    for (const auto &operation : MachiningOperationService::operations(job.definition()))
        if (operation.enabled)
            kinds.insert(operation.kind);
    if (kinds.empty())
        throw std::runtime_error("没有启用的加工工序");
    const auto auditedFamilies = checkFixtures ? fixtureAuditFamilies(job.definition()) : std::set<JobOperationKind>{};
    std::vector<RebuiltOperation> rebuiltForAudit;
    for (auto kind : kinds)
    {
        // The rest-material grid has its own resolution. Only carry the
        // validated paths into this temporary prefix, then simulate as usual.
        if (kind == JobOperationKind::SurfaceFinishing && completedFinishing && !completedFinishing->operations.empty()) {
            job.setFinishingResult(*completedFinishing, MachiningJobStorage::finishingExecutionFingerprint(job.definition()));
            if (const auto* paths = job.currentFinishingResult()) {
                parameters.emplace(kind, paths->effectiveParams);
                continue;
            }
            job.clearFinishingResult();
        }
        auto rebuilt = rebuildFamily(job, kind, index, context, stockPath, cache, restStock);
        parameters.emplace(kind, rebuilt.params);
        if (auditedFamilies.contains(kind))
            rebuiltForAudit.push_back(std::move(rebuilt));
    }
    if (checkFixtures)
    {
        reportStage("checking_fixtures");
        const auto audit = auditFixtures(job, rebuiltForAudit, request, frames);
        if (!audit.firstFailure.empty())
            throw std::runtime_error(audit.firstFailure);
    }
    reportStage("preparing_stock");
    std::vector<TopoDS_Shape> units;
    for (TopoDS_Iterator it(context.obstacleShape); it.More(); it.Next())
        units.push_back(it.Value());
    std::string error;
    auto stock = SurfaceFinishingMachiningJobService::buildPlanningStock(job.definition().stock, units,
                                                                         &error, nullptr, stockPath);
    if (stock.IsNull())
        throw std::runtime_error(error);
    reportStage("simulating");
    const auto simulation = ipw::IpwExecutor().execute(
        job, stock, MachiningJobStorage::definitionFingerprint(job.definition()),
        ipw::kHybridIpwEngineId, options);
    if (!simulation.complete() || !simulation.finalCheckpoint || !simulation.finalCheckpoint->dexelStock)
        throw std::runtime_error("IPW: " + simulation.message);
    return simulation;
}

void selectPrefix(MachiningJobDefinition &def, const std::string &last)
{
    const auto ordered = MachiningOperationService::operations(def);
    const auto end = std::find_if(ordered.begin(), ordered.end(),
                                  [&](const auto &op) { return op.id == last && op.enabled; });
    if (end == ordered.end())
        throw std::runtime_error("请选择已启用的仿真终点工序");
    std::set<std::string> included;
    for (auto it = ordered.begin(); it != end + 1; ++it)
        if (it->enabled)
            included.insert(it->id);
    const auto trim = [&](auto &ops) {
        for (auto &op : ops)
            op.enabled = included.contains(op.id);
    };
    trim(def.holeOperations);
    trim(def.pocketOperations);
    trim(def.profileOperations);
    trim(def.finishingOperations);
}

void selectSetupOperations(MachiningJob& job, MoldSetupFace face)
{
    if (face == MoldSetupFace::Unresolved) return;
    const auto filter = [&](auto& operations) {
        for (auto& op : operations) {
            const auto* setup = job.setupById(op.setupId);
            op.enabled = op.enabled && setup && setup->face == face;
        }
    };
    auto& def = job.definition();
    filter(def.holeOperations);
    filter(def.profileOperations);
    filter(def.pocketOperations);
    filter(def.finishingOperations);
}

void confirmSetups(MachiningJob &job, toolpath::MoldSetupWorkFrames frames, const oap::JsonArray &ids)
{
    auto &def = job.definition();
    std::set<std::string> confirmed;
    for (const auto &setup : def.setups)
        frames.setConfirmed(setup.face, false);
    for (const auto &id : ids)
    {
        const auto setupId = id.toString();
        const auto *setup = job.setupById(setupId);
        if (!setup || !setup->valid || !frames.setConfirmed(setup->face, true))
            throw std::runtime_error("无法确认无效装夹");
        confirmed.insert(setupId);
    }
    MachiningJobApplicationService::captureSetups(
        def, frames, oap::utcTimestamp(),
        "browser-session");
    for (auto &setup : def.setups)
        if (!confirmed.contains(setup.id))
            setup.confirmation = {};
}

oap::JsonArray ncMachiningWarnings(const MachiningJob &job, JobOperationKind kind)
{
    oap::JsonArray warnings;
    if (kind == JobOperationKind::Hole && job.holeResult())
    {
        const auto &batch = *job.holeResult();
        if (!batch.coverage.complete())
            warnings.append(
                oap::JsonObject{{"line", 0}, {"message", std::string(batch.coverage.summary())}});
        if (!batch.productionSafety.complete())
            warnings.append(oap::JsonObject{{"line", 0}, {"message", "刀具装配实体扫掠审计未完成"}});
    }
    if (kind == JobOperationKind::SurfaceFinishing)
        warnings.append(oap::JsonObject{{"line", 0},
                                    {"message", "雕刻刀刃接触采用采样计算，连续刀柄与夹具碰撞仍需复核"}});
    return warnings;
}

oap::JsonObject exportPrograms(const MachiningJob &job, toolpath::MoldSetupWorkFrames frames,
                           const std::map<JobOperationKind, toolpath::ToolpathParams> &parameters)
{
    const auto result = MachiningProgramPartitioner().partition(job);
    if (!result.assembly.ok() && !result.assembly.issues.empty())
        throw std::runtime_error(result.assembly.issues.front().message);
    if (!result.ok())
        throw std::runtime_error(result.issues.empty() ? "没有可导出的程序" : result.issues.front().message);
    const auto operations = MachiningOperationService::operations(job.definition());
    oap::JsonArray programs;
    int ncErrors = 0;
    for (const auto &part : result.partitions)
    {
        const auto op = std::find_if(operations.begin(), operations.end(),
                                     [&](const auto &o) { return o.id == part.formalOperationIds.front(); });
        const auto *controller = job.toolControllerById(part.toolControllerId);
        const auto *setup = job.setupById(part.setupId);
        if (op == operations.end() || !controller || !setup || !setup->confirmation.confirmed)
            throw std::runtime_error("程序缺少工序、刀具或装夹");
        frames.setConfirmed(setup->face, true);
        const auto frame = frames.forFace(setup->face)->machiningSetup();
        auto options = job.definition().post.options;
        const auto filename = std::format("{:03}-{}-T{}.nc", part.index + 1,
                                          toolpath::workCoordinateCode(part.workOffset), part.toolNumber);

        options.programName += " " + filename;
        options.toolId = part.toolId;
        options.toolName = controller->tool.toolName;
        std::string error;
        auto params = parameters.at(op->kind);
        if (op->kind == JobOperationKind::Profile) {
            const auto& profiles = job.definition().profileOperations;
            const auto profile = std::find_if(profiles.begin(), profiles.end(), [&](const auto& item) { return item.id == op->id; });
            params = toolpath::bindPocketToolParameters(profile->parameters.value_or(job.definition().profileParameters), controller->tool);
        }
        if (op->kind == JobOperationKind::Pocket)
        {
            const auto &pockets = job.definition().pocketOperations;
            const auto pocket = std::find_if(pockets.begin(), pockets.end(),
                                             [&](const auto &item) { return item.id == op->id; });
            params = toolpath::bindPocketToolParameters(
                pocket->parameters.value_or(job.definition().pocketParameters), controller->tool);
        }
        const auto validation = toolpath::ToolpathProgramValidator().validate(part.program, params);
        if (!validation.ok())
            throw std::runtime_error(validation.summary());
        std::ostringstream buffer;
        if (!toolpath::ReferenceNcGCodePostProcessor().write(buffer, part.program, params, frame, options,
                                                             error))
            throw std::runtime_error(error);
        const auto nc = buffer.str();
        oap::JsonArray ids;
        for (const auto &id : part.formalOperationIds)
            ids.append(id);
        const auto program = reviewNc(nc, filename, std::string(setup->id),
                                      options.toolName, ids, ncMachiningWarnings(job, op->kind));
        ncErrors += static_cast<int>(program["errors"].toArray().size());
        programs.append(program);
    }
    writeNcReport(programs);
    return {{"programCount", programs.size()}, {"ncErrors", ncErrors}};
}

oap::JsonObject planHoles(MachiningJob &job, MoldSetupFace selected, const Model &model, const StepIndexer &index,
                      const tooling::ToolLibrary &library, const toolpath::MoldSetupWorkFrames &frames,
                      const toolpath::HoleRapidPlanningContext &context)
{
    Bbox bounds;
    for (const auto &unit : model.units)
        bounds.merge(unit.bbox);
    reportStage("recognizing_holes");
    const auto holes = FeatureRecognizer().recognizeHoleGeometries(model, index);
    reportStage("generating");
    auto inputs =
        tooling::HoleMachiningInputMapper().resolve(holes.geometries, bounds, *context.moldFrame);
    if (selected != MoldSetupFace::Unresolved)
        std::erase_if(inputs, [&](const auto& hole) { return hole.setupFace != selected; });
    if (inputs.empty())
        throw std::runtime_error("没有可规划的孔");
    const auto generated =
        tooling::HoleAutomaticToolpath().generate(library, inputs, job.definition().holeParameters, &context);
    if (generated.batch.toProgram().empty() || !generated.batch.validation.ok())
        throw std::runtime_error(generated.batch.diagnostics.empty()
                                     ? generated.batch.validation.summary()
                                     : generated.batch.diagnostics.back().message);
    HoleJobCaptureRequest capture;
    capture.definition = job.definition();
    capture.inputs = &inputs;
    capture.automaticSelection = &generated.selection;
    capture.generated = &generated.batch;
    capture.setupFrames = &frames;
    capture.toolLibraryId = library.id();
    std::string error;
    if (selected != MoldSetupFace::Unresolved)
        HoleMachiningJobService().replaceSetup(job, capture, selected);
    else if (!HoleMachiningJobService().capture(job, capture, &error))
        throw std::runtime_error(error);
    const auto &coverage = generated.batch.coverage;
    oap::JsonArray issues;
    for (const auto &issue : coverage.blockingIssues)
        issues.append(issue.message);
    for (const auto &issue : coverage.warningIssues)
        issues.append(issue.message);
    return {{"input", coverage.inputHoleSegmentCount},
            {"covered", coverage.coveredHoleSegmentCount},
            {"eligible", coverage.sixFaceHoleSegmentCount},
            {"issues", issues}};
}
} // namespace

void captureProject(const oap::JsonObject &request, const tooling::HoleAutomaticToolpathResult &generated,
                    const std::vector<toolpath::HoleMachiningInput> &inputs,
                    const toolpath::MoldSetupWorkFrames &frames, const tooling::ToolLibrary &library)
{
    HoleJobCaptureRequest capture;
    auto &def = capture.definition;
    def.id = oap::randomUuid();
    const std::string name = oap::pathUtf8(oap::utf8Path(request["sourceName"].toString("model.step")).filename());
    def.name = oap::pathUtf8(oap::utf8Path(name).stem());
    def.part.sourcePath = name;
    def.part.sourceFingerprint = modelHash(request);
    def.activeToolLibraryId = library.id();
    def.createdAt = oap::utcTimestamp();
    def.modifiedAt = def.createdAt;
    capture.inputs = &inputs;
    capture.automaticSelection = &generated.selection;
    capture.generated = &generated.batch;
    capture.setupFrames = &frames;
    capture.toolLibraryId = def.activeToolLibraryId;
    manufacturing::MachiningJob job;
    std::string error;
    if (!HoleMachiningJobService().capture(job, capture, &error))
        throw std::runtime_error(error);
    saveDefinition(job.definition());
}

oap::JsonObject processProject(const oap::JsonObject &request, const StepIndexer &index, const Model &model,
                           const tooling::ToolLibrary &library,
                           const toolpath::MoldSetupWorkFrames &modelFrames,
                           const toolpath::HoleRapidPlanningContext &context,
                           const std::filesystem::path &executable)
{
    auto frames = modelFrames;
    const auto selectedFace = requestedSetup(request, frames);
    manufacturing::MachiningJob job;
    const auto action = request["action"].toString();
    // Older servers authorize model-local cache files with cacheFaceBounds.
    const bool cacheProfiles = (action == "plan" || action == "simulate" || action == "replay") &&
        request["cacheProfilePaths"].toBool(request["cacheFaceBounds"].toBool());
    ProfileSimulationCache profileCache(oap::utf8Path(request["model"].toString()).parent_path(),
                                        cacheProfiles ? executable : std::filesystem::path{});
    auto &def = job.definition();
    std::string error;
    if (!request.contains("document") &&
        (request["action"].toString() == "project" || request["action"].toString() == "plan" ||
         request["action"].toString() == "holes"))
    {
        def.id = oap::randomUuid();
        def.part.sourcePath =
            oap::pathUtf8(oap::utf8Path(request["sourceName"].toString("model.step")).filename());
        def.name = oap::pathUtf8(oap::utf8Path(def.part.sourcePath).stem());
        def.part.sourceFingerprint = modelHash(request);
        def.createdAt = oap::utcTimestamp();
        MachiningJobApplicationService::captureSetups(def, frames, {});
    }
    else if (!MachiningJobStorage::deserializeDefinition(
                 oap::JsonDocument(request["document"].toObject()).toJson(), def, &error))
        throw std::runtime_error(error);
    if (def.part.sourceFingerprint != modelHash(request))
        throw std::runtime_error("项目引用的 STEP 指纹与当前模型不一致");
    recoverFixtureSetups(job, frames);
    if (action == "project" && selectedFace != MoldSetupFace::Unresolved)
        MachiningJobApplicationService::ensureSetup(def, static_cast<int>(selectedFace), selectedFace, &frames);
    // Keep imported collision references in portable project versions.
    const auto collisionScene = def.collisionScene;
    MachiningJobApplicationService::rebindLoadedSetups(def, frames);
    def.collisionScene = collisionScene;
    for (const auto &setup : def.setups)
        frames.setConfirmed(setup.face, setup.confirmation.confirmed);
    const auto stockPath = request["stockFile"].toString();
    if (action == "stock")
    {
        const auto expected = request["stockHash"].toString();
        if (stockPath.empty() || expected.empty() ||
            expected != MachiningJobStorage::sourceFileFingerprint(request["stockFile"].toString(), &error))
            throw std::runtime_error("毛坯 STEP 指纹校验失败");
        def.stock.sourceKind = StockSourceKind::StepModel;
        def.stock.sourcePath = oap::pathUtf8(oap::utf8Path(request["stockName"].toString()).filename());
        def.stock.sourceFingerprint = expected;
    }
    const bool usesStock = action == "plan" || action == "rebuild" || action == "simulate" ||
                           action == "export" || action == "holes" || action == "replay";
    if (usesStock && def.stock.sourceKind == StockSourceKind::StepModel && stockPath.empty())
        throw std::runtime_error("请在加工项目中绑定与毛坯指纹匹配的 STEP");
    std::set<std::string> fixtureIds;
    for (const auto &fixture : def.collisionScene.models)
    {
        if (fixture.setupId.empty())
        {
            if (usesStock || action == "fixture-audit")
                throw std::runtime_error("请先处理未绑定到装夹的历史碰撞模型：" + fixture.sourcePath);
            continue;
        }
        const auto *setup = job.setupById(fixture.setupId);
        if (!setup || !setup->valid)
            throw std::runtime_error("夹具 " + fixture.sourcePath + " 引用的装夹缺失或无效：" + fixture.setupId);
        if (fixture.instanceId.empty() ||
            !fixtureIds.insert(fixture.instanceId).second || fixture.sourceFingerprint.size() != 64 ||
            fixture.role != toolpath::CollisionBodyRole::Fixture)
            throw std::runtime_error("夹具引用无效：" + fixture.sourcePath);
    }
    const bool hasFixtures = !fixtureIds.empty();
    // Rebuild the ordered stock prefix in the same scope as the requested paths.
    std::map<int, toolpath::RestMaterialQuery> prefixQueries;
    RestStockWithPrefix restStock = [&](const SurfaceFinishingOperationDefinition& rest,
                                      const toolpath::SurfaceFinishingBatch* completed) -> toolpath::RestMaterialQuery {
        if (const auto found = prefixQueries.find(rest.sequence); found != prefixQueries.end())
            return found->second;
        auto prefix = job;
        selectSetupOperations(prefix, selectedFace);
        const auto& prefixDef = prefix.definition();
        const auto ordered = MachiningOperationService::operations(prefixDef);
        std::string last;
        for (const auto& op : ordered)
            if (op.enabled && op.sequence < rest.sequence) last = op.id;
        const bool hasReference = std::any_of(prefixDef.finishingOperations.begin(), prefixDef.finishingOperations.end(),
            [&](const auto& op) {
                const auto* tool = job.toolControllerById(op.toolControllerId);
                return op.enabled && op.sequence < rest.sequence && op.setupId == rest.setupId && tool &&
                    (rest.parameters.previousFlat ?
                        (op.parameters.region == toolpath::FinishRegion::Floor || op.parameters.region == toolpath::FinishRegion::Wall) :
                        (op.parameters.region == toolpath::FinishRegion::Steep || op.parameters.region == toolpath::FinishRegion::Shallow ||
                         op.parameters.region == toolpath::FinishRegion::Chamfer)) &&
                    std::abs(tool->tool.diameter - rest.parameters.previousDiameter) < 1e-8;
            });
        if (last.empty() || !hasReference)
            throw std::runtime_error("小刀清根缺少本装夹的参考刀具前序，请恢复工序顺序或重新规划");
        selectPrefix(prefix.definition(), last);
        ipw::IpwExecutionOptions options;
        options.budgetEngravingByToolpath = options.budgetProfileByToolpath = options.useOrientedProfileDexel = true;
        options.pocket.zMapResolution = std::max(0.01, rest.parameters.cuspHeight);
        options.pocket.zMapMaxCellCount = 1000000;
        options.hole = options.pocket;
        std::map<JobOperationKind, toolpath::ToolpathParams> parameters;
        auto simulated = executeProject(prefix, index, context, parameters, stockPath, options, request,
                                        frames, false, &profileCache, restStock, completed);
        auto grid = simulated.finalCheckpoint->dexelStock;
        auto occupied = [grid](const gp_Pnt& contact, const gp_Vec& normal, double cusp) {
            // Probe outside the target by more than the cell uncertainty.
            const gp_Vec d(grid->origin(), contact.Translated(normal * (cusp + grid->resolution())));
            double u = d.Dot(grid->uAxis()), v = d.Dot(grid->vAxis()), w = d.Dot(grid->wAxis());
            if (u < grid->uMin() || u >= grid->uMax() || v < grid->vMin() || v >= grid->vMax()) return false;
            auto column = grid->cellIntervalsView(int((u-grid->uMin())/grid->resolution()),
                                                  int((v-grid->vMin())/grid->resolution()));
            return std::any_of(column.begin(), column.end(), [&](const auto& band){return band.lower < w && w < band.upper;});
        };
        prefixQueries.emplace(rest.sequence, occupied);
        return occupied;
    };
    if (action == "fixture-audit")
    {
        selectSetupOperations(job, selectedFace);
        std::vector<RebuiltOperation> rebuiltForAudit;
        for (const auto kind : fixtureAuditFamilies(def))
            rebuiltForAudit.push_back(rebuildFamily(job, kind, index, context, stockPath));
        reportStage("checking_fixtures");
        const auto audit = auditFixtures(job, rebuiltForAudit, request, frames);
        return {{"fixtureChecks", audit.checks}};
    }
    if (request.contains("appendFile"))
        appendGeneratedHole(def, request["appendFile"].toString(), selectedFace);
    if (action == "setups")
        confirmSetups(job, frames, request["confirmedSetups"].toArray());
    oap::JsonObject result;
    if (action == "holes")
        result.insert("holeCoverage", planHoles(job, selectedFace, model, index, library, frames, context));
    if (action == "plan")
    {
        const auto feature = request["feature"].toString();
        if (selectedFace != MoldSetupFace::Unresolved && feature.starts_with("engrave-") &&
            feature != std::string("engrave-") + moldSetupFaceName(selectedFace))
            throw std::runtime_error("雕刻区域与所选装夹方向不符");
        oap::JsonArray profilesWithoutDepth;
        if (request["strategy"] == "regional")
            result.insert("finishingRegions", planRegionalFinishing(job, request, model, index, library, frames,
                context.obstacleShape, restStock));
        else
            planFeature(job, request, model, index, library, frames, context.obstacleShape, profilesWithoutDepth);
        profileCache.store(job);
        if (!profilesWithoutDepth.empty())
            result.insert("profilesWithoutDepth", profilesWithoutDepth);
    }
    if (action == "rebuild" && !request["tool"].toString().empty())
        changePocketTool(job, request, library);
    def.modifiedAt = oap::utcTimestamp();
    saveDefinition(def);
    result.insert("name", def.name);
    if (action == "project" || action == "plan" || action == "setups" || action == "stock" ||
        action == "holes")
        return result;
    if (action == "simulate" || action == "replay" || action == "export")
    {
        // The portable document above keeps every setup and its enabled flags.
        selectSetupOperations(job, selectedFace);
        if (selectedFace != MoldSetupFace::Unresolved) {
            const auto operations = MachiningOperationService::operations(def);
            if (std::none_of(operations.begin(), operations.end(), [](const auto& op) { return op.enabled; }))
                throw std::runtime_error("当前装夹没有已启用的工序");
        }
        const int quality = request["quality"].toInt(5);
        ipw::IpwExecutionOptions options;
        options.budgetEngravingByToolpath = true;
        options.budgetProfileByToolpath = true;
        options.useOrientedProfileDexel = true;
        if (action != "export") {
            if (quality < 1 || quality > 10)
                throw std::runtime_error("仿真质量超出范围");
            // Use the complete enabled project before trimming a prefix so that
            // inspecting a move reproduces the same grid as its project replay.
            double diameter = std::numeric_limits<double>::infinity();
            for (const auto &op : MachiningOperationService::operations(def)) {
                const auto *controller = job.toolControllerById(op.toolControllerId);
                if (op.enabled && controller && controller->tool.diameter > 0)
                    diameter = std::min(diameter, controller->tool.diameter);
            }
            const auto profile = toolpath::ipwSimulationQualityProfile(quality, std::isfinite(diameter) ? diameter : 1.0);
            options.pocket.zMapResolution = profile.requestedResolution;
            options.pocket.zMapMaxCellCount = profile.maximumCellCount;
            options.hole = options.pocket;
        }
        const auto through = request["operation"].toString();
        if ((action == "simulate" || action == "replay") && !through.empty())
            selectPrefix(def, through);
        if (action == "export")
        {
            for (const auto &op : MachiningOperationService::operations(def))
            {
                const auto *setup = job.setupById(op.setupId);
                if (op.enabled && (!setup || !setup->confirmation.confirmed))
                    throw std::runtime_error("请先核对并确认工序的装夹 " + op.setupId);
            }
        }
        std::map<JobOperationKind, toolpath::ToolpathParams> parameters;
        const auto simulation = executeProject(job, index, context, parameters, stockPath, options,
                                               request, frames, action == "export" && hasFixtures,
                                               action == "export" ? nullptr : &profileCache, restStock);
        if (action == "replay") {
            reportStage("building_replay");
            auto replay = replayResult(job, !through.empty(), quality);
            replay.insert("profilePathsReused", profileCache.reused());
            return replay;
        }
        if (action == "export") {
            reportStage("exporting_nc");
            return exportPrograms(job, frames, parameters);
        }
        const auto &target = context.obstacleShape;
        // Each simulation request audits one stock grid. Share exact target bounds
        // with its rasterizer without retaining a second copy of the raster.
        job.runtime().stockTargetCache = std::make_shared<toolpath::StockTargetCache>(
            target, def.part.sourceFingerprint, index.exactBoundsForShape(target, model), 0);
        result = stockResult(job, simulation, request, target);
        result.insert("profilePathsReused", profileCache.reused());
        result.insert("throughOperation", through);
        return result;
    }

    const auto id = request["operation"].toString();
    const auto operations = MachiningOperationService::operations(def);
    const auto it = std::find_if(operations.begin(), operations.end(),
                                 [&](const auto &op) { return op.id == id && op.enabled; });
    if (it == operations.end())
        throw std::runtime_error("请选择已启用的工序");
    if (selectedFace != MoldSetupFace::Unresolved && job.setupById(it->setupId)->face != selectedFace)
        throw std::runtime_error("工序与所选装夹方向不符");
    // Regenerate an isolated copy; publish its updated pocket fingerprint in the complete project.
    auto selected = job;
    auto& subset = selected.definition();
    selectOperation(subset.holeOperations, id);
    selectOperation(subset.pocketOperations, id);
    selectOperation(subset.profileOperations, id);
    selectOperation(subset.finishingOperations, id);
    const auto rebuilt = rebuildFamily(selected, it->kind, index, context, stockPath, nullptr, restStock);
    const auto &[program, params, report] = rebuilt;
    if (hasFixtures && !fixturesForSetup(def, it->setupId).empty())
    {
        const auto *setup = job.setupById(it->setupId);
        if (!setup->confirmation.confirmed)
            throw std::runtime_error("请先核对并确认工序的夹具装夹 " + it->setupId);
        reportStage("checking_fixtures");
        const auto audit = auditFixtures(selected, std::span(&rebuilt, 1), request, frames, id);
        if (!audit.firstFailure.empty())
            throw std::runtime_error(audit.firstFailure);
        result.insert("fixtureChecks", audit.checks);
    }
    if (it->kind == JobOperationKind::Pocket) {
        const auto actual = std::find_if(subset.pocketOperations.begin(), subset.pocketOperations.end(),
                                         [&](const auto& op){ return op.id == id; });
        const auto original = std::find_if(def.pocketOperations.begin(), def.pocketOperations.end(),
                                           [&](const auto& op){ return op.id == id; });
        std::string exportError;
        if (!toolpath::PocketToolpathExport().writeJsonl(selected.currentPocketResult()->operations, params,
                                                         "toolpath.jsonl", exportError))
            throw std::runtime_error(exportError);
        result.insert("pocketJsonl", true);
        *original = *actual;
        saveDefinition(def);
    }
    reportStage("exporting_nc");
    const auto *setup = frames.forFace(program.operations.front().setupFace);
    if (!setup || !setup->valid)
        throw std::runtime_error("装夹坐标无效");
    auto options = def.post.options;
    if (it->kind == JobOperationKind::Pocket) {
        const auto* controller = job.toolControllerById(it->toolControllerId);
        options.toolId = controller->tool.toolId;
        options.toolName = controller->tool.toolName;
    }
    options.programName += " " + id;
    std::string why;
    if (!toolpath::ToolpathProgramExport().writeGCode(program, params, setup->machiningSetup(), options,
                                                      "reference.nc", why))
        throw std::runtime_error(why);
    oap::JsonArray path;
    for (const auto &op : program.operations)
        for (const auto &move : op.moves)
            path.append(oap::JsonArray{point(move.from), point(move.to)});
    const auto data = oap::JsonDocument(path).toJson(oap::JsonDocument::Compact);
    if (!oap::writeFileAtomically("path.json", data))
        throw std::runtime_error("无法写入刀路预览");
    result.insert("operation", id);
    const auto *boundTool = job.toolControllerById(it->toolControllerId);
    const auto toolName = std::string(boundTool ? boundTool->tool.toolName : options.toolName);
    result.insert("tool", toolName);
    result.insert("singleNcReview", true);
    result.insert("ncErrors", reviewSingleNc(toolpath::workCoordinateCode(setup->workOffset), toolName,
                                              {id}, ncMachiningWarnings(selected, it->kind)));
    result.insert("moves", path.size());
    result.insert("validation", std::string(report.summary()));
    return result;
}
} // namespace oap::worker
