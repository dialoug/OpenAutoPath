// Capture and atomically install hole Job definitions.
#include "support/Identity.h"
#include <vector>
#include <string>
#include "manufacturing/hole/HoleMachiningJobService.h"
#include <utility>
#include <map>
#include <stdexcept>
#include "manufacturing/job/MachiningOperationService.h"
#include "manufacturing/job/MachiningJobStorage.h"

#include "manufacturing/hole/detail/HoleJobTypes.h"
#include "manufacturing/hole/detail/HoleJobFoundation.h"
#include "manufacturing/hole/detail/HoleJobEnablement.h"
#include "manufacturing/hole/detail/HoleJobIdentity.h"
#include "manufacturing/hole/detail/HoleJobOperationOrder.h"
#include "manufacturing/hole/detail/HoleJobActiveIpw.h"

namespace oap::manufacturing {
using namespace hole_job_detail;

void HoleMachiningJobService::replaceSetup(MachiningJob& job, const HoleJobCaptureRequest& request,
                                          MoldSetupFace face) const
{
    if (!request.inputs || !request.generated || !request.automaticSelection || face == MoldSetupFace::Unresolved)
        throw std::invalid_argument("scoped hole capture requires a resolved setup, inputs and toolpath");
    auto def = job.definition();
    std::erase_if(def.holeOperations, [&](const auto& op) { return operationSetupFace(def, op) == face; });
    // Retained targets can cover several source segments of one physical hole.
    // Compact both index spaces before appending the selected setup's new inputs.
    std::map<int,int> sources, physical;
    std::vector<toolpath::HoleMachiningInput> inputs;
    auto retain = [&](int index) {
        auto [it, added] = sources.emplace(index, static_cast<int>(inputs.size()));
        if (added) inputs.push_back(def.recognizedHoles.at(index));
        return it->second;
    };
    for (auto& op : def.holeOperations) {
        for (auto& t : op.targets) {
            t.sourceHoleIndex = retain(t.sourceHoleIndex);
            for (auto& index : t.coveredSourceHoleIndices) index = retain(index);
            t.physicalHoleIndex = physical.emplace(t.physicalHoleIndex, static_cast<int>(physical.size())).first->second;
        }
        op.inputFingerprint = operationFingerprint(def, op);
    }
    const auto retained = def.holeOperations.size();
    const auto ordered = MachiningOperationService::operations(def);
    int sequence = ordered.empty() ? 0 : ordered.back().sequence + 1;
    auto plan = *request.automaticSelection;
    for (auto& batch : plan.batches) {
        if (batch.setupFace != face) throw std::runtime_error("孔刀路与所选装夹方向不符");
        for (auto& task : batch.tasks) {
            task.sourceHoleIndex += inputs.size();
            task.physicalHoleIndex += physical.size();
            for (auto& index : task.coveredSourceHoleIndices) index += inputs.size();
        }
    }
    inputs.insert(inputs.end(), request.inputs->begin(), request.inputs->end());
    def.recognizedHoles = std::move(inputs);
    def.recognizedPhysicalHoleCount = static_cast<int>(physical.size()) + plan.physicalHoleCount;
    def.algorithmId = request.generated->algorithmId;
    auto scoped = request;
    scoped.automaticSelection = &plan;
    addAutomaticDefinitions(def, scoped, generatedState(*request.generated));
    for (std::size_t i = retained; i < def.holeOperations.size(); ++i) {
        auto& op = def.holeOperations[i];
        op.id = "hole-operation-" + oap::randomUuid();
        op.sequence = sequence++;
        op.inputFingerprint = operationFingerprint(def, op);
        const auto setup = std::find_if(def.setups.begin(), def.setups.end(),
            [&](const auto& s) { return s.id == op.setupId; });
        if (setup == def.setups.end() || !setup->confirmation.confirmed) op.state = JobOperationState::NeedsReview;
    }
    MachiningJob checked;
    checked.definition() = std::move(def);
    const auto errors = checked.validationErrors();
    if (!errors.empty()) throw std::runtime_error(errors.front());
    job.definition() = std::move(checked.definition());
    job.clearHoleResult();
}

// 并原子安装到既有 Job（保留槽腔结果与可复用的 IPW 前缀）。

MachiningJob HoleMachiningJobService::capture(
    const HoleJobCaptureRequest& request) const
{
    // 先捕获旧孔工序的稳定身份，用于替换后恢复排序与跨捕获一致性。
    MachiningJob job;
    job.definition() = request.definition;
    MachiningJobDefinition& definition = job.definition();
    definition.schemaVersion = kMachiningJobSchemaVersion;
    const std::vector<StableHoleOperationIdentity>
        previousHoleIdentities = captureStableHoleIdentities(
            definition, definition.recognizedHoles);
    discardOldHoleResources(definition);
    if (!request.inputs || !request.generated || !request.automaticSelection)
        return job;
    const std::vector<toolpath::HoleMachiningInput>& inputs =
        *request.inputs;

    definition.holeParameters = request.generated->effectiveParams;
    definition.algorithmId = request.generated->algorithmId;
    definition.recognizedHoles = inputs;
    definition.recognizedPhysicalHoleCount =
        request.generated->coverage.physicalHoleCount;
    const std::string now =
        oap::utcTimestamp();
    if (definition.createdAt.empty())
        definition.createdAt = now;
    definition.modifiedAt = now;
    const JobOperationState state = generatedState(*request.generated);
    const auto setupBindings = addAutomaticDefinitions(definition, request, state);
    // 恢复跨捕获稳定的工序身份与全局顺序，避免每次识别导致 ID/排序漂移。
    restoreStableHoleIdentityAndGlobalOrder(
        definition, previousHoleIdentities);
    for (HoleOperationDefinition& operation : definition.holeOperations) {
        const SetupDefinition* setup = job.setupById(operation.setupId);
        if (operation.state != JobOperationState::Error &&
            (!setup || !setup->valid ||
             !setup->confirmation.confirmed)) {
            operation.state = JobOperationState::NeedsReview;
        }
    }

    job.setHoleResult(
        bindCapturedRuntimeIdentities(definition, *request.generated, setupBindings),
        MachiningJobStorage::holeExecutionFingerprint(
            definition));
    return job;
}

bool HoleMachiningJobService::capture(
    MachiningJob& job,
    const HoleJobCaptureRequest& request,
    std::string* error) const
{
    // 原子安装：先在副本上捕获并完整校验，全部通过后才替换既有 Job，
    // 失败时原 Job 保持原样，不会出现半更新状态。
    if (error)
        error->clear();
    if (!request.automaticSelection || !request.inputs || !request.generated) {
        if (error) *error = "hole capture requires an automatic tool-library plan and generated result";
        return false;
    }
    MachiningJob candidate = capture(request);
    if (!capturedRuntimeIdentitiesComplete(
            candidate.definition(),
            candidate.runtime().holeResult)) {
        if (error) {
            *error =
                "generated hole toolpath could not bind to stable Job operations";
        }
        return false;
    }
    const std::vector<std::string> errors = candidate.validationErrors();
    if (!errors.empty()) {
        if (error)
            *error = errors.front();
        return false;
    }

    const ActiveIpwPlan activeIpw = captureActiveIpwPlan(job);
    MachiningJob replacement = job;
    replacement.definition() = std::move(candidate.definition());
    replacement.setHoleResult(
        std::move(candidate.runtime().holeResult),
        MachiningJobStorage::holeExecutionFingerprint(
            replacement.definition()));
    if (replacement.hasPocketResult()) {
        toolpath::PocketToolpathBatch retainedPocket =
            replacement.runtime().pocketResult;
        replacement.setPocketResult(
            std::move(retainedPocket),
            MachiningJobStorage::pocketExecutionFingerprint(
                replacement.definition()));
    }
    // 新孔定义若无法重配置 IPW（如前缀被破坏）则整体放弃本次安装。
    if (!restoreActiveIpwPlan(replacement, activeIpw)) {
        if (error)
            *error = "updated hole definitions could not reconfigure IPW";
        return false;
    }
    job = std::move(replacement);
    return true;
}

} // namespace oap::manufacturing
