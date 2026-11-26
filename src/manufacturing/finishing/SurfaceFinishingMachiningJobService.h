#pragma once

#include "analysis/StepIndexer.h"
#include "manufacturing/job/MachiningJob.h"
#include "toolpath/core/setup/MoldSetupWorkFrames.h"

namespace oap::manufacturing {

// Capture receives the complete target unit set used to generate the result.
// An empty replaceOperationId appends a new operation; a nonempty one edits it.
struct SurfaceFinishingJobCaptureRequest {
    const toolpath::SurfaceFinishingResult* result = nullptr;
    const toolpath::ToolpathToolContext* tool = nullptr;
    const toolpath::MoldSetupWorkFrames* setupFrames = nullptr;
    MoldSetupFace setupFace = MoldSetupFace::Unresolved;
    std::vector<std::string> unitIds;
    std::string replaceOperationId;
    std::string libraryId;
};

using RestStockProvider = std::function<toolpath::RestMaterialQuery(const SurfaceFinishingOperationDefinition&)>;
// Completed paths belong to the same planning request. A single-operation
// rebuild can supply an empty or incomplete prefix.
using RestStockWithPrefix = std::function<toolpath::RestMaterialQuery(
    const SurfaceFinishingOperationDefinition&, const toolpath::SurfaceFinishingBatch*)>;
class SurfaceFinishingMachiningJobService {
public:
    // Reconstructs only the persistent planning stock. Simulation overrides and
    // IPW runtime checkpoints are deliberately not inputs. External STEP content
    // is checked and its identity is recorded on the candidate definition.
    static TopoDS_Shape buildPlanningStock(
        StockDefinition& stock, const std::vector<TopoDS_Shape>& completeTargetUnits,
        std::string* error = nullptr,
        const toolpath::ToolpathGenerationControl* control = nullptr,
        const std::string& resolvedStockPath = {});
    bool capture(MachiningJob& job, const SurfaceFinishingJobCaptureRequest& request,
                 std::string* error = nullptr) const;
    // Atomically replaces all engraving faces, retaining IDs and sequence for
    // existing matching faces and preserving all other operation families.
    bool replaceFamily(MachiningJob& job,
        const std::vector<SurfaceFinishingJobCaptureRequest>& requests,
        std::string* error = nullptr) const;
    toolpath::SurfaceFinishingBatch regenerate(
        MachiningJob& job, const StepIndexer& indexer,
        const toolpath::ToolpathGenerationControl* control = nullptr,
        const std::string& resolvedStockPath = {}, const RestStockProvider& restStock = {}) const;
    toolpath::SurfaceFinishingBatch regenerateWithPrefix(
        MachiningJob& job, const StepIndexer& indexer, const toolpath::ToolpathGenerationControl* control,
        const std::string& resolvedStockPath, const RestStockWithPrefix& restStock) const;
    static std::string operationFingerprint(
        const MachiningJobDefinition& definition,
        const SurfaceFinishingOperationDefinition& operation);
};

} // namespace oap::manufacturing
