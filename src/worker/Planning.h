#pragma once
#include "support/Json.h"
#include <vector>
#include "analysis/HoleGeometry.h"
#include "manufacturing/job/MachiningJob.h"
#include "recognition/ThreeAxisWireTraceUseCase.h"
#include "tooling/library/ToolLibrary.h"
#include "toolpath/core/setup/MoldSetupWorkFrames.h"

namespace oap::worker
{
ThreeAxisWireTraceUseCaseResult traceRegions(const Model &model, const StepIndexer &index,
                                             const std::vector<RecognizedHoleGeometry> &holes);
std::string setupDirection(const toolpath::MoldSetupWorkFrames&, MoldSetupFace);
MoldSetupFace requestedSetup(const oap::JsonObject&, const toolpath::MoldSetupWorkFrames&);
std::string faceDirection(const TopoDS_Face&);
oap::JsonArray planningFeatures(const ThreeAxisWireTraceUseCaseResult &trace, const StepIndexer&,
                               const toolpath::MoldSetupWorkFrames&);
void planFeature(manufacturing::MachiningJob &job, const oap::JsonObject &request, const Model &model,
                 const StepIndexer &index, const tooling::ToolLibrary &library,
                 const toolpath::MoldSetupWorkFrames &frames, const TopoDS_Shape &part,
                 oap::JsonArray &profilesWithoutDepth);
} // namespace oap::worker
