#pragma once
#include "Planning.h"
#include "manufacturing/finishing/SurfaceFinishingMachiningJobService.h"

namespace oap::worker {
oap::JsonArray planRegionalFinishing(manufacturing::MachiningJob &job, const oap::JsonObject &request,
                                     const Model &model, const StepIndexer &index,
                                     const tooling::ToolLibrary &library,
                                     const toolpath::MoldSetupWorkFrames &frames, const TopoDS_Shape &part,
                                     const manufacturing::RestStockWithPrefix &restStock);
}
