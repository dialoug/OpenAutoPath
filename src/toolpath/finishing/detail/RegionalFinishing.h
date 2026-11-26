#pragma once
#include "SurfaceFinishingMesh.h"

namespace oap::toolpath::finishing_detail {
class ProjectionIndex;
RegionalToolCoverage compareBallTools(const SurfaceMesh&, std::unique_ptr<ProjectionIndex>&, const gp_Ax3&,
    const std::vector<SurfaceFinishingParams>&, const RestMaterialQuery&);
void regionalPaths(const SurfaceMesh &, std::unique_ptr<ProjectionIndex>&, const gp_Ax3 &, const SurfaceFinishingParams &,
                   const SurfaceMesh *stock, const RestMaterialQuery &, const ToolpathGenerationControl *,
                   SurfaceFinishingResult &);
}
