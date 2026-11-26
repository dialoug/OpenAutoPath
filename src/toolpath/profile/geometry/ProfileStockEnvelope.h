#pragma once

#include "toolpath/profile/geometry/ProfileRegion.h"
#include "toolpath/core/ToolpathExecution.h"

namespace oap::toolpath {
struct ProfileParams;

// Each setup-grid cell stores the highest target surface anywhere in its footprint.
// Empty columns remain accessible at every level. The grid belongs to one planning batch.
struct ProfileStockEnvelope {
    double uMin = 0, vMin = 0, pitch = 0;
    int columns = 0, rows = 0;
    std::vector<double> highest;
    std::vector<double> terraceOffsets;
    Loop2d localWindow;
    static constexpr double meshGuard = 0.03; // axial and radial triangulation allowance, mm

    std::vector<Loop2d> protectedContours(double tipOffset, double floorAllowance,
                                         const ToolpathGenerationControl* control) const;
};

// The seed region supplies the selected wire and lower machining limit.
void prepareProfileStockRegion(ProfileRegion& region, const gp_Ax3& setup,
                               const TopoDS_Shape& target, const TopoDS_Shape& stock,
                               const ProfileParams& params, const ToolpathGenerationControl* control = nullptr);

} // namespace oap::toolpath
