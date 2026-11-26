#include "toolpath/profile/geometry/ProfileStockEnvelope.h"
#include "toolpath/core/ToolpathParams.h"
#include "clipper2/clipper.h"
#include <BRepBndLib.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace oap::toolpath {
namespace {

void checkCancelled(const ToolpathGenerationControl* control)
{
    if (control && control->cancelled())
        throw std::runtime_error("Stock profile roughing cancelled");
}

Loop2d rectangle(double x0, double y0, double x1, double y1)
{
    Loop2d loop;
    loop.closed = true;
    loop.points = {{x0,y0}, {x1,y0}, {x1,y1}, {x0,y1}};
    loop.signedArea = (x1-x0)*(y1-y0);
    return loop;
}

// Clip a triangle against a row and then each intersected cell. Z is interpolated
// at every intersection, including projected vertical edges and sub-cell ribs.
struct Polygon {
    std::array<gp_XYZ, 8> points;
    int size = 0;
};

Polygon clip(const Polygon& input, int component, double bound, double sign)
{
    Polygon result;
    if (!input.size) return result;
    auto previous = input.points[input.size-1];
    double a = sign * (previous.Coord(component) - bound);
    for (int i = 0; i < input.size; ++i) {
        const auto& current = input.points[i];
        const double b = sign * (current.Coord(component) - bound);
        if ((a < 0 && b > 0) || (a > 0 && b < 0))
            result.points[result.size++] = previous + (current-previous) * (a/(a-b));
        if (b >= 0) result.points[result.size++] = current;
        previous = current;
        a = b;
    }
    return result;
}

void rasterize(ProfileStockEnvelope& grid, const Polygon& triangle, double axialGuard)
{
    const auto span = [](const Polygon& polygon, int component, double origin, double pitch, int count) {
        double low = polygon.points[0].Coord(component), high = low;
        for (int i = 1; i < polygon.size; ++i) {
            low = std::min(low, polygon.points[i].Coord(component));
            high = std::max(high, polygon.points[i].Coord(component));
        }
        const auto index = [&](double p) {
            return static_cast<int>(std::clamp(std::floor((p-origin)/pitch), 0.0, double(count-1)));
        };
        return std::pair{index(low),index(high)};
    };
    const auto [firstRow,lastRow] = span(triangle, 2, grid.vMin, grid.pitch, grid.rows);
    for (int y = firstRow; y <= lastRow; ++y) {
        const double v = grid.vMin + y*grid.pitch;
        const auto strip = clip(clip(triangle, 2, v, 1), 2, v+grid.pitch, -1);
        if (!strip.size) continue;
        const auto [first,last] = span(strip, 1, grid.uMin, grid.pitch, grid.columns);
        for (int x = first; x <= last; ++x) {
            const double u = grid.uMin + x*grid.pitch;
            const auto cell = clip(clip(strip, 1, u, 1), 1, u+grid.pitch, -1);
            auto& height = grid.highest[y*grid.columns+x];
            for (int p = 0; p < cell.size; ++p)
                height = std::max(height, cell.points[p].Z() + axialGuard);
        }
    }
}
} // namespace

void prepareProfileStockRegion(ProfileRegion& region, const gp_Ax3& setup,
                               const TopoDS_Shape& target, const TopoDS_Shape& stock,
                               const ProfileParams& params, const ToolpathGenerationControl* control)
{
    if (target.IsNull() || stock.IsNull() || !std::isfinite(params.floorAllowance) ||
        params.floorAllowance < 0 || !std::isfinite(params.localMargin) || params.localMargin < 0)
        throw std::runtime_error("Invalid stock, target or profile roughing allowance");
    checkCancelled(control);
    const gp_Vec axis(setup.Direction());
    const double floor = gp_Vec(setup.Location(),region.frame.Location()).Dot(axis) + params.floorAllowance;
    gp_Ax3 frame = setup;
    frame.SetLocation(setup.Location().Translated(axis * floor));
    gp_Trsf toLocal;
    toLocal.SetTransformation(frame);
    Bnd_Box bounds;
    BRepBndLib::AddOptimal(BRepBuilderAPI_Transform(stock, toLocal).Shape(), bounds, false, false);
    if (bounds.IsVoid() || bounds.IsOpen()) throw std::runtime_error("Invalid planning stock bounds");
    const auto low = bounds.CornerMin(), high = bounds.CornerMax();
    const double width = high.X()-low.X(), height = high.Y()-low.Y();
    if (high.Z() <= 1e-7 || width <= 0 || height <= 0)
        throw std::runtime_error("No stock above the selected roughing floor");
    auto envelope = std::make_shared<ProfileStockEnvelope>();
    envelope->uMin = low.X();
    envelope->vMin = low.Y();
    envelope->pitch = std::max({0.1, width / 2048, height / 2048});
    envelope->columns = std::max(1, static_cast<int>(std::ceil(width/envelope->pitch)));
    envelope->rows = std::max(1, static_cast<int>(std::ceil(height/envelope->pitch)));
    envelope->highest.assign(envelope->rows * envelope->columns, -std::numeric_limits<double>::infinity());
    Bnd_Box selection;
    for (const auto& point : region.boundary.points)
        selection.Add(OcctAreaAdapter::pointFrom2d(point, region.frame).Transformed(toLocal));
    if (!params.wholeSetup) {
        const auto a = selection.CornerMin(), b = selection.CornerMax();
        envelope->localWindow = rectangle(a.X()-params.localMargin, a.Y()-params.localMargin,
                                          b.X()+params.localMargin, b.Y()+params.localMargin);
    }
    BRepBuilderAPI_Copy copy(target, true, false);
    if (!copy.IsDone()) throw std::runtime_error("Could not copy the complete profile target");
    BRepMesh_IncrementalMesh mesh(copy.Shape(), ProfileStockEnvelope::meshGuard / 2, false, 0.2, false);
    if (!mesh.IsDone()) throw std::runtime_error("Could not mesh the complete profile target");
    std::size_t count = 0;
    for (TopExp_Explorer faces(copy.Shape(), TopAbs_FACE); faces.More(); faces.Next()) {
        checkCancelled(control);
        TopLoc_Location location;
        const auto face = TopoDS::Face(faces.Current());
        const auto triangles = BRep_Tool::Triangulation(face, location);
        // On a plane the triangulated surface has no axial chord error.
        const BRepAdaptor_Surface surface(face);
        const bool planar = surface.GetType() == GeomAbs_Plane;
        const double axialGuard = planar ? 0.0 : ProfileStockEnvelope::meshGuard;
        if (planar) {
            const auto plane = surface.Plane();
            auto normal = plane.Axis().Direction();
            if (face.Orientation() == TopAbs_REVERSED) normal.Reverse();
            if (normal.IsEqual(frame.Direction(), 1.e-9)) {
                const double z = plane.Location().Transformed(toLocal).Z() + params.floorAllowance;
                if (z > 1.e-7 && z < high.Z()-1.e-7) envelope->terraceOffsets.push_back(z);
            }
        }
        if (triangles.IsNull() || !triangles->NbTriangles())
            throw std::runtime_error("A target face has no protective triangulation");
        const auto transform = toLocal * location.Transformation();
        for (int i = 1; i <= triangles->NbTriangles(); ++i) {
            if (++count > 2'000'000) throw std::runtime_error("Profile target triangle budget exceeded");
            if ((count & 255) == 0) checkCancelled(control);
            Polygon triangle;
            for (int j = 1; j <= 3; ++j) {
                const auto p = triangles->Node(triangles->Triangle(i).Value(j)).Transformed(transform);
                if (!std::isfinite(p.X()) || !std::isfinite(p.Y()) || !std::isfinite(p.Z()) ||
                    p.X()<low.X()-1e-6 || p.X()>high.X()+1e-6 || p.Y()<low.Y()-1e-6 ||
                    p.Y()>high.Y()+1e-6 || p.Z()>high.Z()+1e-6)
                    throw std::runtime_error("Profile target lies outside the planning stock envelope");
                triangle.points[triangle.size++] = p.XYZ();
            }
            rasterize(*envelope, triangle, axialGuard);
        }
    }
    if (!count) throw std::runtime_error("No target faces for stock profile roughing");
    region.frame = frame;
    region.openDir = frame.Direction();
    region.depth = high.Z();
    region.stockBoundary = rectangle(low.X(), low.Y(), high.X(), high.Y());
    region.boundary = region.stockBoundary;
    region.useMaterialSectionBoundaryAtEveryDepth = false;
    region.stockEnvelope = std::move(envelope);
}

std::vector<Loop2d> ProfileStockEnvelope::protectedContours(
    double tipOffset, double floorAllowance, const ToolpathGenerationControl* control) const
{
    Clipper2Lib::Paths64 runs;
    const double threshold = tipOffset - floorAllowance + 1.e-8;
    for (int y = 0; y < rows; ++y) {
        if ((y & 31) == 0) checkCancelled(control);
        int x = 0;
        while (x < columns) {
            if (highest[y*columns+x] < threshold) { ++x; continue; }
            const int start = x++;
            while (x < columns && highest[y*columns+x] >= threshold) ++x;
            runs.push_back({{start,y},{x,y},{x,y+1},{start,y+1}});
        }
    }
    Clipper2Lib::Clipper64 clipper;
    clipper.AddSubject(runs);
    Clipper2Lib::PolyTree64 tree;
    if (!clipper.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::NonZero, tree))
        throw std::runtime_error("Could not construct the stock profile protection envelope");
    std::vector<Loop2d> loops;
    for (const auto& outer : tree) {
        Loop2d loop;
        loop.closed = true;
        for (const auto& p : Clipper2Lib::TrimCollinear(outer->Polygon()))
            loop.points.emplace_back(uMin+p.x*pitch, vMin+p.y*pitch);
        loop.signedArea = Clipper2Lib::Area(outer->Polygon()) * pitch*pitch;
        loops.push_back(std::move(loop));
    }
    return loops;
}
} // namespace oap::toolpath
