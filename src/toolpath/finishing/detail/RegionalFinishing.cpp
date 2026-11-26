#include "RegionalFinishing.h"
#include "ProjectionIndex.h"
#include "toolpath/core/ToolpathParallel.h"

#include <ballcutter.hpp>
#include <cylcutter.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace oap::toolpath {
const char *finishingAlgorithm(const SurfaceFinishingParams &p) {
    switch (p.region) {
    case FinishRegion::Floor:
        return "regional.flat-floor.v1";
    case FinishRegion::Wall:
        return "regional.wall-contour.v1";
    case FinishRegion::Chamfer:
        return "regional.chamfer-contour.v1";
    case FinishRegion::Shallow:
        return "regional.shallow-parallel.v1";
    case FinishRegion::Steep:
        return "regional.steep-waterline.v1";
    case FinishRegion::Rest:
        return "regional.ipw-rest.v1";
    default:
        return p.mode == EngravingMachiningMode::StockRoughingAndFinishing
                   ? kOpenCamLibStockEngravingAlgorithmId
                   : kOpenCamLibSurfaceFinishingAlgorithmId;
    }
}

bool validRegionParameters(const SurfaceFinishingParams &p) {
    if (p.region == FinishRegion::Whole)
        return true;
    const bool flatTool = p.region == FinishRegion::Floor || p.region == FinishRegion::Wall;
    return p.region >= FinishRegion::Floor && p.region <= FinishRegion::Rest &&
           p.mode == EngravingMachiningMode::FinishOnly && p.allowance == 0 &&
           p.cutterKind == (flatTool ? FinishingCutterKind::Flat : FinishingCutterKind::Ball) &&
           p.slopeDegrees >= 1 && p.slopeDegrees <= 89 && p.cuspHeight >= 0.001 && p.cuspHeight <= 1 &&
           p.cuspHeight < p.diameter * 0.5 &&
           (p.region == FinishRegion::Rest ? p.previousDiameter > p.diameter && p.previousDiameter <= 1e5
                                           : p.previousDiameter == 0 && !p.previousFlat);
}

namespace finishing_detail {
namespace {
using Segment = std::array<gp_Pnt, 2>;
struct Slice {
    Segment contact;
    gp_Vec normal;
};

gp_Pnt toWorld(const gp_Pnt &p, const gp_Ax3 &frame) {
    return frame.Location().Translated(gp_Vec(frame.XDirection()) * p.X() +
                                       gp_Vec(frame.YDirection()) * p.Y() +
                                       gp_Vec(frame.Direction()) * p.Z());
}

// Offset from a point of contact to the cutter tip. A small outward offset
// avoids an ambiguous exactly tangent cylinder/vertical-wall intersection.
gp_Pnt tipAt(const gp_Pnt &contact, const gp_Vec &normal, double radius, bool ball) {
    if (ball)
        return contact.Translated(normal * radius - gp_Vec(0, 0, radius));
    gp_Vec side(normal.X(), normal.Y(), 0);
    if (side.SquareMagnitude() < 1e-12)
        return contact;
    return contact.Translated(side.Normalized() * (radius + 1e-7));
}

std::optional<FinishRegion> visibleRegion(const ocl::Triangle& t, FinishRegion faceRegion, double slopeCos) {
    if (t.n.z < -1e-7) return {};
    if (faceRegion == FinishRegion::Whole)
        return t.n.z > slopeCos ? FinishRegion::Shallow : FinishRegion::Steep;
    return faceRegion;
}

double cutterDropZ(const ProjectionIndex& obstacle, double minZ, const gp_Pnt& tip, const ocl::MillingCutter& tool) {
    ocl::CLPoint point(tip.X(), tip.Y(), minZ - tool.getDiameter() - 1);
    obstacle.drop(point, tool);
    if (!std::isfinite(point.z) || point.getCC().type == ocl::ERROR)
        throw std::runtime_error("Invalid regional cutter projection.");
    return point.z;
}

bool exceedsFlute(const SurfaceMesh& mesh, const gp_Pnt& tip, const SurfaceFinishingParams& p) {
    return mesh.maxZ - tip.Z() > p.cuttingLength + p.meshDeflection;
}

std::unique_ptr<ocl::MillingCutter> referenceTool(const SurfaceFinishingParams& p) {
    const double length = std::max(p.cuttingLength, p.previousDiameter);
    if (p.previousFlat) return std::make_unique<ocl::CylCutter>(p.previousDiameter, length);
    return std::make_unique<ocl::BallCutter>(p.previousDiameter, length);
}

bool hasMaterial(const gp_Ax3& frame, const gp_Pnt& contact, const gp_Vec& n, double cusp,
                 const RestMaterialQuery& material) {
    const gp_Vec normal = gp_Vec(frame.XDirection()) * n.X() + gp_Vec(frame.YDirection()) * n.Y() +
        gp_Vec(frame.Direction()) * n.Z();
    return material(toWorld(contact, frame), normal, cusp);
}

std::optional<Segment> intersect(const ocl::Triangle &t, bool level, double plane) {
    Segment points;
    int hits = 0;
    for (int i = 0; i < 3; ++i) {
        const auto &a = t.p[i], &b = t.p[(i + 1) % 3];
        double u = level ? a.z : a.y, v = level ? b.z : b.y;
        if ((u <= plane) == (v <= plane))
            continue;
        auto p = a + (b - a) * ((plane - u) / (v - u));
        points[hits++] = gp_Pnt(p.x, p.y, p.z);
    }
    if (hits != 2 || points[0].SquareDistance(points[1]) < 1e-16)
        return {};
    return points;
}

using Endpoint = std::array<long long, 3>;
Endpoint key(const gp_Pnt &p) {
    return {std::llround(p.X() * 1e7), std::llround(p.Y() * 1e7), std::llround(p.Z() * 1e7)};
}
} // namespace

RegionalToolCoverage compareBallTools(const SurfaceMesh& mesh, std::unique_ptr<ProjectionIndex>& obstacle,
    const gp_Ax3& frame, const std::vector<SurfaceFinishingParams>& candidates, const RestMaterialQuery& material) {
    const auto& p = candidates.front();
    const bool rest = p.region == FinishRegion::Rest;
    const double slopeCos = std::cos(p.slopeDegrees * std::numbers::pi / 180.0);
    struct WeightedTriangle { const ocl::Triangle* triangle; double cumulativeArea; };
    std::vector<WeightedTriangle> triangles;
    std::size_t index = 0;
    double area = 0;
    for (const auto& t : mesh.surface.tris) {
        const auto region = visibleRegion(t, mesh.faceRegions.at(index++).region, slopeCos);
        if (!region || (!rest && *region != p.region)) continue;
        const auto ab = t.p[1] - t.p[0], ac = t.p[2] - t.p[0];
        area += gp_Vec(ab.x, ab.y, ab.z).Crossed(gp_Vec(ac.x, ac.y, ac.z)).Magnitude() * .5;
        triangles.push_back({&t, area});
    }
    RegionalToolCoverage score{0, std::vector<std::size_t>(candidates.size())};
    if (area <= 0) return score;
    // Equal-area strata keep finely tessellated patches from dominating the vote.
    // Two low-discrepancy coordinates place distinct probes even on one large facet.
    struct Contact { gp_Pnt point; gp_Vec normal; };
    const std::size_t budget = rest ? 8192 : 2048;
    std::vector<Contact> probes;
    probes.reserve(budget);
    auto triangle = triangles.begin();
    for (std::size_t i = 0; i < budget; ++i) {
        const double position = area * ((i + .5) / budget);
        while (triangle->cumulativeArea < position) ++triangle;
        const auto& t = *triangle->triangle;
        const double u = std::sqrt(std::fmod((i + 1) * .7548776662466927, 1.0));
        const double v = std::fmod((i + 1) * .5698402909980532, 1.0);
        const auto at = t.p[0] + (t.p[1] - t.p[0]) * (u * (1 - v)) + (t.p[2] - t.p[0]) * (u * v);
        Contact probe{gp_Pnt(at.x, at.y, at.z), gp_Vec(t.n.x, t.n.y, t.n.z)};
        if (!rest || hasMaterial(frame, probe.point, probe.normal, p.cuspHeight, material))
            probes.push_back(probe);
    }
    score.contacts = probes.size();
    if (!score.contacts) return score;
    if (!obstacle) obstacle = std::make_unique<ProjectionIndex>(mesh.surface);
    toolpathParallelForBudgeted(candidates.size(), [&](std::size_t i) {
        const auto& candidate = candidates[i];
        ocl::BallCutter cutter(candidate.diameter, candidate.cuttingLength);
        auto prior = rest ? referenceTool(candidate) : nullptr;
        std::size_t reachable = 0;
        for (const auto& probe : probes) {
            const auto tip = tipAt(probe.point, probe.normal, candidate.diameter / 2, true);
            if (exceedsFlute(mesh, tip, candidate) ||
                cutterDropZ(*obstacle, mesh.minZ, tip, cutter) > tip.Z() + p.meshDeflection) continue;
            if (rest) {
                const auto old = tipAt(probe.point, probe.normal, p.previousDiameter / 2, !p.previousFlat);
                if (cutterDropZ(*obstacle, mesh.minZ, old, *prior) <= old.Z() + p.cuspHeight + p.meshDeflection)
                    continue;
            }
            ++reachable;
        }
        score.reachable[i] = reachable;
    });
    return score;
}

void regionalPaths(const SurfaceMesh &mesh, std::unique_ptr<ProjectionIndex>& obstacle,
                   const gp_Ax3 &frame, const SurfaceFinishingParams &p,
                   const SurfaceMesh *stock, const RestMaterialQuery &material,
                   const ToolpathGenerationControl *control, SurfaceFinishingResult &out) {
    const double r = p.diameter / 2;
    const bool ball = p.cutterKind == FinishingCutterKind::Ball;
    const bool rest = p.region == FinishRegion::Rest;
    if (rest && !material)
        throw std::runtime_error("Rest finishing requires the preceding material checkpoint.");
    const double angle = p.slopeDegrees * std::numbers::pi / 180.0;
    const double slopeCos = std::cos(angle);
    // Chord width at target cusp on a locally planar surface. Projecting it
    // onto Y or Z bounds surface spacing over the corresponding slope range.
    const double chord = 2 * std::sqrt(p.cuspHeight * (2 * r - p.cuspHeight));
    const double pitchRaster = ball ? chord * std::cos(angle) : p.stepOver;
    const double pitchLevel = ball ? chord * std::sin(angle) : std::min(p.cuttingLength, p.stepOver);
    const double safe = std::max(mesh.maxZ, stock ? stock->maxZ : mesh.maxZ) + p.safeClearance;
    out.safePlaneOffset = safe;

    std::vector<Slice> slices;
    struct Patch {
        double low = std::numeric_limits<double>::infinity();
        double high = -std::numeric_limits<double>::infinity();
        std::vector<const ocl::Triangle *> triangles;
    };
    std::map<std::pair<std::size_t, FinishRegion>, Patch> patches;
    std::size_t index = 0;
    for (const auto &t : mesh.surface.tris) {
        checkCancellation(control);
        auto [faceRegion, face] = mesh.faceRegions.at(index++);
        const auto visible = visibleRegion(t, faceRegion, slopeCos);
        if (!visible || (!rest && *visible != p.region)) continue;
        const auto region = *visible;
        ++out.metrics.regionTriangles;
        bool level = region != FinishRegion::Floor && region != FinishRegion::Shallow;
        auto &patch = patches[{face, region}];
        patch.low = std::min(patch.low, level ? t.bb.minpt.z : t.bb.minpt.y);
        patch.high = std::max(patch.high, level ? t.bb.maxpt.z : t.bb.maxpt.y);
        patch.triangles.push_back(&t);
    }
    for (const auto &[patchKey, patch] : patches) {
        const auto region = patchKey.second;
        bool level = region != FinishRegion::Floor && region != FinishRegion::Shallow;
        // A shallow planar chamfer needs a smaller Z increment than a steep wall.
        double pitch = level ? pitchLevel : pitchRaster;
        if (region == FinishRegion::Chamfer)
            pitch = chord * std::sqrt(std::max(1e-10, 1 - std::pow(patch.triangles.front()->n.z, 2)));
        if (patch.high - patch.low < 1e-10)
            continue;
        double rows = std::ceil((patch.high - patch.low) / pitch);
        if (rows > p.maxSamples)
            throw std::runtime_error("Regional finishing row budget exceeded.");
        pitch = (patch.high - patch.low) / std::max(1.0, rows);
        for (auto *triangle : patch.triangles) {
            const auto &t = *triangle;
            double lo = level ? t.bb.minpt.z : t.bb.minpt.y;
            double hi = level ? t.bb.maxpt.z : t.bb.maxpt.y;
            if (hi - lo < 1e-10)
                continue;
            double plane = patch.low + (std::ceil((lo - patch.low) / pitch - 0.5) + 0.5) * pitch;
            for (; plane < hi; plane += pitch) {
                if (slices.size() >= p.maxSamples || plane + pitch <= plane)
                    throw std::runtime_error("Regional finishing slice budget exceeded.");
                if (auto s = intersect(t, level, plane))
                    slices.push_back({*s, gp_Vec(t.n.x, t.n.y, t.n.z)});
            }
        }
    }
    if (slices.empty()) {
        out.emptyRegion = true;
        return;
    }

    if (!obstacle)
        obstacle = std::make_unique<ProjectionIndex>(mesh.surface);
    std::unique_ptr<ocl::MillingCutter> cutter;
    if (ball)
        cutter = std::make_unique<ocl::BallCutter>(p.diameter, p.cuttingLength);
    else
        cutter = std::make_unique<ocl::CylCutter>(p.diameter, p.cuttingLength);
    auto prior = rest ? referenceTool(p) : nullptr;

    struct Counts { std::size_t queries = 0, shortFlute = 0, interference = 0; };
    const auto drop = [&](const gp_Pnt &at, const ocl::MillingCutter &tool, Counts& counts, std::size_t limit) {
        if (counts.queries >= limit)
            throw std::runtime_error("Regional projection sample budget exceeded.");
        ++counts.queries;
        return cutterDropZ(*obstacle, mesh.minZ, at, tool);
    };
    std::size_t contacts = 0, shortFlute = 0, interference = 0;
    const auto reachable = [&](const gp_Pnt &contact, const gp_Vec &n, Counts& counts,
                               std::size_t remaining) -> std::optional<gp_Pnt> {
        gp_Pnt tip = tipAt(contact, n, r, ball);
        if (exceedsFlute(mesh, tip, p)) {
            ++counts.shortFlute;
            return {};
        }
        const double limit = drop(tip, *cutter, counts, remaining);
        if (limit > tip.Z() + p.meshDeflection) {
            ++counts.interference;
            return {};
        }
        tip.SetZ(std::max(tip.Z(), limit));
        if (rest) {
            auto old = tipAt(contact, n, p.previousDiameter / 2, !p.previousFlat);
            if (drop(old, *prior, counts, remaining) <= old.Z() + p.cuspHeight + p.meshDeflection)
                return {};
        }
        return tip;
    };
    // Join tessellation edges only when their cutter locations coincide.
    std::multimap<Endpoint, std::pair<std::size_t, int>> ends;
    for (std::size_t i = 0; i < slices.size(); ++i)
        for (int j = 0; j < 2; ++j)
            ends.emplace(key(tipAt(slices[i].contact[j], slices[i].normal, r, ball)), std::pair{i, j});
    std::vector<bool> used(slices.size());
    std::optional<gp_Pnt> last, lastSafe;
    auto emit = [&](ToolpathMoveType type, const gp_Pnt &a, const gp_Pnt &b, double feed) {
        if (a.SquareDistance(b) < 1e-18)
            return;
        if (out.moves.size() >= p.maxMoves)
            throw std::runtime_error("Regional move budget exceeded.");
        ToolpathMove move;
        move.type = type;
        move.from = toWorld(a, frame);
        move.to = toWorld(b, frame);
        move.feed = feed;
        move.loopSequence = static_cast<int>(out.metrics.segmentCount);
        out.moves.push_back(move);
        out.primitives.push_back(makeLinearPrimitive(move));
    };
    auto retract = [&] {
        if (!last)
            return;
        lastSafe = gp_Pnt(last->X(), last->Y(), safe);
        emit(ToolpathMoveType::Retract, *last, *lastSafe, 0);
        last.reset();
    };
    // Stream the original traversal through a bounded window. Workers only
    // project geometry. Material queries and move emission keep their original order.
    enum class Position { ChainStart, SliceStart, Midpoint, End };
    struct Sample {
        gp_Pnt contact;
        const gp_Vec* normal;
        Position position;
        std::optional<gp_Pnt> tip;
    };
    constexpr std::size_t window = 8192, grain = 32;
    std::vector<Sample> samples;
    samples.reserve(window);
    std::optional<gp_Pnt> from, mid;
    std::mutex cancellationMutex;
    auto flush = [&] {
        if (samples.empty()) return;
        const auto remaining = p.maxSamples - out.metrics.sampleCount;
        // The last window may exhaust the budget. Use a single counter there
        // so even a second drop for the reference cutter respects the hard cap.
        const auto blockSize = samples.size() > remaining / (rest ? 2u : 1u) ? samples.size() : grain;
        const auto blocks = (samples.size() + blockSize - 1) / blockSize;
        std::vector<Counts> counts(blocks);
        {
            ToolpathParallelScope scope(control);
            const auto extra = toolpathParallelismFor(blocks) - 1;
            ToolpathParallelLease lease(control, extra, extra);
            out.metrics.projectionWorkerCount = std::max(out.metrics.projectionWorkerCount, lease.parallelism());
            toolpathParallelForWorkers(blocks, lease.parallelism(), [&](std::size_t block) {
                Counts local;
                const auto begin = block * blockSize;
                const auto end = std::min(begin + blockSize, samples.size());
                for (auto k = begin; k < end; ++k) {
                    if (control && control->isCancellationRequested && (k - begin) % grain == 0) {
                        std::lock_guard lock(cancellationMutex);
                        checkCancellation(control);
                    }
                    auto& sample = samples[k];
                    sample.tip = reachable(sample.contact, *sample.normal, local, remaining);
                }
                counts[block] = local;
            });
        }
        for (const auto& count : counts) {
            out.metrics.sampleCount += count.queries;
            shortFlute += count.shortFlute;
            interference += count.interference;
        }
        contacts += samples.size();
        for (auto& sample : samples) {
            if (rest && sample.tip) {
                if (!hasMaterial(frame, sample.contact, *sample.normal, p.cuspHeight, material))
                    sample.tip.reset();
            }
            switch (sample.position) {
            case Position::ChainStart:
                retract();
                [[fallthrough]];
            case Position::SliceStart:
                from = sample.tip;
                break;
            case Position::Midpoint:
                mid = sample.tip;
                break;
            case Position::End:
                if (from && mid && sample.tip) {
                    if (!last || last->SquareDistance(*from) > 1e-14) {
                        retract();
                        gp_Pnt entry(from->X(), from->Y(), safe);
                        if (lastSafe)
                            emit(ToolpathMoveType::Rapid, *lastSafe, entry, 0);
                        ++out.metrics.segmentCount;
                        emit(ToolpathMoveType::Plunge, entry, *from, p.plungeFeed);
                    }
                    emit(ToolpathMoveType::Cut, *from, *mid, p.feed);
                    emit(ToolpathMoveType::Cut, *mid, *sample.tip, p.feed);
                    last = sample.tip;
                } else
                    retract();
                from = sample.tip;
                break;
            }
        }
        samples.clear();
    };
    auto queue = [&](const gp_Pnt& point, const gp_Vec& normal, Position position) {
        samples.push_back({point, &normal, position, {}});
        if (samples.size() == window) flush();
    };
    for (std::size_t i = 0; i < slices.size(); ++i) {
        std::size_t current = i;
        int start = 0;
        while (!used[current]) {
            checkCancellation(control);
            used[current] = true;
            const auto &[line, n] = slices[current];
            const auto &a = line[start];
            const auto &b = line[1 - start];
            const double count = std::ceil(a.Distance(b) / p.sampleSpacing);
            if (count > p.maxSamples)
                throw std::runtime_error("Regional segment exceeds sample budget.");
            const auto steps = std::max<std::size_t>(1, static_cast<std::size_t>(count));
            queue(a, n, current == i ? Position::ChainStart : Position::SliceStart);
            const gp_Vec span(a, b);
            for (std::size_t k = 1; k <= steps; ++k) {
                queue(a.Translated(span * ((k - 0.5) / steps)), n, Position::Midpoint);
                queue(a.Translated(span * (double(k) / steps)), n, Position::End);
            }
            const auto [first, end] = ends.equal_range(key(tipAt(b, n, r, ball)));
            auto next =
                std::find_if(first, end, [&](const auto &entry) { return !used[entry.second.first]; });
            if (next == end)
                break;
            current = next->second.first;
            start = next->second.second;
        }
    }
    flush();
    retract();
    out.warning = "刀路采样 " + std::to_string(contacts) + " 点，刃长受限 " + std::to_string(shortFlute) +
        " 点，目标几何干涉 " + std::to_string(interference) + " 点，夹具与刀柄待复核";
    out.emptyRegion = out.moves.empty();
    out.metrics.scanLineCount = out.metrics.segmentCount;
}
} // namespace finishing_detail
} // namespace oap::toolpath
