// Independently compiled private MultiDexelTileUpdates implementation.
#include "toolpath/pocket/simulation/detail/MultiDexelTileUpdates.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <span>
#include <vector>

#include "toolpath/pocket/simulation/DexelIntervalOps.h"

namespace oap::toolpath::multi_dexel_detail {

void CellRemovalAccumulator::add(
        const DexelInterval& removal,
        double tolerance)
{
        if (!std::isfinite(removal.lower) ||
            !std::isfinite(removal.upper) ||
            removal.upper <=
                removal.lower + tolerance) {
            return;
        }
        if (!m_primary) {
            m_primary = removal;
            return;
        }

        DexelInterval merged = removal;
        bool absorbedPrimary = false;
        bool absorbed = false;
        do {
            absorbed = false;
            if (!absorbedPrimary &&
                touching(
                    merged, *m_primary,
                    tolerance)) {
                mergeInto(merged, *m_primary);
                absorbedPrimary = true;
                absorbed = true;
            }
            for (std::size_t index = 0;
                 index < m_additional.size();) {
                if (!touching(
                        merged,
                        m_additional[index],
                        tolerance)) {
                    ++index;
                    continue;
                }
                mergeInto(
                    merged, m_additional[index]);
                m_additional.erase(
                    m_additional.begin() +
                    static_cast<std::ptrdiff_t>(
                        index));
                absorbed = true;
            }
        } while (absorbed);

        if (absorbedPrimary) {
            *m_primary = merged;
        } else {
            m_additional.push_back(merged);
        }
    }

bool CellRemovalAccumulator::apply(
        DexelCellIntervals& material,
        double tolerance)
{
        if (!m_primary || material.empty())
            return false;
        if (m_additional.empty()) {
            return subtractDexelInterval(
                material, *m_primary, tolerance);
        }

        m_additional.push_back(*m_primary);
        std::sort(
            m_additional.begin(),
            m_additional.end(),
            [](const DexelInterval& left,
               const DexelInterval& right) {
                return left.lower < right.lower;
            });
        bool changed = false;
        for (const DexelInterval& removal :
             m_additional) {
            changed =
                subtractDexelInterval(
                    material, removal, tolerance) ||
                changed;
            if (material.empty())
                break;
        }
        return changed;
    }

bool CellRemovalAccumulator::touching(
        const DexelInterval& left,
        const DexelInterval& right,
        double tolerance)
{
        return left.lower <=
                   right.upper + tolerance &&
               right.lower <=
                   left.upper + tolerance;
    }

void CellRemovalAccumulator::mergeInto(
        DexelInterval& target,
        const DexelInterval& source)
{
        target.lower =
            std::min(target.lower, source.lower);
        target.upper =
            std::max(target.upper, source.upper);
    }

namespace {

// For contiguous bands of increasing radius, the segment parameters hitting
// each band include those of the previous band. Their swept Z intervals
// therefore touch, even on a ramp. The widest band's top bounds the union.
std::optional<double> commonCutCeiling(
    const MultiDexelStock::Impl::Tile& tile, const std::vector<RasterMove>& moves,
    std::span<const int> indices, const DexelToolProfile& profile, double tolerance)
{
    const auto& bands = profile.bands;
    double thinnest = std::numeric_limits<double>::infinity();
    double largestGap = 0.0;
    for (size_t i = 0; i < bands.size(); ++i) {
        const auto& band = bands[i];
        if (i) {
            const auto& previous = bands[i - 1];
            if (band.radius < previous.radius || band.lower < previous.lower) return {};
            largestGap = std::max(largestGap, band.lower - previous.upper);
        }
        thinnest = std::min(thinnest, band.upper - band.lower);
    }
    double ceiling = std::numeric_limits<double>::infinity();
    double scale = 1.0 + bands.back().upper;
    for (const int index : indices) {
        const auto& move = moves[index];
        // Match the endpoint arithmetic used by the sweep at t = 1.
        const double end = move.w0 + (move.w1 - move.w0);
        ceiling = std::min(ceiling, std::min(move.w0, end) + bands.back().upper);
        scale = std::max(scale, std::max(std::abs(move.w0), std::abs(end)) + bands.back().upper);
    }
    // Use the interval algorithm if rounding could make an individual
    // translated band too thin for CellRemovalAccumulator::add.
    const double rounding = 8 * std::numeric_limits<double>::epsilon() * scale;
    const double margin = tolerance + rounding;
    // Repeated axial steps can end a few ulps below the shank. Accept a
    // positive gap only if even the translated bands still touch within
    // the same tolerance used by the general interval union.
    if (!std::isfinite(ceiling) || thinnest <= margin ||
        (largestGap > 0 && largestGap + rounding > tolerance)) return {};
    for (const auto& cell : tile.cells)
        if (!cell.intervals.empty() && ceiling <= cell.intervals.end()[-1].upper + margin)
            return {};
    return ceiling;
}

struct BandIntersection {
    double distanceSquared, dot, lengthSquared, tolerance;

    bool parameters(double radius, double& tMin, double& tMax) const
    {
        const double radiusSquared = radius * radius;
        tMin = 0;
        tMax = 1;
        if (lengthSquared <= tolerance)
            return distanceSquared <= radiusSquared + tolerance;
        const double discriminant = dot * dot - lengthSquared * (distanceSquared - radiusSquared);
        if (discriminant < -tolerance) return false;
        const double root = std::sqrt(std::max(0.0, discriminant));
        tMin = std::max(0.0, (dot - root) / lengthSquared);
        tMax = std::min(1.0, (dot + root) / lengthSquared);
        return tMin <= tMax;
    }
};

void lowerCutSurface(double& lowest, const BandIntersection& hit,
                     const std::vector<DexelToolProfileBand>& bands,
                     double start, double delta, double bottom)
{
    // All smaller radii miss up to the first hit. Once even the lowest
    // endpoint of a band is above the current cut, later bands cannot deepen it.
    auto band = std::partition_point(bands.begin(), bands.end(), [&](const auto& b) {
        double tMin, tMax;
        return bottom + b.lower < lowest && !hit.parameters(b.radius, tMin, tMax);
    });
    for (; band != bands.end() && bottom + band->lower < lowest; ++band) {
        double tMin, tMax;
        if (hit.parameters(band->radius, tMin, tMax))
            lowest = std::min(lowest, (start + (delta >= 0 ? tMin : tMax) * delta) + band->lower);
    }
}

} // namespace

int subtractPocketMovesFromTile(
    const MultiDexelStock::Impl& grid,
    MultiDexelStock::Impl::Tile& tile,
    const std::vector<RasterMove>& moves,
    std::span<const int> moveIndices,
    const DexelToolProfile& toolProfile,
    double numericTolerance,
    const std::function<bool()>&
        cancellationRequested)
{
    // If every intersecting sweep opens above the original tile, the final
    // cut in a column is determined solely by its lowest swept height.
    const auto ceiling = commonCutCeiling(tile, moves, moveIndices, toolProfile, grid.tolerance);
    std::vector<double> lowest;
    std::vector<CellRemovalAccumulator> removals;
    if (ceiling) {
        lowest.reserve(tile.cells.size());
        for (const auto& cell : tile.cells)
            lowest.push_back(cell.intervals.empty() ? -std::numeric_limits<double>::infinity()
                                                    : cell.intervals.end()[-1].upper);
    } else {
        removals.resize(tile.cells.size());
    }
    std::size_t processedMoveCount = 0u;
    for (const int moveIndex : moveIndices) {
        if ((processedMoveCount++ & 31u) == 0u &&
            cancellationRequested &&
            cancellationRequested()) {
            return -1;
        }
        const RasterMove& move =
            moves[static_cast<std::size_t>(moveIndex)];
        const int iMin =
            std::max(move.iMin, tile.iMin);
        const int iMax =
            std::min(
                move.iMax,
                tile.iMin + tile.width - 1);
        const int jMin =
            std::max(move.jMin, tile.jMin);
        const int jMax =
            std::min(
                move.jMax,
                tile.jMin + tile.height - 1);
        const double du = move.u1 - move.u0;
        const double dv = move.v1 - move.v0;
        const double dw = move.w1 - move.w0;
        const double lengthSquared =
            du * du + dv * dv;
        const double bottom = std::min(move.w0, move.w0 + dw);
        for (int j = jMin; j <= jMax; ++j) {
            const double v = grid.cellV(j);
            for (int i = iMin; i <= iMax; ++i) {
                const auto local = static_cast<size_t>(j - tile.jMin) * tile.width + (i - tile.iMin);
                if (ceiling ? bottom + toolProfile.bands.front().lower >= lowest[local]
                            : tile.cells[local].intervals.empty())
                    continue;

                const double pu = grid.cellU(i) - move.u0;
                const double pv = v - move.v0;
                const BandIntersection hit{pu * pu + pv * pv, pu * du + pv * dv, lengthSquared, numericTolerance};
                if (ceiling) {
                    lowerCutSurface(lowest[local], hit, toolProfile.bands, move.w0, dw, bottom);
                    continue;
                }
                for (const auto& band : toolProfile.bands) {
                    double tMin, tMax;
                    if (!hit.parameters(band.radius, tMin, tMax)) continue;
                    const double wAtMin = move.w0 + tMin * dw;
                    const double wAtMax = move.w0 + tMax * dw;
                    const DexelInterval removal{std::min(wAtMin, wAtMax) + band.lower,
                                                std::max(wAtMin, wAtMax) + band.upper};
                    removals[local].add(
                        removal, grid.tolerance);
                }
            }
        }
    }

    int changedCellCount = 0;
    for (size_t local = 0; local < tile.cells.size(); ++local) {
        auto& material = tile.cells[local].intervals;
        const bool changed = ceiling
            ? subtractDexelInterval(material, {lowest[local], *ceiling}, grid.tolerance)
            : removals[local].apply(material, grid.tolerance);
        if (changed) ++changedCellCount;
    }
    return changedCellCount;
}

LocalPoint cross(
    const LocalPoint& left,
    const LocalPoint& right)
{
    return {
        left.v * right.w - left.w * right.v,
        left.w * right.u - left.u * right.w,
        left.u * right.v - left.v * right.u};
}

LocalPoint normalizedLocal(LocalPoint value)
{
    const double length = std::sqrt(dot(value, value));
    if (!std::isfinite(length) || length <= 1.0e-12)
        return {};
    value.u /= length;
    value.v /= length;
    value.w /= length;
    return value;
}

} // namespace oap::toolpath::multi_dexel_detail
