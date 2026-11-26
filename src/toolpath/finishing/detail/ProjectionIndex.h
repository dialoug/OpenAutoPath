#pragma once

#include <clpoint.hpp>
#include <kdtree.hpp>
#include <millingcutter.hpp>
#include <list>


namespace oap::toolpath::finishing_detail {
// The mesh outlives every query. OCL's KDTree copies bucket entries during
// construction and search, so store references instead of copying triangles.
struct TriangleRef {
    const ocl::Triangle& triangle;
    const ocl::Bbox& bb;
};

class ProjectionIndex : private ocl::KDTree<TriangleRef> {
public:
    explicit ProjectionIndex(const ocl::STLSurf& surface)
    {
        std::list<TriangleRef> entries;
        for (const auto& triangle : surface.tris)
            entries.push_back({triangle, triangle.bb});
        setXYDimensions();
        setBucketSize(8);
        build(entries);
    }

    void drop(ocl::CLPoint& point, const ocl::MillingCutter& cutter) const
    {
        const double r = cutter.getRadius();
        const double bounds[] = {point.x - r, point.x + r, point.y - r, point.y + r};
        dropNode(*root, bounds, point, cutter);
    }

private:
    // Visit the same leaves in the same hi/lo order as OCL::KDTree::search_node.
    // Processing a leaf in place avoids allocating a list node for every hit
    // for every projected point. The tree and cutter stay read-only.
    static void dropNode(const ocl::KDNode<TriangleRef>& node, const double (&bounds)[4],
                         ocl::CLPoint& point, const ocl::MillingCutter& cutter)
    {
        if (node.isLeaf) {
            for (const auto& hit : *node.tris)
                if (cutter.overlaps(point, hit.triangle) && point.below(hit.triangle))
                    cutter.dropCutter(point, hit.triangle);
            return;
        }
        const bool splitOnMin = node.dim % 2 == 0;
        if (node.hi && (!splitOnMin || node.cutval <= bounds[node.dim + 1]))
            dropNode(*node.hi, bounds, point, cutter);
        if (node.lo && (splitOnMin || node.cutval >= bounds[node.dim - 1]))
            dropNode(*node.lo, bounds, point, cutter);
    }
};
} // namespace oap::toolpath::finishing_detail
