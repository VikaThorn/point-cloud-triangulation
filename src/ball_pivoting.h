#pragma once

#include "geometry.h"
#include "kd_tree.h"
#include <vector>
#include <unordered_set>
#include <unordered_map>
#include <queue>

class BallPivoting {
public:
    static TriangleMesh reconstruct(
        const PointCloud& points,
        const KDTree& kd_tree,
        double radius_multiplier,
        double min_angle_degrees,
        double max_edge_multiplier,
        int max_retries
    );

private:
    struct Edge {
        size_t v1, v2;
        bool operator==(const Edge& other) const {
            return (v1 == other.v1 && v2 == other.v2) || 
                   (v1 == other.v2 && v2 == other.v1);
        }
    };

    struct EdgeHash {
        size_t operator()(const Edge& e) const {
            size_t min_idx = std::min(e.v1, e.v2);
            size_t max_idx = std::max(e.v1, e.v2);
            return std::hash<size_t>()(min_idx) ^ (std::hash<size_t>()(max_idx) << 1);
        }
    };

    static int findThirdPoint(
        const PointCloud& points,
        const KDTree& kd_tree,
        size_t v1, size_t v2,
        double radius,
        double min_angle_rad,
        double max_edge_length,
        const std::unordered_set<Edge, EdgeHash>& used_edges
    );

    static double computeAverageEdgeLength(const PointCloud& points, const KDTree& kd_tree);
};