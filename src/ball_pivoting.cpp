#define _USE_MATH_DEFINES
#include "ball_pivoting.h"
#include <cmath>
#include <iostream>
#include <algorithm>
#include <numeric>
#include <limits>

TriangleMesh BallPivoting::reconstruct(
    const PointCloud& points,
    const KDTree& kd_tree,
    double radius_multiplier,
    double min_angle_degrees,
    double max_edge_multiplier,
    int max_retries
) {
    if (points.size() < 3) {
        std::cerr << "Warning: Not enough points for triangulation." << std::endl;
        return {};
    }

    double avg_edge_length = computeAverageEdgeLength(points, kd_tree);
    double radius = radius_multiplier * avg_edge_length;
    double max_edge_length = max_edge_multiplier * avg_edge_length;
    double min_angle_rad = min_angle_degrees * M_PI / 180.0;

    std::cout << "BPA: Average edge length = " << avg_edge_length 
              << ", Ball radius = " << radius << std::endl;

    TriangleMesh mesh;
    std::unordered_set<Edge, EdgeHash> used_edges;
    std::queue<Edge> edge_queue;

    int triangle_count = 0;
    int retry_count = 0;
    double current_radius = radius;

    Edge start_edge = {0, 1};
    double min_start_dist = std::numeric_limits<double>::max();
    bool found_valid_start = false;

    int sample_size = std::min(100, (int)points.size());
    for (int i = 0; i < sample_size && !found_valid_start; ++i) {
        std::vector<size_t> neighbors;
        kd_tree.searchKNN(points[i], 5, neighbors); 
        
        for (size_t nearest_idx : neighbors) {
            if (nearest_idx == static_cast<size_t>(i)) continue;

            double dx = points[i].x - points[nearest_idx].x;
            double dy = points[i].y - points[nearest_idx].y;
            double dz = points[i].z - points[nearest_idx].z;
            double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

            if (dist > 1e-8 && dist < min_start_dist) {
                min_start_dist = dist;
                start_edge = {static_cast<size_t>(i), nearest_idx};
                found_valid_start = true;
                break;
            }
        }
    }

    std::cout << "BPA: Starting edge is between points " << start_edge.v1 
              << " and " << start_edge.v2 << " (dist: " << min_start_dist 
              << ", max allowed: " << max_edge_length << ")" << std::endl;

    edge_queue.push(start_edge);
    used_edges.insert(start_edge);

    while (!edge_queue.empty()) {
        Edge edge = edge_queue.front();
        edge_queue.pop();

        int v3 = findThirdPoint(
            points, kd_tree,
            edge.v1, edge.v2,
            current_radius,
            min_angle_rad,
            max_edge_length,
            used_edges
        );

        if (v3 >= 0) {
            int id_v1 = points[edge.v1].node_id;
            int id_v2 = points[edge.v2].node_id;
            int id_v3 = points[v3].node_id;
            
            Triangle triangle(id_v1, id_v2, id_v3);
            mesh.push_back(triangle);
            triangle_count++;

            Edge new_edge1 = {edge.v1, static_cast<size_t>(v3)};
            Edge new_edge2 = {edge.v2, static_cast<size_t>(v3)};

            if (used_edges.find(new_edge1) == used_edges.end()) {
                edge_queue.push(new_edge1);
                used_edges.insert(new_edge1);
            }
            if (used_edges.find(new_edge2) == used_edges.end()) {
                edge_queue.push(new_edge2);
                used_edges.insert(new_edge2);
            }

            retry_count = 0; 
        } else {
            retry_count++;
            if (retry_count <= max_retries) {
                current_radius *= 1.2; 
                edge_queue.push(edge); 
            } else {
                retry_count = 0;
                current_radius = radius; 
            }
        }
    }

    std::cout << "BPA: Generated " << triangle_count << " triangles." << std::endl;
    return mesh;
}

int BallPivoting::findThirdPoint(
    const PointCloud& points,
    const KDTree& kd_tree,
    size_t v1, size_t v2,
    double radius,
    double min_angle_rad,
    double max_edge_length,
    const std::unordered_set<Edge, EdgeHash>& used_edges
) {
    const auto& p1 = points[v1];
    const auto& p2 = points[v2];

    std::vector<size_t> neighbors1, neighbors2;
    kd_tree.searchKNN(p1, 30, neighbors1);
    kd_tree.searchKNN(p2, 30, neighbors2);

    std::unordered_set<size_t> candidate_set(neighbors1.begin(), neighbors1.end());
    candidate_set.insert(neighbors2.begin(), neighbors2.end());

    double best_score = -1.0;
    int best_v3 = -1;

    for (size_t v3 : candidate_set) {
        if (v3 == v1 || v3 == v2) continue;

        const auto& p3 = points[v3];

        double d13 = std::sqrt((p1.x - p3.x)*(p1.x - p3.x) + (p1.y - p3.y)*(p1.y - p3.y) + (p1.z - p3.z)*(p1.z - p3.z));
        double d23 = std::sqrt((p2.x - p3.x)*(p2.x - p3.x) + (p2.y - p3.y)*(p2.y - p3.y) + (p2.z - p3.z)*(p2.z - p3.z));

        if (d13 > max_edge_length || d23 > max_edge_length) {
            continue;
        }

        Edge edge13 = {v1, v3};
        Edge edge23 = {v2, v3};
        if (used_edges.find(edge13) != used_edges.end() || used_edges.find(edge23) != used_edges.end()) {
            continue;
        }

        double dot_product = p1.nx * p3.nx + p1.ny * p3.ny + p1.nz * p3.nz;
        double angle = std::acos(std::clamp(dot_product, -1.0, 1.0));

        if (angle > min_angle_rad) {
            continue;
        }

        double score = 1.0 / (d13 + d23);
        if (score > best_score) {
            best_score = score;
            best_v3 = v3;
        }
    }

    return best_v3;
}

double BallPivoting::computeAverageEdgeLength(const PointCloud& points, const KDTree& kd_tree) {
    double total_length = 0.0;
    int count = 0;

    int sample_size = std::min(100, (int)points.size());
    for (int i = 0; i < sample_size; ++i) {
        std::vector<size_t> neighbors;
        kd_tree.searchKNN(points[i], 5, neighbors);

        for (size_t idx : neighbors) {
            double dx = points[i].x - points[idx].x;
            double dy = points[i].y - points[idx].y;
            double dz = points[i].z - points[idx].z;
            total_length += std::sqrt(dx * dx + dy * dy + dz * dz);
            count++;
        }
    }

    return count > 0 ? total_length / count : 1.0;
}