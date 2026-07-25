#include "normal_estimator.h"
#include "kd_tree.h"
#include "eigen33.h"
#include <cmath>
#include <iostream>
#include <omp.h>

void NormalEstimator::estimate(PointCloud& points, const KDTree& kd_tree, int k_neighbors, int num_threads) {
    if (points.empty() || k_neighbors < 3) {
        std::cerr << "Warning: Not enough points or neighbors for PCA." << std::endl;
        return;
    }

    if (num_threads > 0) {
        omp_set_num_threads(num_threads);
    }

    int k = std::min(k_neighbors, (int)points.size() - 1);

    double cx = 0, cy = 0, cz = 0;
    for (const auto& p : points) {
        cx += p.x; cy += p.y; cz += p.z;
    }
    cx /= points.size(); cy /= points.size(); cz /= points.size();

    #pragma omp parallel for schedule(dynamic)
    for (size_t i = 0; i < points.size(); ++i) {
        std::vector<size_t> neighbors;
        kd_tree.searchKNN(points[i], k, neighbors);

        double local_cx = 0, local_cy = 0, local_cz = 0;
        int count = k + 1;
        
        local_cx += points[i].x; local_cy += points[i].y; local_cz += points[i].z;
        for (size_t idx : neighbors) {
            local_cx += points[idx].x; local_cy += points[idx].y; local_cz += points[idx].z;
        }
        local_cx /= count; local_cy /= count; local_cz /= count;

        double C[3][3] = {{0,0,0}, {0,0,0}, {0,0,0}};

        auto addToCovariance = [&](const Point& p) {
            double dx = p.x - local_cx;
            double dy = p.y - local_cy;
            double dz = p.z - local_cz;
            C[0][0] += dx * dx; C[0][1] += dx * dy; C[0][2] += dx * dz;
            C[1][0] += dy * dx; C[1][1] += dy * dy; C[1][2] += dy * dz;
            C[2][0] += dz * dx; C[2][1] += dz * dy; C[2][2] += dz * dz;
        };

        addToCovariance(points[i]);
        for (size_t idx : neighbors) {
            addToCovariance(points[idx]);
        }

        for(int r=0; r<3; ++r)
            for(int c=0; c<3; ++c)
                C[r][c] /= count;

        double eigenvalues[3];
        double eigenvectors[3][3];
        computeEigenVectors3x3(C, eigenvalues, eigenvectors);

        double nx = eigenvectors[0][0];
        double ny = eigenvectors[1][0];
        double nz = eigenvectors[2][0];

        double length = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (length > 1e-8) {
            nx /= length; ny /= length; nz /= length;
        }

        double vec_x = points[i].x - cx;
        double vec_y = points[i].y - cy;
        double vec_z = points[i].z - cz;
        
        if (nx * vec_x + ny * vec_y + nz * vec_z < 0) {
            nx = -nx; ny = -ny; nz = -nz;
        }

        points[i].nx = nx;
        points[i].ny = ny;
        points[i].nz = nz;
    }

    std::cout << "Normal estimation completed for " << points.size() << " points." << std::endl;
}