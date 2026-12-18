// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================
//
// Internal helper of ChFfrfReduction and of the component file: the outer surface of the solid elements
// (ChFfrfReductionResult::surface).
//
// =============================================================================

#ifndef CH_FFRF_SURFACE_H
#define CH_FFRF_SURFACE_H

#include <algorithm>
#include <array>
#include <limits>
#include <numeric>
#include <vector>

#include "chrono/core/ChMatrix.h"

namespace chrono {
namespace fea {
namespace ffrf_surface {

// Collects the faces of the solid elements, then keeps those that belong to one element only (matched by their sorted
// corner nodes), turned so that they face away from the center of their element.
class SurfaceBuilder {
  public:
    // A face of a solid element: three or four corner nodes in cyclic order, and the center of the element.
    void AddSolidFace(const std::array<unsigned int, 4>& nodes, int num_nodes, const Eigen::Vector3d& center) { m_faces.push_back({nodes, num_nodes, center}); }

    // The four faces of a tetrahedron, from its corner nodes.
    void AddTetrahedron(const std::array<unsigned int, 4>& nodes, const ChMatrixDynamic<>& positions) {
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        for (unsigned int node : nodes)
            center += positions.row(node).transpose() / 4;
        for (int f = 0; f < 4; ++f)
            AddSolidFace({nodes[(f + 1) % 4], nodes[(f + 2) % 4], nodes[(f + 3) % 4], 0}, 3, center);
    }

    // The triangles of the outer faces, in the order of the faces, with quadrilaterals split in two.
    std::vector<std::array<unsigned int, 3>> Build(const ChMatrixDynamic<>& positions) const {
        // A face is outer if no other face has the same nodes.
        const size_t n = m_faces.size();
        std::vector<std::array<unsigned int, 4>> keys(n);
        for (size_t i = 0; i < n; ++i) {
            keys[i] = m_faces[i].nodes;
            if (m_faces[i].num_nodes == 3)
                keys[i][3] = std::numeric_limits<unsigned int>::max();
            std::sort(keys[i].begin(), keys[i].end());
        }
        std::vector<size_t> order(n);
        std::iota(order.begin(), order.end(), size_t(0));
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return keys[a] < keys[b]; });
        std::vector<bool> outer(n, false);
        for (size_t i = 0; i < order.size();) {
            size_t j = i + 1;
            while (j < order.size() && keys[order[j]] == keys[order[i]])
                ++j;
            if (j == i + 1)
                outer[order[i]] = true;
            i = j;
        }
        std::vector<std::array<unsigned int, 3>> triangles;
        for (size_t i = 0; i < n; ++i) {
            if (!outer[i])
                continue;
            const auto& face = m_faces[i];
            auto nodes = face.nodes;
            Eigen::Vector3d p[4], centroid = Eigen::Vector3d::Zero();
            for (int k = 0; k < face.num_nodes; ++k) {
                p[k] = positions.row(nodes[k]).transpose();
                centroid += p[k] / face.num_nodes;
            }
            const Eigen::Vector3d normal = face.num_nodes == 3 ? Eigen::Vector3d((p[1] - p[0]).cross(p[2] - p[0])) : Eigen::Vector3d((p[2] - p[0]).cross(p[3] - p[1]));
            if (normal.dot(centroid - face.center) < 0)
                std::reverse(nodes.begin(), nodes.begin() + face.num_nodes);
            triangles.push_back({nodes[0], nodes[1], nodes[2]});
            if (face.num_nodes == 4)
                triangles.push_back({nodes[0], nodes[2], nodes[3]});
        }
        return triangles;
    }

  private:
    struct Face {
        std::array<unsigned int, 4> nodes;  // corner nodes in cyclic order; the fourth is unused for a triangle
        int num_nodes;                      // 3 or 4
        Eigen::Vector3d center;             // center of the element
    };
    std::vector<Face> m_faces;
};

}  // namespace ffrf_surface
}  // namespace fea
}  // namespace chrono

#endif
