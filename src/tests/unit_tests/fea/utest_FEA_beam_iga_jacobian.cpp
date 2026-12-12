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
//
// Tangent stiffness of ChElementBeamIGA in a deformed, rotated configuration.
//
// The stiffness matrix K = -dQ/dx returned by ComputeKRMmatricesGlobal() must match central finite differences of the
// internal forces Q returned by ComputeInternalForces(), where every node, including the first node of the element
// (the reference of the rotation interpolation), is perturbed through its own state: translations by +-h along the
// absolute axes, rotations by +-h about the node's local axes (the same increment as ChNodeFEAxyzrot state updates).
//
// =============================================================================

#include <algorithm>
#include <cmath>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

TEST(ChElementBeamIGA, tangent_stiffness_vs_finite_differences) {
    ChSystemSMC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    sys.Add(mesh);

    // A stocky beam, so that bending and torsion entries are not negligible next to the axial ones
    auto section = chrono_types::make_shared<ChBeamSectionCosseratEasyRectangular>(0.08, 0.12, 2e9, 0.8e9, 1000);
    section->GetInertia()->compute_inertia_damping_matrix = false;
    section->GetInertia()->compute_inertia_stiffness_matrix = false;

    // Straight cubic beam with 2 spans along an oblique direction
    ChVector3d A(0.1, 0.2, 0.3);
    ChVector3d dir = ChVector3d(1, 0.5, -0.4).GetNormalized();
    ChBuilderBeamIGA builder;
    builder.BuildBeam(mesh, section, 2, A, A + 1.0 * dir, ChVector3d(0, 0, 1), 3);

    sys.Setup();  // reference configuration: SetupInitial of the elements

    // Deform the beam: displace and rotate every node, with relative rotations of a few tenths of a radian
    auto& nodes = builder.GetLastBeamNodes();
    for (int i = 0; i < (int)nodes.size(); i++) {
        double s = i;
        nodes[i]->SetPos(nodes[i]->GetPos() + ChVector3d(0.01 * s, -0.015 * s * s, 0.02 * s));
        ChVector3d rotvec(0.1 + 0.12 * s, -0.08 * s, 0.05 + 0.06 * s * s);
        nodes[i]->SetRot(nodes[i]->GetRot() * QuatFromRotVec(rotvec));
    }

    auto element = builder.GetLastBeamElements().front();
    element->Update();
    const int n = (int)element->GetNumNodes();
    const int ndof = 6 * n;

    // Element tangent stiffness
    ChMatrixDynamic<> K(ndof, ndof);
    K.setZero();
    element->ComputeKRMmatricesGlobal(K, 1, 0, 0);

    // Central differences of the internal forces
    const double h = 1e-6;
    ChMatrixDynamic<> K_fd(ndof, ndof);
    ChVectorDynamic<> Qp(ndof);
    ChVectorDynamic<> Qm(ndof);
    for (int j = 0; j < n; j++) {
        auto node = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(element->GetNode(j));
        ChVector3d pos0 = node->GetPos();
        ChQuaterniond rot0 = node->GetRot();
        for (int k = 0; k < 6; k++) {
            ChVector3d d = VNULL;
            d[k % 3] = h;
            for (int sign = 1; sign >= -1; sign -= 2) {
                if (k < 3)
                    node->SetPos(pos0 + sign * d);
                else
                    node->SetRot(rot0 * QuatFromRotVec(sign * d));
                ChVectorDynamic<>& Q = (sign > 0) ? Qp : Qm;
                Q.setZero();
                element->ComputeInternalForces(Q);
            }
            node->SetPos(pos0);
            node->SetRot(rot0);
            K_fd.col(6 * j + k) = -(Qp - Qm) / (2 * h);
        }
    }

    // Column by column comparison (rotational columns are much smaller than translational ones)
    for (int c = 0; c < ndof; c++) {
        double scale = K_fd.col(c).cwiseAbs().maxCoeff();
        ASSERT_GT(scale, 0.0);
        double err = (K.col(c) - K_fd.col(c)).cwiseAbs().maxCoeff();
        EXPECT_LT(err, 1e-4 * scale) << "column " << c << " (node " << c / 6 << ", dof " << c % 6 << ")";
    }
}
