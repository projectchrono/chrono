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
// Authors: Dan Negrut
// =============================================================================
//
// Craig-Bampton reduction of a Chrono FE mesh, or of matrices from another FE code, to the constant
// operators of a floating frame of reference body; offline recovery of the deformed state.
//
// =============================================================================

#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChFfrfRotation.h"
#include "chrono/fea/ChFfrfSurface.h"
#include "chrono/fea/ChFfrfTolerances.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChHexahedronFace.h"
#include "chrono/fea/ChTetrahedronFace.h"
#include "chrono/solver/ChGeneralizedEigenSolverSym.h"

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <Eigen/Cholesky>
#include <Eigen/SparseCholesky>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>
#include <stdexcept>
#include <functional>
#include <string>

namespace chrono {
namespace fea {
namespace {
using ffrf_surface::SurfaceBuilder;
using ffrf_tolerances::MeasuredLimit;
using ffrf_tolerances::ScaleOperator;

double BoundingBoxDiagonal(const ChMatrixDynamic<>& positions) {
    return (positions.colwise().maxCoeff() - positions.colwise().minCoeff()).stableNorm();
}

double ReferenceLength(const ChMatrixDynamic<>& positions) {
    const double length = BoundingBoxDiagonal(positions);
    if (!(length > 0) || !std::isfinite(length))
        throw std::invalid_argument("FFRF reference bounding box has a nonpositive or nonfinite diagonal");
    return length;
}

ChMatrixDynamic<> ScaledRigidBasis(const ChMatrixDynamic<>& rigid, const ChVectorDynamic<>& inverse_scale, double length) {
    ChMatrixDynamic<> scaled = inverse_scale.cwiseInverse().asDiagonal() * rigid;
    scaled.rightCols(3) /= length;
    return scaled;
}

Eigen::Matrix3d Skew(const Eigen::Vector3d& a) {
    Eigen::Matrix3d s;
    s << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
    return s;
}

ChSparseMatrix Select(const ChSparseMatrix& a, const std::vector<int>& rows, const std::vector<int>& cols) {
    std::vector<int> ri(a.rows(), -1), ci(a.cols(), -1);
    for (int i = 0; i < rows.size(); ++i)
        ri[rows[i]] = i;
    for (int j = 0; j < cols.size(); ++j)
        ci[cols[j]] = j;
    std::vector<Eigen::Triplet<double>> entries;
    for (int row : rows)
        for (ChSparseMatrix::InnerIterator it(a, row); it; ++it)
            if (ci[it.col()] >= 0)
                entries.emplace_back(ri[row], ci[it.col()], it.value());
    ChSparseMatrix result(rows.size(), cols.size());
    result.setFromTriplets(entries.begin(), entries.end());
    return result;
}

bool Finite(const ChSparseMatrix& a) {
    for (int i = 0; i < a.nonZeros(); ++i)
        if (!std::isfinite(a.valuePtr()[i]))
            return false;
    return true;
}

using SparseFactor = Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>>;

bool Positive(const SparseFactor& factor) {
    return factor.info() == Eigen::Success && (factor.vectorD().array() > 0).all();
}

// Constant stress of a linear, isotropic tetrahedron from its 12 nodal displacements: sigma = D B u, with the shape
// function gradients from the inverse of the rows [1 x y z]. Engineering shear strains; order xx, yy, zz, xy, yz, zx.
void AppendSolidRecovery(ChFfrfReductionResult& result, const std::vector<ChFfrfTetrahedron>& tetrahedra, const std::vector<unsigned int>& elements) {
    for (size_t t = 0; t < tetrahedra.size(); ++t) {
        const auto& tet = tetrahedra[t];
        const double E = tet.young_modulus, nu = tet.poisson_ratio;
        Eigen::Matrix4d a;
        for (int i = 0; i < 4; ++i) {
            if (tet.nodes[i] >= unsigned(result.reference_positions.rows()) || result.node_dof_offsets[tet.nodes[i] + 1] - result.node_dof_offsets[tet.nodes[i]] != 3)
                throw std::invalid_argument("FFRF tetrahedron " + std::to_string(t) + " references a node outside the table or with rotations");
            a.row(i) << 1, result.reference_positions.row(tet.nodes[i]);
        }
        const double volume = std::abs(a.determinant()) / 6;
        if (!std::isfinite(E) || E <= 0 || !std::isfinite(nu) || nu <= -1 || nu >= 0.5 ||
            !(volume > 1e-12 * std::pow((a.rightCols(3).colwise().maxCoeff() - a.rightCols(3).colwise().minCoeff()).maxCoeff(), 3)))
            throw std::invalid_argument("FFRF tetrahedron " + std::to_string(t) + " is degenerate or has an invalid material; need E > 0, -1 < nu < 0.5 and a nonzero volume");
        const Eigen::Matrix4d gradients = a.inverse();  // column i holds the coefficients of shape function i
        ChMatrixNM<double, 6, 12> b = ChMatrixNM<double, 6, 12>::Zero();
        for (int i = 0; i < 4; ++i) {
            const double gx = gradients(1, i), gy = gradients(2, i), gz = gradients(3, i);
            b(0, 3 * i) = gx;
            b(1, 3 * i + 1) = gy;
            b(2, 3 * i + 2) = gz;
            b(3, 3 * i) = gy, b(3, 3 * i + 1) = gx;
            b(4, 3 * i + 1) = gz, b(4, 3 * i + 2) = gy;
            b(5, 3 * i) = gz, b(5, 3 * i + 2) = gx;
        }
        const double lambda = E * nu / ((1 + nu) * (1 - 2 * nu)), mu = E / (2 * (1 + nu));
        ChMatrixNM<double, 6, 6> d = ChMatrixNM<double, 6, 6>::Zero();
        d.topLeftCorner<3, 3>().setConstant(lambda);
        d.diagonal() << lambda + 2 * mu, lambda + 2 * mu, lambda + 2 * mu, mu, mu, mu;
        result.solid_recovery.push_back({elements[t], tet.nodes, d * b});
    }
}
}  // namespace

ChWrenchd ChFfrfRecoveredBeam::Section(double eta) const {
    if (!std::isfinite(eta) || eta < -1 || eta > 1)
        throw std::invalid_argument("FFRF section coordinate eta=" + std::to_string(eta) + " is outside the element");
    // Linear between the two positive section faces, so that eta = -1 and 1 return the end loads exactly. In the
    // reference element axes the Euler force is constant (end_b.force = -end_a.force); the current axes of the two
    // ends differ by the element's own elastic rotation, so the two end forces differ slightly.
    return {-end_a.force * (0.5 * (1 - eta)) + end_b.force * (0.5 * (1 + eta)), -end_a.torque * (0.5 * (1 - eta)) + end_b.torque * (0.5 * (1 + eta))};
}

ChQuaternion<> ChFfrfRecoveredBeam::SectionRotation(double eta) const {
    if (!std::isfinite(eta) || eta < -1 || eta > 1)
        throw std::invalid_argument("FFRF section coordinate eta=" + std::to_string(eta) + " is outside the element");
    ChQuaternion<> b = (rotation_a ^ rotation_b) < 0 ? rotation_b * -1.0 : rotation_b;
    return (rotation_a * (0.5 * (1 - eta)) + b * (0.5 * (1 + eta))).GetNormalized();
}

ChFfrfRecoveredBeam ChFfrfBeamRecovery::Recover(const ChFrame<>& frame, const ChVectorN<double, 12>& u) const {
    ChVectorN<double, 12> local;
    const unsigned int nodes[2] = {node_a, node_b};
    Eigen::Vector3d theta[2];
    for (int i = 0; i < 2; ++i) {
        theta[i] = u.segment<3>(6 * i + 3);
        if (theta[i].norm() > CH_PI - 1e-6)
            throw std::invalid_argument("FFRF recovery: elastic rotation of node " + std::to_string(nodes[i]) + " reaches the principal chart cut");
        local.segment<3>(6 * i) = reference_rotation.RotateBack(ChVector3d(u.segment<3>(6 * i))).eigen();
        local.segment<3>(6 * i + 3) = reference_rotation.RotateBack(ChVector3d(theta[i])).eigen();
    }
    // K_e u_e is the gradient of the element energy with respect to the end displacements and to the elastic
    // rotation vectors theta of the end nodes. ChFfrfBody couples a rotational node through theta, so the torque
    // it applies to the node is L(theta)^T times the moment part, L the inverse left Jacobian, in frame axes.
    // Written in the end's current section axes Exp(theta) R_b, that torque is L(theta) times the moment part,
    // because Exp(-theta) L(theta)^T = L(theta). The force only changes basis. The two bodies sharing a node then
    // report the moment each applies to it, in the node's own axes.
    const ChVectorN<double, 12> gradient = stiffness * local;
    const Eigen::Matrix3d rb = ChMatrix33<>(reference_rotation);  // element axes to frame axes
    ChFfrfRecoveredBeam recovered;
    ChWrenchd* loads[2] = {&recovered.end_a, &recovered.end_b};
    ChQuaternion<>* axes[2] = {&recovered.rotation_a, &recovered.rotation_b};
    for (int i = 0; i < 2; ++i) {
        ChQuaternion<> elastic;
        elastic.SetFromRotVec(ChVector3d(theta[i]));
        Eigen::Vector3d force = rb * gradient.segment<3>(6 * i), moment = rb * gradient.segment<3>(6 * i + 3);
        loads[i]->force = reference_rotation.RotateBack(elastic.RotateBack(ChVector3d(force)));
        loads[i]->torque = ChVector3d(Eigen::Vector3d(rb.transpose() * (ffrf_rotation::InverseLeft(theta[i]) * moment)));
        *axes[i] = frame.GetRot() * elastic * reference_rotation;
    }
    return recovered;
}

ChFfrfRecoveredState ChFfrfReductionResult::Recover(const ChFrame<>& frame, const ChVectorDynamic<>& q) const {
    if (q.size() != Psi.cols() || !q.allFinite())
        throw std::invalid_argument("FFRF recovery q is nonfinite or incomplete");
    ChVectorDynamic<> u = Psi * q;
    ChFfrfRecoveredState state;
    state.nodes.reserve(reference_positions.rows());
    state.beams.reserve(beam_recovery.size());
    for (int i = 0; i < reference_positions.rows(); ++i) {
        const int row = node_dof_offsets[i];
        ChVector3d x(reference_positions.row(i).transpose() + u.segment<3>(row));
        ChQuaternion<> rotation = frame.GetRot();
        if (node_dof_offsets[i + 1] - row == 6) {
            ChQuaternion<> elastic;
            elastic.SetFromRotVec(ChVector3d(u.segment<3>(row + 3)));
            rotation = rotation * elastic * reference_rotations[i];
        }
        state.nodes.emplace_back(frame.TransformPointLocalToParent(x), rotation);
    }
    for (const auto& beam : beam_recovery) {
        ChVectorN<double, 12> ends;
        ends << u.segment<6>(node_dof_offsets[beam.node_a]), u.segment<6>(node_dof_offsets[beam.node_b]);
        state.beams.push_back(beam.Recover(frame, ends));
    }
    state.solids.reserve(solid_recovery.size());
    for (const auto& solid : solid_recovery) {
        ChVectorN<double, 12> local;
        for (int i = 0; i < 4; ++i)
            local.segment<3>(3 * i) = u.segment<3>(node_dof_offsets[solid.nodes[i]]);
        state.solids.push_back(solid.stress * local);
    }
    return state;
}

void ChFfrfReductionResult::WriteVTK(const std::string& file, const ChFrame<>& frame, const ChVectorDynamic<>& q) const {
    const auto state = Recover(frame, q);
    const ChVectorDynamic<> u = Psi * q;
    std::ofstream out(file);
    if (!out)
        throw std::invalid_argument("FFRF VTK file " + file + " cannot be created");
    auto finish = [&]() {
        out.close();  // flush, so that a failed final write is detected
        if (!out)
            throw std::runtime_error("FFRF VTK file " + file + " could not be written completely");
    };
    const int n = int(reference_positions.rows()), cells = int(beam_recovery.size() + solid_recovery.size());
    // Full round-trip precision: far from the origin, fewer digits would lose small displacements.
    out << std::setprecision(std::numeric_limits<double>::max_digits10) << "# vtk DataFile Version 3.0\nChFfrf recovered state\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS " << n
        << " double\n";
    for (const auto& node : state.nodes)
        out << node.GetPos().x() << ' ' << node.GetPos().y() << ' ' << node.GetPos().z() << '\n';
    out << "CELLS " << cells << ' ' << 3 * beam_recovery.size() + 5 * solid_recovery.size() << '\n';
    for (const auto& beam : beam_recovery)
        out << "2 " << beam.node_a << ' ' << beam.node_b << '\n';
    for (const auto& solid : solid_recovery)
        out << "4 " << solid.nodes[0] << ' ' << solid.nodes[1] << ' ' << solid.nodes[2] << ' ' << solid.nodes[3] << '\n';
    out << "CELL_TYPES " << cells << '\n';
    for (size_t i = 0; i < beam_recovery.size(); ++i)
        out << "3\n";  // VTK_LINE
    for (size_t i = 0; i < solid_recovery.size(); ++i)
        out << "10\n";  // VTK_TETRA
    out << "POINT_DATA " << n << "\nVECTORS displacement double\n";
    for (int i = 0; i < n; ++i)
        out << u[node_dof_offsets[i]] << ' ' << u[node_dof_offsets[i] + 1] << ' ' << u[node_dof_offsets[i] + 2] << '\n';
    if (!cells) {
        finish();
        return;
    }
    out << "CELL_DATA " << cells << "\nSCALARS beam_axial_force double 1\nLOOKUP_TABLE default\n";
    for (const auto& beam : state.beams)
        out << beam.Section(0).force.x() << '\n';
    for (size_t i = 0; i < solid_recovery.size(); ++i)
        out << "0\n";
    out << "SCALARS von_mises_stress double 1\nLOOKUP_TABLE default\n";
    for (size_t i = 0; i < beam_recovery.size(); ++i)
        out << "0\n";
    for (const auto& s : state.solids)
        out << std::sqrt(0.5 * ((s[0] - s[1]) * (s[0] - s[1]) + (s[1] - s[2]) * (s[1] - s[2]) + (s[2] - s[0]) * (s[2] - s[0])) + 3 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]))
            << '\n';
    out << "TENSORS stress double\n";  // frame basis
    for (size_t i = 0; i < beam_recovery.size(); ++i)
        out << "0 0 0 0 0 0 0 0 0\n";
    for (const auto& s : state.solids)
        out << s[0] << ' ' << s[3] << ' ' << s[5] << ' ' << s[3] << ' ' << s[1] << ' ' << s[4] << ' ' << s[5] << ' ' << s[4] << ' ' << s[2] << '\n';
    finish();
}

ChFfrfReductionResult ChFfrfReduction::Build(const fea::ChMesh& mesh,
                                             const std::vector<std::shared_ptr<fea::ChNodeFEAxyz>>& boundary,
                                             unsigned int num_modes,
                                             bool gravity_shapes) {
    return BuildImpl(mesh, {boundary.begin(), boundary.end()}, num_modes, gravity_shapes);
}

ChFfrfReductionResult ChFfrfReduction::Build(const fea::ChMesh& mesh,
                                             const std::vector<std::shared_ptr<fea::ChNodeFEAxyzrot>>& boundary,
                                             unsigned int num_modes,
                                             bool gravity_shapes) {
    return BuildImpl(mesh, {boundary.begin(), boundary.end()}, num_modes, gravity_shapes);
}

ChFfrfReductionResult ChFfrfReduction::BuildWithRotations(const fea::ChMesh& mesh,
                                                          const std::vector<std::shared_ptr<fea::ChNodeFEAxyzrot>>& boundary,
                                                          unsigned int num_modes,
                                                          bool gravity_shapes) {
    return BuildImpl(mesh, {boundary.begin(), boundary.end()}, num_modes, gravity_shapes, true);
}

ChFfrfReductionResult ChFfrfReduction::BuildImpl(const fea::ChMesh& mesh,
                                                 const std::vector<std::shared_ptr<fea::ChNodeFEAbase>>& boundary,
                                                 unsigned int num_modes,
                                                 bool gravity_shapes,
                                                 bool boundary_rotations) {
    if (!mesh.GetSystem() || !mesh.IsInitialized())
        throw std::invalid_argument("FFRF source mesh is not initialized; add it to a system and call Setup before reduction");
    const int n = int(mesh.GetNodes().size());
    const int boundary_stride = boundary_rotations ? 6 : 3;
    const int nb = boundary_stride * int(boundary.size());
    if (nb < (boundary_rotations ? 6 : 9) || int(boundary.size()) > n)
        throw std::invalid_argument("FFRF boundary count is insufficient or exceeds the source node count; retain one xyzrot node or three noncollinear xyz nodes");

    // Element matrices are small and dense; only their nonzero entries enter the sparse full operators.
    ChFfrfReductionResult result;
    int nv = 0;
    for (auto& node : mesh.GetNodes()) {
        result.node_dof_offsets.push_back(nv);
        nv += node->GetNumCoordsVelLevel();
    }
    result.node_dof_offsets.push_back(nv);
    result.M.resize(nv, nv);
    result.K.resize(nv, nv);
    std::vector<Eigen::Triplet<double>> mass_entries, stiffness_entries;
    auto append = [](std::vector<Eigen::Triplet<double>>& entries, const ChMatrixDynamic<>& block, int row, int col) {
        for (int i = 0; i < block.rows(); ++i)
            for (int j = 0; j < block.cols(); ++j)
                if (block(i, j) != 0)
                    entries.emplace_back(row + i, col + j, block(i, j));
    };
    result.reference_positions.resize(n, 3);
    result.reference_rotations.resize(n, QUNIT);
    ChVectorDynamic<> position_error(n);
    std::unordered_map<fea::ChNodeFEAbase*, int> index;
    std::vector<ChFfrfTetrahedron> tetrahedra;
    std::vector<unsigned int> tetrahedron_elements;
    SurfaceBuilder surface;
    for (int i = 0; i < n; ++i) {
        auto base = mesh.GetNodes()[i];
        auto node = std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(base);
        auto beam = std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(base);
        if (base->IsFixed() || (!node && !beam))
            throw std::invalid_argument("FFRF source node " + std::to_string(i) + " is fixed or unsupported");
        const int row = result.node_dof_offsets[i];
        if (node) {
            if (!node->GetPos().eigen().allFinite() || !node->GetX0().eigen().allFinite())
                throw std::invalid_argument("FFRF source node " + std::to_string(i) + " is not at a finite reference position");
            position_error[i] = (node->GetPos() - node->GetX0()).eigen().stableNorm();
            result.reference_positions.row(i) = node->GetX0().eigen().transpose();
            append(mass_entries, node->GetMass() * Eigen::Matrix3d::Identity(), row, row);
        } else {
            if (!beam->GetPos().eigen().allFinite() || !beam->GetRot().eigen().allFinite() || !beam->GetX0().GetPos().eigen().allFinite() ||
                !beam->GetX0().GetRot().eigen().allFinite() || (beam->GetX0().GetRot().GetConjugate() * beam->GetRot()).GetRotVec().Length() > 1e-12)
                throw std::invalid_argument("FFRF source node " + std::to_string(i) + " is not at a finite reference pose");
            position_error[i] = (beam->GetPos() - beam->GetX0().GetPos()).eigen().stableNorm();
            result.reference_positions.row(i) = beam->GetX0().GetPos().eigen().transpose();
            result.reference_rotations[i] = beam->GetX0().GetRot();
            append(mass_entries, beam->GetMass() * Eigen::Matrix3d::Identity(), row, row);
            auto rotation = beam->GetRotMat();
            append(mass_entries, rotation * beam->GetInertia() * rotation.transpose(), row + 3, row + 3);
        }
        if (!index.emplace(base.get(), i).second)
            throw std::invalid_argument("FFRF source node " + std::to_string(i) + " is duplicated");
    }
    const double length = ReferenceLength(result.reference_positions);
    for (int i = 0; i < n; ++i)
        if (!(position_error[i] <= 1e-12 * length))
            throw std::invalid_argument("FFRF source node " + std::to_string(i) + " position differs from reference" + MeasuredLimit(position_error[i], 1e-12 * length));
    unsigned int element_index = 0;
    for (auto& element : mesh.GetElements()) {
        const std::string label = "FFRF element " + std::to_string(element_index);
        const bool beam = bool(std::dynamic_pointer_cast<fea::ChElementBeamEuler>(element));
        const int stride = beam ? 6 : 3;
        if (element->GetNumNodes() == 0 || element->GetNumCoordsPosLevel() != stride * element->GetNumNodes())
            throw std::invalid_argument(label + " has unsupported coordinates; supported: displacement-only elements and Euler beams");
        // Validate the complete connectivity before any element operation or lookup of a neighboring node.
        for (int i = 0; i < int(element->GetNumNodes()); ++i)
            if (!element->GetNode(i) || !index.count(element->GetNode(i).get()) || int(element->GetNodeNumCoordsPosLevel(i)) != stride ||
                int(element->GetNode(i)->GetNumCoordsVelLevel()) != stride)
                throw std::invalid_argument(label + " local node " + std::to_string(i) + " is unlisted or has incompatible coordinates");
        const int ne = stride * element->GetNumNodes();
        ChMatrixDynamic<> positions(element->GetNumNodes(), 3);
        for (int i = 0; i < positions.rows(); ++i)
            positions.row(i) = result.reference_positions.row(index.at(element->GetNode(i).get()));
        const double element_length = BoundingBoxDiagonal(positions);
        if (!std::isfinite(element_length) || (beam && element_length == 0))
            throw std::invalid_argument(label + " has an invalid reference length");
        ChVectorDynamic<> inverse_scale = ChVectorDynamic<>::Ones(ne);
        if (beam)
            for (int i = 0; i < positions.rows(); ++i)
                inverse_scale.segment<3>(stride * i + 3).setConstant(1 / element_length);
        ChMatrixDynamic<> ke(ne, ne), me(ne, ne);
        // Internal-force routines also include damping and gyroscopic terms. Temporarily remove rates so the
        // check measures only the elastic reference offset, restoring the source even if evaluation throws.
        struct RestRates {
            std::vector<std::function<void()>> restore;
            ~RestRates() {
                for (auto& action : restore)
                    action();
            }
        } rates;
        for (int i = 0; i < int(element->GetNumNodes()); ++i) {
            if (auto node = std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(element->GetNode(i))) {
                auto v = node->GetPosDt();
                rates.restore.emplace_back([node, v]() { node->SetPosDt(v); });
                node->SetPosDt(VNULL);
            } else if (auto frame_node = std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(element->GetNode(i))) {
                auto v = frame_node->GetPosDt(), w = frame_node->GetAngVelLocal();
                rates.restore.emplace_back([frame_node, v, w]() {
                    frame_node->SetPosDt(v);
                    frame_node->SetAngVelLocal(w);
                });
                frame_node->SetPosDt(VNULL);
                frame_node->SetAngVelLocal(VNULL);
            }
        }
        // The internal forces come first, because the stiffness of some elements uses quantities from their calculation.
        ChVectorDynamic<> reference_force(ne);
        element->ComputeInternalForces(reference_force);
        element->ComputeKRMmatricesGlobal(ke, 1, 0, 0);
        element->ComputeKRMmatricesGlobal(me, 0, 0, 1);
        if (!ke.allFinite() || !me.allFinite())
            throw std::invalid_argument(label + " has nonfinite operators");
        const double force_error = reference_force.cwiseProduct(inverse_scale).norm();
        const double force_limit = 1e-10 * (inverse_scale.asDiagonal() * ke * inverse_scale.asDiagonal()).norm() * element_length;
        if (!(force_error <= force_limit))
            throw std::invalid_argument(label + " has nonzero elastic reference forces" + MeasuredLimit(force_error, force_limit));
        if (beam) {
            ChMatrixDynamic<> transform = ChMatrixDynamic<>::Identity(ne, ne);
            for (int i = 0; i < int(element->GetNumNodes()); ++i) {
                auto node = std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(element->GetNode(i));
                if (!node)
                    throw std::invalid_argument(label + " local node " + std::to_string(i) + " is not xyzrot");
                // Chrono's rotational velocity entries use node axes; the reduced elastic rotations use common axes.
                transform.block<3, 3>(6 * i + 3, 6 * i + 3) = node->GetRotMat().transpose();
                const double coupling = me.block<3, 3>(6 * i, 6 * i + 3).norm();
                const double coupling_limit = 1e-12 * std::sqrt(me.block<3, 3>(6 * i, 6 * i).norm()) * std::sqrt(me.block<3, 3>(6 * i + 3, 6 * i + 3).norm());
                if (!(coupling <= coupling_limit))
                    throw std::invalid_argument(label + " local node " + std::to_string(i) + " has translation-rotation mass coupling (offset mass center)" +
                                                MeasuredLimit(coupling, coupling_limit));
            }
            ke = (transform.transpose() * ke * transform).eval();
            me = (transform.transpose() * me * transform).eval();
        }
        ChMatrixDynamic<> rigid = ChMatrixDynamic<>::Zero(ne, 6);
        const auto origin = positions.row(0);
        for (int i = 0; i < int(element->GetNumNodes()); ++i) {
            rigid.block<3, 3>(stride * i, 0).setIdentity();
            rigid.block<3, 3>(stride * i, 3) = -Skew((positions.row(i) - origin).transpose());
            if (beam)
                rigid.block<3, 3>(stride * i + 3, 3).setIdentity();
        }
        const ChMatrixDynamic<> scaled_ke = inverse_scale.asDiagonal() * ke * inverse_scale.asDiagonal();
        const ChMatrixDynamic<> scaled_rigid = ScaledRigidBasis(rigid, inverse_scale, element_length > 0 ? element_length : length);
        const double rigid_error = (scaled_ke * scaled_rigid).norm();
        const double rigid_limit = 1e-10 * scaled_ke.norm() * scaled_rigid.norm();
        if (!(rigid_error <= rigid_limit))
            throw std::invalid_argument(label + " stiffness does not annihilate all six rigid motions" + MeasuredLimit(rigid_error, rigid_limit));
        for (int i = 0; i < int(element->GetNumNodes()); ++i) {
            for (int j = 0; j < int(element->GetNumNodes()); ++j) {
                int row = result.node_dof_offsets[index.at(element->GetNode(i).get())];
                int col = result.node_dof_offsets[index.at(element->GetNode(j).get())];
                append(stiffness_entries, ke.block(stride * i, stride * j, stride, stride), row, col);
                append(mass_entries, me.block(stride * i, stride * j, stride, stride), row, col);
            }
        }
        if (beam) {
            auto euler = std::static_pointer_cast<fea::ChElementBeamEuler>(element);
            ChFfrfBeamRecovery data;
            data.element_index = element_index;
            data.node_a = index.at(element->GetNode(0).get());
            data.node_b = index.at(element->GetNode(1).get());
            data.reference_rotation = euler->GetRefRotation();
            ChMatrixNM<double, 12, 12> rotation = ChMatrixNM<double, 12, 12>::Zero();
            for (int i = 0; i < 4; ++i)
                rotation.block<3, 3>(3 * i, 3 * i) = ChMatrix33<>(data.reference_rotation);
            data.stiffness = rotation.transpose() * ke * rotation;
            data.section_shape = euler->GetSection()->GetDrawShape();
            result.beam_recovery.push_back(std::move(data));
        } else if (auto tet = std::dynamic_pointer_cast<fea::ChElementTetraCorot_4>(element)) {
            std::array<unsigned int, 4> nodes;
            for (int i = 0; i < 4; ++i)
                nodes[i] = index.at(element->GetNode(i).get());
            tetrahedra.push_back({nodes, tet->GetMaterial()->GetYoungModulus(), tet->GetMaterial()->GetPoissonRatio()});
            tetrahedron_elements.push_back(element_index);
        }
        // Faces of the solid elements on their corner nodes, for the surface.
        if (auto tetrahedron = std::dynamic_pointer_cast<fea::ChElementTetrahedron>(element)) {
            Eigen::Vector3d center = Eigen::Vector3d::Zero();
            for (int i = 0; i < 4; ++i)
                center += result.reference_positions.row(index.at(tetrahedron->GetTetrahedronNode(i).get())).transpose() / 4;
            for (int f = 0; f < 4; ++f) {
                fea::ChTetrahedronFace face(tetrahedron, char(f));
                surface.AddSolidFace({unsigned(index.at(face.GetNode(0).get())), unsigned(index.at(face.GetNode(1).get())), unsigned(index.at(face.GetNode(2).get())), 0}, 3,
                                     center);
            }
        } else if (auto hexahedron = std::dynamic_pointer_cast<fea::ChElementHexahedron>(element)) {
            Eigen::Vector3d center = Eigen::Vector3d::Zero();
            for (int i = 0; i < 8; ++i)
                center += result.reference_positions.row(index.at(hexahedron->GetHexahedronNode(i).get())).transpose() / 8;
            for (int f = 0; f < 6; ++f) {
                fea::ChHexahedronFace face(hexahedron, char(f));
                std::array<unsigned int, 4> nodes;
                for (int k = 0; k < 4; ++k)
                    nodes[k] = index.at(face.GetNode(k).get());
                surface.AddSolidFace(nodes, 4, center);
            }
        }
        ++element_index;
    }
    result.surface = surface.Build(result.reference_positions);
    result.M.setFromTriplets(mass_entries.begin(), mass_entries.end());
    result.K.setFromTriplets(stiffness_entries.begin(), stiffness_entries.end());
    // Release assembly storage before factorization and the rectangular invariant products.
    std::vector<Eigen::Triplet<double>>().swap(mass_entries);
    std::vector<Eigen::Triplet<double>>().swap(stiffness_entries);
    AppendSolidRecovery(result, tetrahedra, tetrahedron_elements);
    std::vector<bool> retained(n, false);
    for (int boundary_index = 0; boundary_index < int(boundary.size()); ++boundary_index) {
        const auto& node = boundary[boundary_index];
        if (!node || !index.count(node.get()) || retained[index.at(node.get())])
            throw std::invalid_argument("FFRF boundary node " + std::to_string(boundary_index) + " is null, unlisted, or duplicated");
        int id = index.at(node.get());
        retained[id] = true;
        result.boundary_indices.push_back(id);
        if (boundary_rotations) {
            auto beam = std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(node);
            if (!beam)
                throw std::invalid_argument("FFRF boundary node " + std::to_string(boundary_index) + " is not xyzrot");
            result.model.boundary_rotations.push_back(beam->GetX0().GetRot());
        }
    }
    // Only retained coordinates remain loadable or constrainable after the source mesh is discarded.
    // Rotations of a translation-only boundary are internal coordinates too.
    std::unordered_map<ChVariables*, int> internal_variables;
    auto reject_load = [&](int i, const std::string& kind) {
        throw std::invalid_argument("FFRF source node " + std::to_string(i) + " has " + kind + "; make it a boundary node and apply the load in the reduced system");
    };
    ChVectorDynamic<> applied(6);
    for (int i = 0; i < n; ++i) {
        const auto& node = mesh.GetNodes()[i];
        auto point = std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(node);
        auto frame = std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(node);
        const bool internal_rotations = frame && (!retained[i] || !boundary_rotations);
        if (retained[i] && !internal_rotations)
            continue;
        internal_variables[point ? static_cast<ChVariables*>(&point->Variables()) : &frame->Variables()] = i;
        applied.setZero();
        node->NodeIntLoadResidual_F_applied(0, applied, 1.0);
        if (!retained[i] && !applied.head<3>().isZero(0))
            reject_load(i, "an applied force");
        if (internal_rotations && !applied.tail<3>().isZero(0))
            reject_load(i, "an applied torque on internal rotations");
    }
    std::function<void(const ChAssembly&)> inspect = [&](const ChAssembly& assembly) {
        for (const auto& item : assembly.GetOtherPhysicsItems()) {
            if (auto nested = std::dynamic_pointer_cast<ChAssembly>(item))
                inspect(*nested);
            if (auto container = std::dynamic_pointer_cast<ChLoadContainer>(item)) {
                int load_index = 0;
                for (const auto& load : container->GetLoadList()) {
                    std::vector<std::shared_ptr<ChLoadable>> loadables;
                    if (auto standard = std::dynamic_pointer_cast<ChLoad>(load))
                        loadables.push_back(standard->loader->GetLoadable());
                    else if (auto custom = std::dynamic_pointer_cast<ChLoadCustom>(load))
                        loadables.push_back(custom->loadable);
                    else if (auto multiple = std::dynamic_pointer_cast<ChLoadCustomMultiple>(load))
                        loadables = multiple->loadables;
                    else
                        throw std::invalid_argument("FFRF attached load " + std::to_string(load_index) +
                                                    " has uninspectable ownership; apply it to a boundary node in the reduced system");
                    for (const auto& loadable : loadables) {
                        std::vector<ChVariables*> variables;
                        loadable->LoadableGetVariables(variables);
                        for (auto variable : variables)
                            if (internal_variables.count(variable))
                                reject_load(internal_variables.at(variable), "attached load " + std::to_string(load_index) + " on internal coordinates");
                    }
                    ++load_index;
                }
            }
        }
        for (const auto& source_mesh : assembly.GetMeshes()) {
            int surface_index = 0;
            for (const auto& surface : source_mesh->GetContactSurfaces()) {
                auto check = [&](fea::ChNodeFEAbase* node) {
                    auto found = index.find(node);
                    if (found != index.end() &&
                        (!retained[found->second] || (!boundary_rotations && result.node_dof_offsets[found->second + 1] - result.node_dof_offsets[found->second] == 6)))
                        reject_load(found->second, "contact surface " + std::to_string(surface_index) + " on internal coordinates");
                };
                if (auto cloud = std::dynamic_pointer_cast<fea::ChContactSurfaceNodeCloud>(surface)) {
                    for (const auto& node : cloud->GetNodes())
                        check(node->GetNode());
                    for (const auto& node : cloud->GetNodesRot())
                        check(node->GetNode());
                } else if (auto triangles = std::dynamic_pointer_cast<fea::ChContactSurfaceMesh>(surface)) {
                    for (const auto& face : triangles->GetTrianglesXYZ())
                        for (int k = 0; k < 3; ++k)
                            check(face->GetNode(k).get());
                    for (const auto& face : triangles->GetTrianglesXYZRot())
                        for (int k = 0; k < 3; ++k)
                            check(face->GetNode(k).get());
                } else if (source_mesh.get() == &mesh) {
                    throw std::invalid_argument("FFRF source contact surface " + std::to_string(surface_index) +
                                                " has uninspectable ownership; recreate contact on boundary nodes in the reduced system");
                }
                ++surface_index;
            }
        }
    };
    inspect(mesh.GetSystem()->GetAssembly());
    ChSparseMatrix constraints;
    mesh.GetSystem()->DescriptorPrepareInject();
    mesh.GetSystem()->GetConstraintJacobianMatrix(constraints);
    std::unordered_map<int, int> internal_columns;
    for (int i = 0; i < n; ++i)
        for (int k = retained[i] ? boundary_stride : 0; k < int(result.node_dof_offsets[i + 1] - result.node_dof_offsets[i]); ++k)
            internal_columns[mesh.GetNodes()[i]->NodeGetOffsetVelLevel() + k] = i;
    // Preserve structural zero entries: a constraint can reference an internal variable even if its
    // current derivative vanishes. Inspecting the sparse pattern catches those dormant couplings.
    for (int row = 0; row < constraints.outerSize(); ++row)
        for (ChSparseMatrix::InnerIterator entry(constraints, row); entry; ++entry)
            if (internal_columns.count(entry.col()))
                throw std::invalid_argument("FFRF constraint " + std::to_string(row) + " references source node " + std::to_string(internal_columns.at(entry.col())) +
                                            " internal coordinates; recreate it on boundary nodes in the reduced system");
    return Reduce(std::move(result), num_modes, gravity_shapes, boundary_rotations, length);
}

ChFfrfReductionResult ChFfrfReduction::BuildFromMatrices(const ChMatrixDynamic<>& positions,
                                                         const ChSparseMatrix& M,
                                                         const ChSparseMatrix& K,
                                                         const std::vector<unsigned int>& boundary,
                                                         unsigned int num_modes,
                                                         bool gravity_shapes,
                                                         const std::vector<ChFfrfTetrahedron>& tetrahedra) {
    const int n = int(positions.rows());
    if (positions.cols() != 3 || !positions.allFinite() || boundary.size() < 3 || int(boundary.size()) > n)
        throw std::invalid_argument("FFRF node table is not a finite N x 3 array or the boundary count is out of range");
    if (M.rows() != 3 * n || M.cols() != 3 * n || K.rows() != 3 * n || K.cols() != 3 * n || !Finite(M) || !Finite(K))
        throw std::invalid_argument("FFRF mass or stiffness is nonfinite or does not match the node table; expected 3N x 3N, row 3i + k for node i and axis k");
    // An unconstrained stiffness annihilates rigid motions in the basis of the positions. This also catches a
    // constrained matrix (SPCs applied) and a degree-of-freedom order that differs from the node table.
    const double length = ReferenceLength(positions);
    Eigen::RowVector3d mean = positions.colwise().mean();
    ChMatrixDynamic<> rigid = ChMatrixDynamic<>::Zero(3 * n, 6);
    for (int i = 0; i < n; ++i) {
        rigid.block<3, 3>(3 * i, 0).setIdentity();
        rigid.block<3, 3>(3 * i, 3) = -Skew((positions.row(i) - mean).transpose() / length);
    }
    const double rigid_error = (K * rigid).norm();
    const double rigid_limit = 1e-10 * K.norm() * rigid.norm();
    if (!(rigid_error <= rigid_limit))
        throw std::invalid_argument("FFRF stiffness does not annihilate all six rigid motions of the node table" + MeasuredLimit(rigid_error, rigid_limit));
    ChFfrfReductionResult result;
    result.reference_positions = positions;
    result.reference_rotations.resize(n, QUNIT);
    for (int i = 0; i <= n; ++i)
        result.node_dof_offsets.push_back(3 * i);
    result.M = M;
    result.K = K;
    std::vector<unsigned int> order(tetrahedra.size());
    for (unsigned int t = 0; t < order.size(); ++t)
        order[t] = t;
    AppendSolidRecovery(result, tetrahedra, order);
    SurfaceBuilder surface;
    for (const auto& tet : tetrahedra)
        surface.AddTetrahedron(tet.nodes, positions);
    result.surface = surface.Build(positions);
    std::vector<bool> retained(n, false);
    for (int boundary_index = 0; boundary_index < int(boundary.size()); ++boundary_index) {
        const unsigned int id = boundary[boundary_index];
        if (id >= unsigned(n) || retained[id])
            throw std::invalid_argument("FFRF boundary node " + std::to_string(boundary_index) + " is out of range or duplicated");
        retained[id] = true;
        result.boundary_indices.push_back(id);
    }
    return Reduce(std::move(result), num_modes, gravity_shapes, false, length);
}

ChFfrfReductionResult ChFfrfReduction::Reduce(ChFfrfReductionResult result, unsigned int num_modes, bool gravity_shapes, bool boundary_rotations, double length) {
    const int n = int(result.reference_positions.rows());
    const int nv = int(result.node_dof_offsets.back());
    const int boundary_stride = boundary_rotations ? 6 : 3;
    const int nb = boundary_stride * int(result.boundary_indices.size());
    if (!Finite(result.M) || !Finite(result.K) || result.M.norm() == 0 || result.K.norm() == 0)
        throw std::invalid_argument("FFRF assembled element operators are zero or nonfinite");
    ChVectorDynamic<> inverse_scale = ChVectorDynamic<>::Ones(nv);
    for (int i = 0; i < n; ++i)
        if (result.node_dof_offsets[i + 1] - result.node_dof_offsets[i] == 6)
            inverse_scale.segment<3>(result.node_dof_offsets[i] + 3).setConstant(1 / length);
    auto check_symmetry = [&](const ChSparseMatrix& matrix, const char* name) {
        const auto scaled = ScaleOperator(matrix, inverse_scale);
        const double error = (scaled - ChSparseMatrix(scaled.transpose())).norm();
        const double limit = 1e-12 * scaled.norm();
        if (!(error <= limit))
            throw std::invalid_argument(std::string("FFRF assembled reference ") + name + " is nonsymmetric" + MeasuredLimit(error, limit));
    };
    check_symmetry(result.M, "mass");
    check_symmetry(result.K, "stiffness");
    result.M = (0.5 * (result.M + ChSparseMatrix(result.M.transpose()))).eval();
    result.K = (0.5 * (result.K + ChSparseMatrix(result.K.transpose()))).eval();

    // Exact translational kinetic energy requires scalar-times-I blocks; rotary inertia is frozen separately.
    std::vector<int> owner(nv), component(nv);
    for (int i = 0; i < n; ++i)
        for (int row = result.node_dof_offsets[i]; row < int(result.node_dof_offsets[i + 1]); ++row) {
            owner[row] = i;
            component[row] = row - result.node_dof_offsets[i];
        }
    ChVectorDynamic<> weights = ChVectorDynamic<>::Zero(n);
    const double mass_tolerance = 1e-12 * ScaleOperator(result.M, inverse_scale).norm();
    std::unordered_set<uint64_t> checked_blocks;
    for (int row = 0; row < nv; ++row)
        for (ChSparseMatrix::InnerIterator it(result.M, row); it; ++it) {
            int i = owner[row], j = owner[it.col()], a = component[row], b = component[it.col()];
            if (a < 3 && b < 3) {
                // Visit each occupied node pair through its sparse entries, but check all nine coefficients.
                // Missing diagonals are implicit zeros and must obey the same isotropy requirement.
                if (checked_blocks.insert(uint64_t(i) * n + j).second) {
                    const int ri = result.node_dof_offsets[i], rj = result.node_dof_offsets[j];
                    const double scalar = result.M.coeff(ri, rj);
                    for (int x = 0; x < 3; ++x)
                        for (int y = 0; y < 3; ++y) {
                            const double error = std::abs(result.M.coeff(ri + x, rj + y) - (x == y ? scalar : 0));
                            if (!(error <= mass_tolerance))
                                throw std::invalid_argument("FFRF node pair (" + std::to_string(i) + ", " + std::to_string(j) + ") has anisotropic translational mass" +
                                                            MeasuredLimit(error, mass_tolerance));
                        }
                }
                if (a == 0 && b == 0)
                    weights[j] += it.value();
            } else if (a < 3 || b < 3) {
                const double error = std::abs(it.value()) * inverse_scale[row] * inverse_scale[it.col()];
                if (!(error <= mass_tolerance))
                    throw std::invalid_argument("FFRF node pair (" + std::to_string(i) + ", " + std::to_string(j) + ") has translation-rotation mass coupling" +
                                                MeasuredLimit(error, mass_tolerance));
            }
        }
    {
        SparseFactor mass_factor(result.M);
        if (!Positive(mass_factor))
            throw std::invalid_argument("FFRF assembled FE mass is not positive definite");
    }
    result.reference_center = ChVector3d(result.reference_positions.transpose() * weights / weights.sum());
    result.reference_positions.rowwise() -= result.reference_center.eigen().transpose();
    std::vector<int> b, internal;
    std::vector<bool> retained(n, false);
    for (unsigned int id : result.boundary_indices) {
        retained[id] = true;
        for (int k = 0; k < boundary_stride; ++k)
            b.push_back(result.node_dof_offsets[id] + k);
    }
    for (int i = 0; i < n; ++i)
        for (unsigned int k = result.node_dof_offsets[i]; k < result.node_dof_offsets[i + 1]; ++k)
            if (!retained[i] || k >= result.node_dof_offsets[i] + boundary_stride)
                internal.push_back(k);
    if (num_modes > internal.size())
        throw std::invalid_argument("FFRF requested mode count exceeds the internal coordinate count");
    result.num_requested_modes = num_modes;
    int nq = nb + num_modes;
    result.Psi.setZero(nv, nq);
    for (int i = 0; i < nb; ++i)
        result.Psi(b[i], i) = 1;
    if (!internal.empty()) {
        auto kii = Select(result.K, internal, internal);
        SparseFactor factor(kii);
        if (!Positive(factor))
            throw std::invalid_argument("FFRF fixed-interface stiffness is singular or indefinite; the boundary must restrain all internal rigid motions and mechanisms");
        const ChMatrixDynamic<> kib = -ChMatrixDynamic<>(Select(result.K, internal, b));
        ChMatrixDynamic<> si = factor.solve(kib);
        // One step of iterative refinement: the static shapes must reproduce the rigid motions to roundoff, and the
        // accuracy of the fixed-interface solve degrades as the mesh between boundary nodes is refined.
        si += factor.solve(kib - kii * si);
        for (int i = 0; i < int(internal.size()); ++i)
            result.Psi.block(internal[i], 0, 1, nb) = si.row(i);
        if (num_modes) {
            auto mii = Select(result.M, internal, internal);
            ChMatrixDynamic<> modes;
            ChVectorDynamic<> eigenvalues;
            auto same_group = [](double a, double b) { return std::abs(a - b) <= 1e-6 * std::max(std::abs(a), std::abs(b)); };
            if (internal.size() <= 64) {
                // The dense operators are bounded by 64 square, never by the full mesh size.
                Eigen::GeneralizedSelfAdjointEigenSolver<ChMatrixDynamic<>> eig{ChMatrixDynamic<>(kii), ChMatrixDynamic<>(mii)};
                if (eig.info() != Eigen::Success)
                    throw std::runtime_error("FFRF tiny fixed-interface eigensolution failed");
                while (num_modes < internal.size() && same_group(eig.eigenvalues()[result.num_requested_modes - 1], eig.eigenvalues()[num_modes]))
                    ++num_modes;
                modes = eig.eigenvectors().leftCols(num_modes);
                eigenvalues = eig.eigenvalues().head(num_modes);
            } else {
                if (num_modes >= internal.size() - 1)
                    throw std::invalid_argument("FFRF sparse eigensolution has fewer than two unretained internal coordinates");
                ChGeneralizedEigenSolverLanczos solver;
                solver.SetTolerance(1e-13);
                solver.SetMaxIterations(2000);
                auto solve = [&](unsigned count, ChMatrixDynamic<>& vectors, ChVectorDynamic<>& values) {
                    if (solver.Solve(kii, mii, vectors, values, count, 0) != int(count))
                        throw std::runtime_error("FFRF sparse fixed-interface eigensolution did not converge");
                    // A small Rayleigh-Ritz solve restores mass orthogonality within repeated eigenspaces.
                    ChMatrixDynamic<> kr = vectors.transpose() * (kii * vectors), mr = vectors.transpose() * (mii * vectors);
                    Eigen::GeneralizedSelfAdjointEigenSolver<ChMatrixDynamic<>> ritz(kr, mr);
                    if (ritz.info() != Eigen::Success)
                        throw std::runtime_error("FFRF fixed-interface Ritz projection failed");
                    vectors = (vectors * ritz.eigenvectors()).eval();
                    values = ritz.eigenvalues();
                };
                solve(num_modes, modes, eigenvalues);
                // A separate lookahead preserves the existing basis bit for bit when the requested cutoff
                // is already complete. This extra eigensolve is offline, never part of the time step.
                unsigned probe = num_modes;
                while (true) {
                    unsigned next = std::min(unsigned(internal.size() - 2), probe + 4);
                    if (next <= probe)
                        throw std::invalid_argument("FFRF cutoff group reaches the uncertifiable end of the sparse spectrum; request fewer modes");
                    probe = next;
                    ChMatrixDynamic<> vectors;
                    ChVectorDynamic<> values;
                    solve(probe, vectors, values);
                    unsigned complete = result.num_requested_modes;
                    while (complete < probe && same_group(values[result.num_requested_modes - 1], values[complete]))
                        ++complete;
                    if (complete == probe)
                        continue;
                    if (complete > num_modes) {
                        num_modes = complete;
                        modes = vectors.leftCols(num_modes);
                        eigenvalues = values.head(num_modes);
                    }
                    break;
                }
            }
            if (!modes.allFinite() || !eigenvalues.allFinite() || eigenvalues[0] <= 0)
                throw std::runtime_error("FFRF fixed-interface eigensolution is nonpositive or nonfinite");
            result.num_dynamic_modes = num_modes;
            result.fixed_interface_eigenvalues = eigenvalues;
            nq = nb + num_modes;
            result.Psi.conservativeResize(Eigen::NoChange, nq);
            // Added modes must still vanish at every boundary, including newly allocated columns.
            result.Psi.rightCols(num_modes).setZero();
            // Fix eigenvector signs for reproducible exports. Repeated eigenspaces remain basis invariant.
            for (unsigned int j = 0; j < num_modes; ++j) {
                Eigen::Index pivot;
                modes.col(j).cwiseAbs().maxCoeff(&pivot);
                if (modes(pivot, j) < 0)
                    modes.col(j) *= -1;
            }
            for (int i = 0; i < int(internal.size()); ++i)
                result.Psi.block(internal[i], nb, 1, num_modes) = modes.row(i);
        }
        if (gravity_shapes) {
            auto mii = Select(result.M, internal, internal);
            ChMatrixDynamic<> translations = ChMatrixDynamic<>::Zero(nv, 3);
            for (int i = 0; i < n; ++i)
                translations.block<3, 3>(result.node_dof_offsets[i], 0).setIdentity();
            ChMatrixDynamic<> loads = result.M * translations;
            ChMatrixDynamic<> fi(internal.size(), 3), basis(internal.size(), num_modes + 3);
            for (int i = 0; i < int(internal.size()); ++i) {
                fi.row(i) = loads.row(internal[i]);
                basis.block(i, 0, 1, num_modes) = result.Psi.block(internal[i], nb, 1, num_modes);
            }
            ChMatrixDynamic<> responses = factor.solve(fi);
            int count = num_modes;
            for (int axis = 0; axis < 3; ++axis) {
                ChVectorDynamic<> shape = responses.col(axis);
                double original_norm = std::sqrt(shape.dot(mii * shape));
                // Two mass-Gram-Schmidt passes protect orthogonality when a retained mode nearly spans the response.
                for (int pass = 0; pass < 2; ++pass)
                    shape -= basis.leftCols(count) * (basis.leftCols(count).transpose() * (mii * shape));
                double residual_norm = std::sqrt(std::max(0.0, shape.dot(mii * shape)));
                if (residual_norm > 1e-10 * original_norm) {
                    basis.col(count++) = shape / residual_norm;
                    ++result.num_gravity_shapes;
                }
            }
            result.Psi.conservativeResize(Eigen::NoChange, nb + count);
            result.Psi.rightCols(result.num_gravity_shapes).setZero();
            for (int i = 0; i < int(internal.size()); ++i)
                result.Psi.block(internal[i], nb + num_modes, 1, result.num_gravity_shapes) = basis.block(i, num_modes, 1, result.num_gravity_shapes);
            nq = nb + count;
        }
    }
    ChMatrixDynamic<> u0 = ChMatrixDynamic<>::Zero(nv, 6);
    for (int i = 0; i < n; ++i) {
        int row = result.node_dof_offsets[i];
        u0.block<3, 3>(row, 0).setIdentity();
        u0.block<3, 3>(row, 3) = -Skew(result.reference_positions.row(i).transpose());
        if (result.node_dof_offsets[i + 1] - row == 6)
            u0.block<3, 3>(row + 3, 3).setIdentity();
    }
    ChMatrixDynamic<> ubar = ChMatrixDynamic<>::Zero(nq, 6);
    auto& model = result.model;
    model.boundary_reference.resize(result.boundary_indices.size(), 3);
    for (int i = 0; i < int(result.boundary_indices.size()); ++i) {
        model.boundary_reference.row(i) = result.reference_positions.row(result.boundary_indices[i]);
        ubar.block(boundary_stride * i, 0, boundary_stride, 6) = u0.block(result.node_dof_offsets[result.boundary_indices[i]], 0, boundary_stride, 6);
    }
    const double rigid_residual = ScaledRigidBasis(result.Psi * ubar - u0, inverse_scale, length).norm() / ScaledRigidBasis(u0, inverse_scale, length).norm();
    // The static shapes reproduce rigid motion only to the accuracy of the fixed-interface solve, whose condition
    // number grows quickly with mesh refinement between boundary nodes (about N^4 for a beam).
    if (!(rigid_residual <= 1e-8))
        throw std::invalid_argument("FFRF recovery basis cannot reproduce all six rigid motions" + MeasuredLimit(rigid_residual, 1e-8) +
                                    "; on a very fine mesh between boundary nodes this is roundoff in the static shapes: split the body "
                                    "(substructuring) or coarsen the mesh; otherwise check for incompatible reference elements or a "
                                    "boundary that does not determine a frame");
    model.Mbar = result.Psi.transpose() * (result.M * result.Psi);
    model.Kbar = result.Psi.transpose() * (result.K * result.Psi);
    model.Gamma = model.Mbar * ubar;
    // ubar^T Mbar ubar equals the rigid-body mass matrix U0^T M U0, since Psi ubar = U0 was verified above.
    if (Eigen::LLT<ChMatrixDynamic<>>(ubar.transpose() * model.Gamma).info() != Eigen::Success)
        throw std::invalid_argument("FFRF rigid-body mass matrix is singular; give the body mass in three dimensions or rotary inertia");
    ChMatrixDynamic<> w0(nv, 6 + nq), d = ChMatrixDynamic<>::Zero(nv, 3 * nq);
    w0 << u0, result.Psi;
    for (int k = 0; k < nq; ++k)
        for (int i = 0; i < n; ++i)
            // Frozen rotary inertia: only translational velocity rows depend on deformation.
            d.block<3, 3>(result.node_dof_offsets[i], 3 * k) = -Skew(result.Psi.block<3, 1>(result.node_dof_offsets[i], k));
    ChMatrixDynamic<> mw = result.M * w0;
    model.M0 = w0.transpose() * mw;
    model.C = d.transpose() * mw;
    model.H = d.transpose() * (result.M * d);
    return result;
}

void ChFfrfReduction::SetRayleighDamping(ChFfrfReducedModel& model, double alpha, double beta) {
    if (!std::isfinite(alpha) || !std::isfinite(beta) || alpha < 0 || beta < 0)
        throw std::invalid_argument("FFRF Rayleigh alpha or beta is negative or nonfinite");
    model.Rbar = alpha * model.Mbar + beta * model.Kbar;
    // Mbar and Kbar are symmetric only to roundoff; ChFfrfBody requires a symmetric Rbar.
    model.Rbar = (0.5 * (model.Rbar + model.Rbar.transpose())).eval();
}

void ChFfrfReduction::SetModalDamping(ChFfrfReducedModel& model, double damping_ratio) {
    if (!std::isfinite(damping_ratio) || damping_ratio < 0)
        throw std::invalid_argument("FFRF damping ratio is negative or nonfinite");
    const int nq = model.Kbar.rows();
    if (nq < 6 || model.Kbar.cols() != nq || model.Mbar.rows() != nq || model.Mbar.cols() != nq || model.Gamma.rows() != nq || model.Gamma.cols() != 6 || !model.Kbar.allFinite() ||
        !model.Mbar.allFinite())
        throw std::invalid_argument("FFRF damping operators have invalid dimensions or nonfinite values");
    // Remove precisely the six mean-axis gauge directions before the elastic eigensolution.
    ChMatrixDynamic<> gamma = model.Gamma.transpose();
    for (int i = 0; i < 6; ++i) {
        if (!gamma.row(i).allFinite() || gamma.row(i).norm() == 0)
            throw std::invalid_argument("FFRF mean-axis row " + std::to_string(i) + " is invalid");
        gamma.row(i) /= gamma.row(i).norm();
    }
    auto decomposition = gamma.fullPivLu();
    if (decomposition.rank() != 6)
        throw std::invalid_argument("FFRF damping found dependent mean axes");
    // Eigen represents a zero-dimensional kernel with a zero column; it is not an elastic mode.
    if (decomposition.dimensionOfKernel() == 0) {
        model.Rbar = ChMatrixDynamic<>::Zero(model.Kbar.rows(), model.Kbar.cols());
        return;
    }
    ChMatrixDynamic<> null = decomposition.kernel();
    Eigen::GeneralizedSelfAdjointEigenSolver<ChMatrixDynamic<>> eig(null.transpose() * model.Kbar * null, null.transpose() * model.Mbar * null);
    if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite() || !eig.eigenvectors().allFinite() || eig.eigenvalues()[0] <= 0)
        throw std::invalid_argument("FFRF damping found a nonpositive or nonfinite elastic eigensolution");
    ChMatrixDynamic<> mass_modes = model.Mbar * null * eig.eigenvectors();
    model.Rbar = mass_modes * (2 * damping_ratio * eig.eigenvalues().array().sqrt()).matrix().asDiagonal() * mass_modes.transpose();
    model.Rbar = (0.5 * (model.Rbar + model.Rbar.transpose())).eval();  // symmetric to roundoff only
    if (!model.Rbar.allFinite())
        throw std::invalid_argument("FFRF damping matrix is nonfinite");
}

}  // namespace fea
}  // namespace chrono
