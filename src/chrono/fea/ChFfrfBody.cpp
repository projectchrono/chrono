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
// Contributors: Dan Negrut
// =============================================================================
//
// Floating frame of reference (FFRF) body: a reduced flexible body with an explicit floating frame,
// six mean-axis constraints and boundary nodes in absolute coordinates.
//
// =============================================================================

#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfRotation.h"
#include "chrono/fea/ChFfrfTolerances.h"
#include "chrono/physics/ChSystem.h"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <Eigen/Geometry>
#include <stdexcept>
#include <unordered_set>
#include <unordered_map>
#include <functional>
#include <limits>
#include <string>

namespace chrono {
namespace fea {
namespace {
using Mat = ChMatrixDynamic<>;
using Vec = ChVectorDynamic<>;
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using ffrf_tolerances::MeasuredLimit;
M3 Skew(const V3& a) {
    M3 s;
    s << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
    return s;
}

// Principal rotation-vector chart. The frozen beam model is a small-deformation model;
// reject the logarithm's cut instead of silently differentiating across it.
V3 RotationVector(const M3& r, int node_index) {
    Eigen::Quaterniond q(r);
    q.normalize();
    if (q.w() < 0)
        q.coeffs() *= -1;
    double length = q.vec().norm();
    V3 theta = length < 1e-12 ? (2 * q.vec()).eval() : (2 * std::atan2(length, q.w()) / length * q.vec()).eval();
    if (theta.norm() > CH_PI - 1e-6)
        throw std::invalid_argument("FFRF boundary node " + std::to_string(node_index) + " rotation reaches the principal chart cut");
    return theta;
}

// L = J_l(theta)^-1, shared with ChFfrfReductionResult::Recover so recovered moments are the ones applied here.
using ffrf_rotation::LeftCoefficients;
using ffrf_rotation::InverseLeft;

M3 InverseLeftDerivative(const V3& theta, const V3& direction) {
    double a, b;
    LeftCoefficients(theta, a, b);
    M3 s = Skew(theta), h = Skew(direction);
    return -0.5 * h + a * (h * s + s * h) + b * theta.dot(direction) * s * s;
}

}  // namespace

ChFfrfBody::ChFfrfBody(const ChFfrfReducedModel& model)
    : m_model(model),
      m_boundary_mesh(chrono_types::make_shared<fea::ChMesh>()),
      m_num_coords_elastic(int(model.Kbar.rows())),
      m_num_coords_modal(m_num_coords_elastic - (model.boundary_rotations.empty() ? 3 : 6) * int(model.boundary_reference.rows())),
      m_num_coords_boundary((model.boundary_rotations.empty() ? 3 : 6) * int(model.boundary_reference.rows())),
      m_num_coords_vel(m_num_coords_boundary + 6 + std::max(0, m_num_coords_modal)),
      m_num_coords_per_node(model.boundary_rotations.empty() ? 3 : 6),
      m_num_coords_pos_boundary((model.boundary_rotations.empty() ? 3 : 7) * int(model.boundary_reference.rows())),
      m_pose(Vec::Zero(7 + std::max(0, m_num_coords_modal))),
      m_speed(Vec::Zero(6 + std::max(0, m_num_coords_modal))),
      m_acceleration(m_speed),
      m_reactions(Vec::Zero(6)),
      m_variables(6 + std::max(0, m_num_coords_modal)) {
    const bool rotations = !model.boundary_rotations.empty();
    const int num_nodes = int(model.boundary_reference.rows());
    auto size_is = [](const Mat& a, int r, int c) { return a.rows() == r && a.cols() == c && a.allFinite(); };
    if (m_num_coords_boundary < (rotations ? 6 : 9) || m_num_coords_modal < 0 || !size_is(model.boundary_reference, num_nodes, 3) ||
        !size_is(model.Mbar, m_num_coords_elastic, m_num_coords_elastic) || !size_is(model.Kbar, m_num_coords_elastic, m_num_coords_elastic) ||
        !size_is(model.Gamma, m_num_coords_elastic, 6) || !size_is(model.M0, 6 + m_num_coords_elastic, 6 + m_num_coords_elastic) ||
        !size_is(model.C, 3 * m_num_coords_elastic, 6 + m_num_coords_elastic) || !size_is(model.H, 3 * m_num_coords_elastic, 3 * m_num_coords_elastic))
        throw std::invalid_argument("FFRF reduced model has incompatible dimensions or nonfinite data");
    SetToleranceScales();
    if (model.Rbar.size()) {
        if (!size_is(model.Rbar, m_num_coords_elastic, m_num_coords_elastic))
            throw std::invalid_argument("FFRF Rbar is nonfinite or incorrectly sized");
        const Mat scaled = m_inverse_elastic_scale.asDiagonal() * model.Rbar * m_inverse_elastic_scale.asDiagonal();
        const double error = (scaled - scaled.transpose()).norm();
        const double limit = 1e-12 * scaled.norm();
        if (!(error <= limit))
            throw std::invalid_argument("FFRF Rbar is nonsymmetric" + MeasuredLimit(error, limit));
    }
    if (rotations && int(model.boundary_rotations.size()) != num_nodes)
        throw std::invalid_argument("FFRF reference orientation count does not match the boundary node count");
    for (int i = 0; i < int(model.boundary_rotations.size()); ++i) {
        const auto& q = model.boundary_rotations[i];
        if (!q.eigen().allFinite() || std::abs(q.Length() - 1) > 1e-10)
            throw std::invalid_argument("FFRF boundary node " + std::to_string(i) + " has an invalid reference orientation");
    }
    m_pose[3] = 1;
    // Direct solvers use the cross-item KRM mass, never this variable's local inverse.
    m_variables.GetMass().setZero();
    m_variables.GetInvMass().setZero();
    // Boundary nodes at the reference configuration for a frame at the origin, in the model's boundary order. Their
    // mass and inertia stay zero: the boundary FE mass is in the coupled KRM block.
    m_boundary_mesh->SetAutomaticGravity(false);
    std::vector<ChVariables*> refs;
    for (int i = 0; i < num_nodes; ++i) {
        const ChVector3d position(model.boundary_reference.row(i).transpose());
        if (rotations) {
            auto node = chrono_types::make_shared<fea::ChNodeFEAxyzrot>(ChFrame<>(position, model.boundary_rotations[i]));
            node->SetMass(0);
            node->GetInertia().setZero();
            m_rot_nodes.push_back(node);
            m_boundary.push_back(node);
            refs.push_back(&node->Variables());
        } else {
            auto node = chrono_types::make_shared<fea::ChNodeFEAxyz>(position);
            node->SetMass(0);
            m_nodes.push_back(node);
            m_boundary.push_back(node);
            refs.push_back(&node->Variables());
        }
        m_boundary_mesh->AddNode(m_boundary.back());
    }
    refs.push_back(&m_variables);
    m_krm.SetVariables(refs);
    for (auto& c : m_constraints)
        c.SetVariables(refs);
    m_mean_axes = model.Gamma.transpose();
    for (int i = 0; i < 6; ++i) {
        double scale = m_mean_axes.row(i).norm();
        if (scale == 0)
            throw std::invalid_argument("FFRF mean-axis row " + std::to_string(i) + " has zero norm");
        m_mean_axes.row(i) /= scale;  // Scaling changes multiplier units, but not the mean axes.
    }
    if (m_mean_axes.fullPivLu().rank() != 6)
        throw std::invalid_argument("FFRF mean-axis matrix has rank below six");
    m_scaled_mean_axes = m_mean_axes * m_inverse_elastic_scale.asDiagonal();
    for (int i = 0; i < 6; ++i)
        m_scaled_mean_axes.row(i).normalize();
    m_state_key.resize(m_pose.size() + m_num_coords_vel + 3 + m_boundary.size() * (rotations ? 7 : 3));
    m_cached_key.resize(m_state_key.size());
    // Retain the structural zeros inside these small blocks. Their values can cross zero during motion;
    // changing the sparse pattern at that point would waste work and defeat downstream reuse.
    std::vector<Eigen::Triplet<double>> entries, deformation_entries;
    auto block = [&](int row, int col, int size) {
        for (int j = 0; j < size; ++j)
            for (int i = 0; i < size; ++i)
                entries.emplace_back(row + i, col + j, 1.0);
    };
    block(0, m_num_coords_boundary, 3);
    for (int i = 0; i < 3; ++i)
        entries.emplace_back(3 + i, m_num_coords_boundary + 3 + i, 1.0);
    for (int i = 0; i < m_num_coords_modal; ++i)
        entries.emplace_back(6 + m_num_coords_boundary + i, m_num_coords_boundary + 6 + i, 1.0);
    for (int i = 0; i < int(m_boundary.size()); ++i) {
        int row = m_num_coords_per_node * i;
        block(6 + row, row, 3);
        block(6 + row, m_num_coords_boundary, 3);
        block(6 + row, m_num_coords_boundary + 3, 3);
        if (rotations) {
            block(6 + row + 3, row + 3, 3);
            block(6 + row + 3, m_num_coords_boundary + 3, 3);
        }
    }
    for (const auto& entry : entries)
        if (entry.row() >= 6)
            deformation_entries.emplace_back(entry.row() - 6, entry.col(), 1.0);
    m_sparse_B.resize(6 + m_num_coords_elastic, m_num_coords_vel);
    m_sparse_B.setFromTriplets(entries.begin(), entries.end());
    m_sparse_Bq.resize(m_num_coords_elastic, m_num_coords_vel);
    m_sparse_Bq.setFromTriplets(deformation_entries.begin(), deformation_entries.end());
}

void ChFfrfBody::SetToleranceScales() {
    m_mass = m_model.M0.topLeftCorner<3, 3>().trace() / 3;
    if (!(m_mass > 0) || !std::isfinite(m_mass))
        throw std::invalid_argument("FFRF reference mass is nonpositive or nonfinite");
    // The Schur complement of the translational block gives the inertia about the mass center.
    const double trace = m_model.M0.block<3, 3>(3, 3).trace() - m_model.M0.block<3, 3>(0, 3).squaredNorm() / m_mass;
    m_length = std::sqrt(trace / m_mass);
    if (!(m_length > 0) || !std::isfinite(m_length))
        throw std::invalid_argument("FFRF reference radius of gyration is nonpositive or nonfinite");
    m_inverse_elastic_scale = Vec::Ones(m_num_coords_elastic);
    if (m_num_coords_per_node == 6)
        for (int offset = 0; offset < m_num_coords_boundary; offset += m_num_coords_per_node)
            m_inverse_elastic_scale.segment<3>(offset + 3).setConstant(1 / m_length);
    m_inverse_elastic_scale.tail(m_num_coords_modal).setConstant(std::sqrt(m_mass));
}

ChFfrfBody* ChFfrfBody::Clone() const {
    // Copying solver references would leave KRM/constraints pointing into the original body.
    throw std::logic_error("FFRF cloning would retain solver references to the original body; create a new body from the reduced model");
}

std::shared_ptr<ChContactSurfaceNodeCloud> ChFfrfBody::AddContactNodeCloud(std::shared_ptr<ChContactMaterial> material,
                                                                       double radius,
                                                                       const std::vector<unsigned int>& node_indices) {
    if (!material)
        throw std::invalid_argument("FFRF contact node cloud needs a contact material");
    if (!(radius > 0) || !std::isfinite(radius))
        throw std::invalid_argument("FFRF contact node radius must be positive and finite");
    std::vector<unsigned int> indices = node_indices;
    if (indices.empty())
        for (unsigned int i = 0; i < m_boundary.size(); ++i)
            indices.push_back(i);
    std::unordered_set<unsigned int> unique;
    for (unsigned int i : indices)
        if (i >= m_boundary.size() || !unique.insert(i).second)
            throw std::invalid_argument("FFRF contact node index " + std::to_string(i) + " is out of range or repeated");
    auto cloud = chrono_types::make_shared<ChContactSurfaceNodeCloud>(material);
    m_boundary_mesh->AddContactSurface(cloud);
    for (unsigned int i : indices) {
        if (m_num_coords_per_node == 3)
            cloud->AddNode(m_nodes[i], radius);
        else
            cloud->AddNode(m_rot_nodes[i], radius);
    }
    return cloud;
}

void ChFfrfBody::SetSystem(ChSystem* new_system) {
    ChPhysicsItem::SetSystem(new_system);
    // Contact surfaces of the private mesh report the mesh as their physics item; collision systems read its system.
    m_boundary_mesh->SetSystem(new_system);
}

void ChFfrfBody::InitializeChildren(InitPhase phase) {
    m_boundary_mesh->InitializePhase(phase);
}

void ChFfrfBody::ResetInitialization() {
    ChPhysicsItem::ResetInitialization();
    m_boundary_mesh->ResetInitialization();
}

void ChFfrfBody::Update(double time, UpdateFlags update_flags) {
    m_boundary_mesh->Update(time, update_flags);
    ChPhysicsItem::Update(time, update_flags);
}

void ChFfrfBody::AddCollisionModelsToSystem(ChCollisionSystem* coll_sys) const {
    m_boundary_mesh->AddCollisionModelsToSystem(coll_sys);
}

void ChFfrfBody::RemoveCollisionModelsFromSystem(ChCollisionSystem* coll_sys) const {
    m_boundary_mesh->RemoveCollisionModelsFromSystem(coll_sys);
}

void ChFfrfBody::SyncCollisionModels() {
    m_boundary_mesh->SyncCollisionModels();
}

void ChFfrfBody::SetState(const ChFrame<>& frame, const Vec& eta, const Vec& velocity, const Vec& acceleration) {
    if (!frame.GetPos().eigen().allFinite())
        throw std::invalid_argument("FFRF frame position contains nonfinite components");
    if (!frame.GetRot().eigen().allFinite() || std::abs(frame.GetRot().Length() - 1) > 1e-10)
        throw std::invalid_argument("FFRF frame quaternion is nonfinite or nonunit");
    if (eta.size() != m_num_coords_modal || !eta.allFinite())
        throw std::invalid_argument("FFRF eta has an incorrect size or nonfinite components");
    if (velocity.size() != 6 + m_num_coords_modal || !velocity.allFinite())
        throw std::invalid_argument("FFRF velocity has an incorrect size or nonfinite components");
    if (acceleration.size() != 6 + m_num_coords_modal || !acceleration.allFinite())
        throw std::invalid_argument("FFRF acceleration has an incorrect size or nonfinite components");
    m_pose.head<3>() = frame.GetPos().eigen();
    m_pose.segment<4>(3) = frame.GetRot().eigen();
    m_pose.tail(m_num_coords_modal) = eta;
    m_speed = velocity;
    m_acceleration = acceleration;
}

ChFrame<> ChFfrfBody::GetFrame() const {
    return ChFrame<>(ChVector3d(m_pose.head<3>()), ChQuaternion<>(m_pose.segment<4>(3)));
}

// Per-node checks, O(boundary nodes) with no allocation; Setup runs them every step.
void ChFfrfBody::ValidateBoundaryNodes() const {
    if (!GetSystem())
        throw std::logic_error("FFRF body is not in a live system");
    for (int i = 0; i < int(m_boundary.size()); ++i) {
        bool active = !m_boundary[i]->IsFixed() && (m_num_coords_per_node == 3 ? m_nodes[i]->Variables().IsActive() : m_rot_nodes[i]->Variables().IsActive());
        bool massless = m_num_coords_per_node == 3 ? m_nodes[i]->GetMass() == 0 : m_rot_nodes[i]->GetMass() == 0 && m_rot_nodes[i]->GetInertia().isZero(0);
        if (!active || !massless)
            throw std::invalid_argument("FFRF boundary node " + std::to_string(i) + " is inactive or has nodal mass/inertia");
    }
}

// Full check: per-node conditions plus a scan of every node and element of every mesh listed in the system's assemblies
// (nested assemblies included): none may hold or use one of this body's boundary nodes, which live only in its private
// mesh. Its cost grows with the whole system, so Setup reruns it only when the mesh structure changes.
void ChFfrfBody::ValidateBoundary() const {
    ValidateBoundaryNodes();
    std::unordered_map<fea::ChNodeFEAbase*, int> indices;
    for (int i = 0; i < int(m_boundary.size()); ++i)
        indices[m_boundary[i].get()] = i;
    std::function<void(const ChAssembly&)> inspect = [&](const ChAssembly& assembly) {
        for (const auto& mesh : assembly.GetMeshes()) {
            for (const auto& node : mesh->GetNodes()) {
                auto found = indices.find(node.get());
                if (found != indices.end())
                    throw std::invalid_argument("FFRF boundary node " + std::to_string(found->second) + " was added to a mesh of the system; it belongs to the body only");
            }
            int element_index = 0;
            for (const auto& element : mesh->GetElements()) {
                for (unsigned int k = 0; k < element->GetNumNodes(); ++k) {
                    auto found = indices.find(element->GetNode(k).get());
                    if (found != indices.end())
                        throw std::invalid_argument("FFRF boundary node " + std::to_string(found->second) + " is used by live element " + std::to_string(element_index) + "");
                }
                ++element_index;
            }
        }
        for (const auto& item : assembly.GetOtherPhysicsItems())
            if (auto nested = std::dynamic_pointer_cast<ChAssembly>(item))
                inspect(*nested);
    };
    inspect(GetSystem()->GetAssembly());
}

void ChFfrfBody::CollectMeshStructure(std::vector<std::array<std::uintptr_t, 3>>& structure) const {
    structure.clear();
    std::function<void(const ChAssembly&)> collect = [&](const ChAssembly& assembly) {
        for (const auto& mesh : assembly.GetMeshes())
            structure.push_back({reinterpret_cast<std::uintptr_t>(mesh.get()), mesh->GetNumNodes(), mesh->GetNumElements()});
        for (const auto& item : assembly.GetOtherPhysicsItems())
            if (auto nested = dynamic_cast<const ChAssembly*>(item.get()))
                collect(*nested);
    };
    collect(GetSystem()->GetAssembly());
}

void ChFfrfBody::SetupInitial() {
    m_structure_validated = false;
}

// Setup runs at the start of every step. A system-wide boundary scan there costs O(all nodes and elements) per step
// (up to 23 percent of a reduced truck run when it ran every step), so the scan repeats only after a reported change:
// the system flags items added or removed since the last step (StateModified, which also covers a mesh cleared and
// refilled to the same size), and mesh counts and identities are compared. Changes made directly to element
// connectivity notify nothing and are not detected.
void ChFfrfBody::Setup() {
    ChPhysicsItem::Setup();
    // The body's state block starts with the boundary nodes; the private mesh assigns their offsets from the body's.
    m_boundary_mesh->SetOffset_x(offset_x);
    m_boundary_mesh->SetOffset_w(offset_w);
    m_boundary_mesh->SetOffset_L(offset_L);
    m_boundary_mesh->Setup();
    ValidateBoundaryNodes();
    CollectMeshStructure(m_structure_scratch);
    if (!m_structure_validated || GetSystem()->StateModified() || m_structure_scratch != m_validated_structure) {
        m_structure_validated = false;
        ValidateBoundary();
        m_validated_structure.swap(m_structure_scratch);
        m_structure_validated = true;
    }
}

void ChFfrfBody::ForceToRest() {
    m_boundary_mesh->ForceToRest();
    m_speed.setZero();
    m_acceleration.setZero();
}

void ChFfrfBody::ArchiveOut(ChArchiveOut&) {
    throw std::logic_error("FFRF serialization would omit reduced data and boundary references");
}

void ChFfrfBody::ArchiveIn(ChArchiveIn&) {
    throw std::logic_error("FFRF deserialization cannot restore reduced data and boundary references");
}

void ChFfrfBody::Initialize(const ChFrame<>& frame,
                            const ChVector3d& linear_velocity,
                            const ChVector3d& angular_velocity,
                            const Vec& elastic_coordinates,
                            const Vec& elastic_velocity) {
    auto sys = GetSystem();
    if (!sys)
        throw std::logic_error("FFRF initialization found no system");
    ValidateBoundary();
    // Let pending items record their reference configuration before prescribing the reduced body's initial state.
    sys->Setup();
    Mat gb = m_mean_axes.leftCols(m_num_coords_boundary);
    Mat weighted = m_model.Mbar.topLeftCorner(m_num_coords_boundary, m_num_coords_boundary).llt().solve(gb.transpose());
    auto complete = [&](const Vec& value, double roundoff) -> Vec {
        Vec q = Vec::Zero(m_num_coords_elastic);
        if (value.size() == m_num_coords_elastic) {
            q = value;
        } else if (value.size() == m_num_coords_modal) {
            q.tail(m_num_coords_modal) = value;
            q.head(m_num_coords_boundary) = weighted * (gb * weighted).ldlt().solve(-m_mean_axes.rightCols(m_num_coords_modal) * value);
        } else if (value.size() != 0) {
            throw std::invalid_argument("FFRF elastic vector has an unsupported size; expected empty, the modal tail, or the complete vector");
        }
        if (!q.allFinite())
            throw std::invalid_argument("FFRF elastic vector is nonfinite");
        const Vec scaled = q.cwiseQuotient(m_inverse_elastic_scale);
        const double error = (m_scaled_mean_axes * scaled).lpNorm<Eigen::Infinity>();
        const double limit = std::max(roundoff, 1e-11 * scaled.norm());
        if (!(error <= limit))
            throw std::invalid_argument("FFRF elastic vector violates the mean axes" + MeasuredLimit(error, limit));
        return q;
    };
    Vec q = complete(elastic_coordinates, std::numeric_limits<double>::epsilon() * m_length);
    // Zero elastic rates give exactly zero residual, so the relative rate check needs no roundoff floor.
    Vec qd = complete(elastic_velocity, 0);
    Vec own_velocity(6 + m_num_coords_modal);
    own_velocity << linear_velocity.eigen(), angular_velocity.eigen(), qd.tail(m_num_coords_modal);
    SetState(frame, q.tail(m_num_coords_modal), own_velocity, Vec::Zero(6 + m_num_coords_modal));
    Mat rotation = frame.GetRotMat();
    for (int i = 0; i < int(m_boundary.size()); ++i) {
        int row = m_num_coords_per_node * i;
        V3 a = m_model.boundary_reference.row(i).transpose() + q.segment<3>(row);
        ChVector3d pos = frame.GetPos() + ChVector3d(rotation * a);
        ChVector3d vel = linear_velocity + ChVector3d(rotation * (angular_velocity.eigen().cross(a) + qd.segment<3>(row)));
        if (m_num_coords_per_node == 3) {
            m_nodes[i]->SetPos(pos);
            m_nodes[i]->SetPosDt(vel);
            m_nodes[i]->SetPosDt2(VNULL);
        } else {
            auto& node = m_rot_nodes[i];
            V3 theta = q.segment<3>(row + 3);
            if (theta.norm() >= CH_PI - 1e-6)
                throw std::invalid_argument("FFRF boundary node " + std::to_string(i) + " initial rotation reaches the principal chart cut");
            ChQuaternion<> elastic;
            elastic.SetFromRotVec(theta);
            node->SetPos(pos);
            node->SetRot(frame.GetRot() * elastic * m_model.boundary_rotations[i]);
            node->SetPosDt(vel);
            M3 relative = rotation.transpose() * node->GetRotMat();
            node->SetAngVelLocal(relative.transpose() * (angular_velocity.eigen() + InverseLeft(theta).inverse() * qd.segment<3>(row + 3)));
            node->SetPosDt2(VNULL);
            node->SetAngAccLocal(VNULL);  // after the angular velocity, which enters the quaternion acceleration
        }
    }
    // No acceleration or reaction data survive a placement: until the caller assembles, the body holds zero
    // accelerations (frame, modes and boundary nodes alike) and zero mean-axis reactions, never stale ones.
    m_reactions.setZero();
}

// Counts come from the fixed node set, so they are right before the private mesh's first Setup.
unsigned int ChFfrfBody::GetNumCoordsPosLevel() {
    return m_num_coords_pos_boundary + 7 + m_num_coords_modal;
}
unsigned int ChFfrfBody::GetNumCoordsVelLevel() {
    return m_num_coords_vel;
}
unsigned int ChFfrfBody::GetNumConstraintsBilateral() {
    return 6;
}

Vec ChFfrfBody::GetLocalSpeed() const {
    Vec s(m_num_coords_vel);
    for (int i = 0; i < int(m_boundary.size()); ++i) {
        s.segment<3>(m_num_coords_per_node * i) = m_num_coords_per_node == 3 ? m_nodes[i]->GetPosDt().eigen() : m_rot_nodes[i]->GetPosDt().eigen();
        if (m_num_coords_per_node == 6)
            s.segment<3>(6 * i + 3) = m_rot_nodes[i]->GetAngVelLocal().eigen();
    }
    s.tail(6 + m_num_coords_modal) = m_speed;
    return s;
}
void ChFfrfBody::ResetEvaluationStatistics(bool time_evaluation) const {
    m_statistics = {};
    m_time_evaluation = time_evaluation;
}
const ChFfrfBody::Evaluation& ChFfrfBody::Evaluate(bool with_stiffness) const {
    using Clock = std::chrono::steady_clock;
    auto tick = m_time_evaluation ? Clock::now() : Clock::time_point{};
    auto elapsed = [&]() {
        if (!m_time_evaluation)
            return 0.0;
        auto now = Clock::now();
        double seconds = std::chrono::duration<double>(now - tick).count();
        tick = now;
        return seconds;
    };
    ++m_statistics.requests;
    auto& e = m_evaluation;
    // Mesh nodes scatter before this item, but users may also edit a boundary node directly. An exact
    // snapshot catches both paths, including trial states restored at the same time by HHT/assembly.
    int cursor = int(m_pose.size());
    m_state_key.head(cursor) = m_pose;
    m_state_key.segment(cursor, m_num_coords_vel) = GetLocalSpeed();
    cursor += m_num_coords_vel;
    m_state_key.segment<3>(cursor) = GetSystem() ? GetSystem()->GetGravitationalAcceleration().eigen() : V3::Zero().eval();
    cursor += 3;
    for (int i = 0; i < int(m_boundary.size()); ++i) {
        m_state_key.segment<3>(cursor) = m_num_coords_per_node == 3 ? m_nodes[i]->GetPos().eigen() : m_rot_nodes[i]->GetPos().eigen();
        cursor += 3;
        if (m_num_coords_per_node == 6) {
            m_state_key.segment<4>(cursor) = m_rot_nodes[i]->GetRot().eigen();
            cursor += 4;
        }
    }
    m_statistics.lookup += elapsed();
    if (!m_cache_valid || !(m_state_key.array() == m_cached_key.array()).all()) {
        ++m_statistics.evaluations;
        m_cache_valid = m_tangent_valid = m_damping_valid = false;
        e.stiffness.resize(0, 0);
        Eigen::Quaterniond quat(m_pose[3], m_pose[4], m_pose[5], m_pose[6]);
        e.R = quat.normalized().toRotationMatrix();
        const M3 rt = e.R.transpose();
        const auto s = m_state_key.segment(m_pose.size(), m_num_coords_vel);
        e.q = Vec::Zero(m_num_coords_elastic);
        e.q.tail(m_num_coords_modal) = m_pose.tail(m_num_coords_modal);
        e.B = Mat::Zero(6 + m_num_coords_elastic, m_num_coords_vel);
        e.B.block<3, 3>(0, m_num_coords_boundary) = rt;
        e.B.block<3, 3>(3, (m_num_coords_boundary + 3)).setIdentity();
        e.B.block((m_num_coords_boundary + 6), (m_num_coords_boundary + 6), m_num_coords_modal, m_num_coords_modal).setIdentity();
        e.conv = Vec::Zero(6 + m_num_coords_elastic);
        V3 omega = m_speed.segment<3>(3), v = rt * m_speed.head<3>();
        e.conv.head<3>() = -omega.cross(v);
        for (int i = 0; i < int(m_boundary.size()); ++i) {
            int row = m_num_coords_per_node * i;
            V3 position = m_num_coords_per_node == 3 ? m_nodes[i]->GetPos().eigen() : m_rot_nodes[i]->GetPos().eigen();
            V3 velocity = m_num_coords_per_node == 3 ? m_nodes[i]->GetPosDt().eigen() : m_rot_nodes[i]->GetPosDt().eigen();
            V3 a = rt * (position - m_pose.head<3>());
            e.q.segment<3>(row) = a - m_model.boundary_reference.row(i).transpose();
            e.B.block<3, 3>(6 + row, row) = rt;
            e.B.block<3, 3>(6 + row, m_num_coords_boundary) = -rt;
            e.B.block<3, 3>(6 + row, (m_num_coords_boundary + 3)) = Skew(a);
            V3 rel = rt * (velocity - m_speed.head<3>());
            V3 qdot = rel - omega.cross(a);
            e.conv.segment<3>(6 + row) = -omega.cross(rel) + qdot.cross(omega);
            if (m_num_coords_per_node == 6) {
                M3 relative = rt * m_rot_nodes[i]->GetRotMat();
                V3 theta = RotationVector(relative * ChMatrix33<>(m_model.boundary_rotations[i]).transpose(), i);
                M3 l = InverseLeft(theta);
                V3 u = relative * m_rot_nodes[i]->GetAngVelLocal().eigen(), h = u - omega;
                e.q.segment<3>(row + 3) = theta;
                e.B.block<3, 3>(6 + row + 3, row + 3) = l * relative;
                e.B.block<3, 3>(6 + row + 3, m_num_coords_boundary + 3) = -l;
                // With local angular velocities held constant, relative_dot*w_B = -omega x u.
                e.conv.segment<3>(6 + row + 3) = InverseLeftDerivative(theta, l * h) * h - l * omega.cross(u);
            }
        }
        e.z = e.B * s;
        e.qd = e.z.tail(m_num_coords_elastic);
        m_statistics.mapping += elapsed();

        // Constant invariant evaluation in the original CB coordinates.
        Mat A = Mat::Zero(3 * m_num_coords_elastic, 3), Adot = A;
        for (int k = 0; k < m_num_coords_elastic; ++k) {
            A.block<3, 3>(3 * k, 0) = e.q[k] * M3::Identity();
            Adot.block<3, 3>(3 * k, 0) = e.qd[k] * M3::Identity();
        }
        Mat P = m_model.C;
        Mat HA = m_model.H * A;
        P.block(0, 3, 3 * m_num_coords_elastic, 3) += HA;
        Mat c = A.transpose() * m_model.C;
        e.Mz = m_model.M0;
        e.Mz.block(3, 0, 3, 6 + m_num_coords_elastic) += c;
        e.Mz.block(0, 3, 6 + m_num_coords_elastic, 3) += c.transpose();
        e.Mz.block<3, 3>(3, 3) += A.transpose() * HA;
        Mat pdot = Adot.transpose() * P;
        Vec mom = e.Mz * e.z;
        Vec Q = -pdot.transpose() * omega;
        Q.head<3>() -= omega.cross(V3(mom.head<3>()));
        Q.segment<3>(3) -= pdot * e.z + omega.cross(V3(mom.segment<3>(3))) + v.cross(V3(mom.head<3>()));
        for (int k = 0; k < m_num_coords_elastic; ++k)
            Q[6 + k] += omega.dot(P.block(3 * k, 0, 3, 6 + m_num_coords_elastic) * e.z);
        const Vec elastic = m_model.Kbar * e.q;
        Q.tail(m_num_coords_elastic) -= elastic;
        if (m_model.Rbar.size())
            Q.tail(m_num_coords_elastic) -= m_model.Rbar * e.qd;
        if (GetSystem()) {
            V3 gravity = rt * GetSystem()->GetGravitationalAcceleration().eigen();
            const double mass = m_model.M0.topLeftCorner<3, 3>().trace() / 3;
            V3 first_moment(m_model.M0(5, 1), m_model.M0(3, 2), m_model.M0(4, 0));
            first_moment += m_model.M0.block(0, 6, 3, m_num_coords_elastic) * e.q;
            Q.head<3>() += mass * gravity;
            Q.segment<3>(3) += first_moment.cross(gravity);
            Q.tail(m_num_coords_elastic) += m_model.M0.block(0, 6, 3, m_num_coords_elastic).transpose() * gravity;
        }
        m_statistics.invariants += elapsed();
        // B has a fixed number of entries per column. Preserve quadratic online cost when coupling many boundary nodes.
        for (int col = 0; col < m_sparse_B.outerSize(); ++col)
            for (Eigen::SparseMatrix<double>::InnerIterator entry(m_sparse_B, col); entry; ++entry)
                entry.valueRef() = e.B(entry.row(), col);
        for (int col = 0; col < m_sparse_Bq.outerSize(); ++col)
            for (Eigen::SparseMatrix<double>::InnerIterator entry(m_sparse_Bq, col); entry; ++entry)
                entry.valueRef() = e.B(6 + entry.row(), col);
        Mat mass_b = e.Mz * m_sparse_B;
        e.mass = m_sparse_B.transpose() * mass_b;
        e.force = e.B.transpose() * (Q - e.Mz * e.conv);
        e.constraint = m_mean_axes * e.q;
        e.jac = m_mean_axes * e.B.bottomRows(m_num_coords_elastic);
        e.constraint_rate = e.jac * s;
        m_statistics.projection += elapsed();
        m_cached_key = m_state_key;
        m_cache_valid = true;
    }
    if (with_stiffness && !m_tangent_valid) {
        ++m_statistics.tangents;
        const M3 rt = e.R.transpose();
        const Vec elastic = m_model.Kbar * e.q;
        Mat stiffness_b = m_model.Kbar * m_sparse_Bq;
        e.stiffness = m_sparse_Bq.transpose() * stiffness_b;
        // Exact derivative of B_q^T Kq in local rotational increments.
        // Inertial-force and constraint-reaction derivatives are omitted in
        // this modified Newton matrix; the residual is always complete.
        // The gravity rotation derivative is likewise omitted from the iteration matrix.
        for (int i = 0; i < int(m_boundary.size()); ++i) {
            int row = m_num_coords_per_node * i;
            V3 a = m_model.boundary_reference.row(i).transpose() + e.q.segment<3>(row);
            M3 sf = Skew(elastic.segment<3>(row));
            e.stiffness.block<3, 3>(row, (m_num_coords_boundary + 3)) -= e.R * sf;
            e.stiffness.block<3, 3>(m_num_coords_boundary, (m_num_coords_boundary + 3)) += e.R * sf;
            e.stiffness.block<3, 3>((m_num_coords_boundary + 3), row) += sf * rt;
            e.stiffness.block<3, 3>((m_num_coords_boundary + 3), m_num_coords_boundary) -= sf * rt;
            e.stiffness.block<3, 3>((m_num_coords_boundary + 3), (m_num_coords_boundary + 3)) += sf * Skew(a);
            if (m_num_coords_per_node == 6) {
                M3 relative = rt * m_rot_nodes[i]->GetRotMat();
                V3 theta = e.q.segment<3>(row + 3), f = elastic.segment<3>(row + 3);
                M3 l = InverseLeft(theta);
                V3 moment = l.transpose() * f;
                // Differentiate both L and the node-to-frame basis. Columns are right quaternion increments,
                // exactly the coordinates Chrono uses for both node and frame angular variables.
                for (int side = 0; side < 2; ++side)
                    for (int axis = 0; axis < 3; ++axis) {
                        V3 unit = V3::Unit(axis);
                        V3 direction = side == 0 ? (-unit).eval() : (relative * unit).eval();
                        M3 dr = side == 0 ? (-Skew(unit) * relative).eval() : (relative * Skew(unit)).eval();
                        V3 dm = InverseLeftDerivative(theta, l * direction).transpose() * f;
                        int col = (side == 0 ? m_num_coords_boundary + 3 : row + 3) + axis;
                        e.stiffness.block<3, 1>(row + 3, col) += dr.transpose() * moment + relative.transpose() * dm;
                        e.stiffness.block<3, 1>(m_num_coords_boundary + 3, col) -= dm;
                    }
            }
        }
        m_tangent_valid = true;
        m_statistics.tangent += elapsed();
    }
    return e;
}

void ChFfrfBody::IntStateGather(unsigned int ox, ChState& x, unsigned int ov, ChStateDelta& v, double& t) {
    m_boundary_mesh->IntStateGather(ox, x, ov, v, t);
    x.segment(ox + m_num_coords_pos_boundary, 7 + m_num_coords_modal) = m_pose;
    v.segment(ov + m_num_coords_boundary, 6 + m_num_coords_modal) = m_speed;
    t = GetChTime();
}
void ChFfrfBody::IntStateScatter(unsigned int ox, const ChState& x, unsigned int ov, const ChStateDelta& v, double t, UpdateFlags flags) {
    m_boundary_mesh->IntStateScatter(ox, x, ov, v, t, flags);  // also updates the mesh
    m_pose = x.segment(ox + m_num_coords_pos_boundary, 7 + m_num_coords_modal);
    m_speed = v.segment(ov + m_num_coords_boundary, 6 + m_num_coords_modal);
    ChPhysicsItem::Update(t, flags);
}
void ChFfrfBody::IntStateGatherAcceleration(unsigned int off, ChStateDelta& a) {
    m_boundary_mesh->IntStateGatherAcceleration(off, a);
    a.segment(off + m_num_coords_boundary, 6 + m_num_coords_modal) = m_acceleration;
}
void ChFfrfBody::IntStateScatterAcceleration(unsigned int off, const ChStateDelta& a) {
    m_boundary_mesh->IntStateScatterAcceleration(off, a);
    m_acceleration = a.segment(off + m_num_coords_boundary, 6 + m_num_coords_modal);
}
void ChFfrfBody::IntStateGatherReactions(unsigned int off, ChVectorDynamic<>& l) {
    l.segment(off, 6) = m_reactions;
}
void ChFfrfBody::IntStateScatterReactions(unsigned int off, const ChVectorDynamic<>& l) {
    m_reactions = l.segment(off, 6);
}
void ChFfrfBody::IntStateIncrement(unsigned int ox, ChState& xn, const ChState& x, unsigned int ov, const ChStateDelta& dv) {
    m_boundary_mesh->IntStateIncrement(ox, xn, x, ov, dv);
    ox += m_num_coords_pos_boundary;
    ov += m_num_coords_boundary;
    xn.segment<3>(ox) = x.segment<3>(ox) + dv.segment<3>(ov);
    ChQuaternion<> old(x.segment(ox + 3, 4)), dq;
    dq.SetFromRotVec(dv.segment(ov + 3, 3));
    xn.segment<4>(ox + 3) = (old * dq).eigen();
    xn.segment(ox + 7, m_num_coords_modal) = x.segment(ox + 7, m_num_coords_modal) + dv.segment(ov + 6, m_num_coords_modal);
}
void ChFfrfBody::IntStateGetIncrement(unsigned int ox, const ChState& xn, const ChState& x, unsigned int ov, ChStateDelta& dv) {
    m_boundary_mesh->IntStateGetIncrement(ox, xn, x, ov, dv);
    ox += m_num_coords_pos_boundary;
    ov += m_num_coords_boundary;
    dv.segment<3>(ov) = xn.segment<3>(ox) - x.segment<3>(ox);
    ChQuaternion<> old(x.segment(ox + 3, 4)), now(xn.segment(ox + 3, 4));
    dv.segment<3>(ov + 3) = (old.GetConjugate() * now).GetRotVec().eigen();
    dv.segment(ov + 6, m_num_coords_modal) = xn.segment(ox + 7, m_num_coords_modal) - x.segment(ox + 7, m_num_coords_modal);
}
// The body's velocity block is ordered as the local vectors of Evaluate: boundary nodes (every one unfixed, in the
// model's order, as Setup validates), frame translation, frame rotation, modal tail.
void ChFfrfBody::AddLocal(unsigned int off, ChVectorDynamic<>& global, const Vec& local, double factor) {
    global.segment(off, m_num_coords_vel) += factor * local;
}
Vec ChFfrfBody::GatherLocal(unsigned int off, const ChVectorDynamic<>& global) {
    return global.segment(off, m_num_coords_vel);
}
void ChFfrfBody::IntLoadResidual_F(unsigned int off, ChVectorDynamic<>& r, double c) {
    m_boundary_mesh->IntLoadResidual_F(off, r, c);  // forces applied directly to the boundary nodes
    AddLocal(off, r, Evaluate().force, c);
}
void ChFfrfBody::IntLoadResidual_F_applied(unsigned int off, ChVectorDynamic<>& r, double c) {
    m_boundary_mesh->IntLoadResidual_F_applied(off, r, c);
}
void ChFfrfBody::IntLoadResidual_Mv(unsigned int off, ChVectorDynamic<>& r, const ChVectorDynamic<>& v, double c) {
    m_boundary_mesh->IntLoadResidual_Mv(off, r, v, c);  // zero nodal mass: adds nothing
    AddLocal(off, r, Evaluate().mass * GatherLocal(off, v), c);
}
void ChFfrfBody::IntLoadLumpedMass_Md(unsigned int, ChVectorDynamic<>&, double&, double) {
    throw std::logic_error("FFRF bodies have a coupled, nondiagonal mass; explicit integrators are not supported");
}
void ChFfrfBody::InjectVariables(ChSystemDescriptor& d) {
    m_boundary_mesh->InjectVariables(d);
    d.InsertVariables(&m_variables);
}
void ChFfrfBody::InjectConstraints(ChSystemDescriptor& d) {
    for (auto& c : m_constraints)
        d.InsertConstraint(&c);
}
void ChFfrfBody::InjectKRMMatrices(ChSystemDescriptor& d) {
    d.InsertKRMBlock(&m_krm);
}
void ChFfrfBody::LoadConstraintJacobians() {
    const auto& j = Evaluate().jac;
    for (int row = 0; row < 6; ++row) {
        for (int i = 0; i < int(m_boundary.size()); ++i)
            m_constraints[row].Get_Cq_N(i) = j.block(row, m_num_coords_per_node * i, 1, m_num_coords_per_node);
        m_constraints[row].Get_Cq_N(m_boundary.size()) = j.block(row, m_num_coords_boundary, 1, 6 + m_num_coords_modal);
    }
}
void ChFfrfBody::LoadKRMMatrices(double k, double r, double m) {
    const auto& e = Evaluate(k != 0);
    m_krm.GetMatrix() = m * e.mass;
    if (k != 0)
        m_krm.GetMatrix() += k * e.stiffness;
    if (r != 0 && m_model.Rbar.size()) {
        if (!m_damping_valid) {
            m_damping_B = m_model.Rbar * m_sparse_Bq;
            m_damping_valid = true;
        }
        // Keep the original accumulation order into KRM. Materializing Bq^T Rbar Bq first changes
        // roundoff, which single-precision collision depths can amplify in a contact trajectory.
        m_krm.GetMatrix() += r * (m_sparse_Bq.transpose() * m_damping_B);
    }
}
void ChFfrfBody::IntLoadResidual_CqL(unsigned int ol, ChVectorDynamic<>& r, const ChVectorDynamic<>& l, double c) {
    LoadConstraintJacobians();
    for (int i = 0; i < 6; ++i)
        m_constraints[i].AddJacobianTransposedTimesScalarInto(r, c * l[ol + i]);
}
void ChFfrfBody::IntLoadConstraint_C(unsigned int off, ChVectorDynamic<>& cvec, double c, double cv, bool clamp, double limit) {
    const auto& residual = Evaluate().constraint;
    for (int i = 0; i < 6; ++i)  // clamp the stabilization term as Chrono's links do
        cvec[off + i] += clamp ? std::clamp(c * residual[i], -limit, limit) : c * residual[i];
}
void ChFfrfBody::IntLoadConstraint_Ct(unsigned int, ChVectorDynamic<>&, double, double) {}  // autonomous mean axes
void ChFfrfBody::IntToDescriptor(unsigned int ov, const ChStateDelta& v, const ChVectorDynamic<>& r, unsigned int ol, const ChVectorDynamic<>& l, const ChVectorDynamic<>& qc) {
    m_boundary_mesh->IntToDescriptor(ov, v, r, ol, l, qc);
    m_variables.State() = v.segment(ov + m_num_coords_boundary, 6 + m_num_coords_modal);
    m_variables.Force() = r.segment(ov + m_num_coords_boundary, 6 + m_num_coords_modal);
    for (int i = 0; i < 6; ++i) {
        m_constraints[i].SetLagrangeMultiplier(l[ol + i]);
        m_constraints[i].SetRightHandSide(qc[ol + i]);
    }
}
void ChFfrfBody::IntFromDescriptor(unsigned int ov, ChStateDelta& v, unsigned int ol, ChVectorDynamic<>& l) {
    m_boundary_mesh->IntFromDescriptor(ov, v, ol, l);
    v.segment(ov + m_num_coords_boundary, 6 + m_num_coords_modal) = m_variables.State();
    for (int i = 0; i < 6; ++i)
        l[ol + i] = m_constraints[i].GetLagrangeMultiplier();
}

void ChFfrfBody::VariablesFbReset() {
    m_boundary_mesh->VariablesFbReset();
}
void ChFfrfBody::VariablesFbLoadForces(double factor) {
    m_boundary_mesh->VariablesFbLoadForces(factor);
}
void ChFfrfBody::VariablesQbLoadSpeed() {
    m_boundary_mesh->VariablesQbLoadSpeed();
}
void ChFfrfBody::VariablesFbIncrementMq() {
    m_boundary_mesh->VariablesFbIncrementMq();
}
void ChFfrfBody::VariablesQbSetSpeed(double step) {
    m_boundary_mesh->VariablesQbSetSpeed(step);
}
void ChFfrfBody::VariablesQbIncrementPosition(double step) {
    m_boundary_mesh->VariablesQbIncrementPosition(step);
}

}  // namespace fea
}  // namespace chrono
