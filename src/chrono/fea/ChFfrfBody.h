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

#ifndef CH_FFRF_BODY_H
#define CH_FFRF_BODY_H

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChContactMaterial.h"
#include "chrono/physics/ChPhysicsItem.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChConstraintNgeneric.h"
#include "chrono/solver/ChKRMBlock.h"

namespace chrono {
namespace fea {

/// @addtogroup fea_ffrf
/// @{

/// Floating-frame body with quadratic reference elastic energy and xyz or xyzrot boundary nodes.
/// Supports displacement elements and Euler beams with frozen frame-basis rotary inertia.
/// The body creates and owns its boundary nodes (zero mass and inertia) in a private element-free mesh, which it keeps
/// out of every assembly; get them with GetBoundaryNodesXYZ or GetBoundaryNodesXYZrot to attach links and loads, and
/// never add them to another mesh. Join bodies at their cuts with links (ChLinkMateFix for xyzrot nodes,
/// ChLinkNodeNode for xyz nodes). The boundary FE mass belongs exclusively to this item's coupled KRM block.
/// Use HHT and a direct solver; explicit integrators are not supported.
/// In the system state the body's block holds its boundary nodes, then the frame translation, the frame rotation and
/// the modal tail. Detach links and loads on boundary nodes before removing the body from its system; links between
/// bodies in different assemblies belong in their common parent assembly. Run-time visualization does not draw the
/// boundary nodes.
/// The frame translation velocity is absolute; its angular velocity uses the body basis.
/// Uniform gravity acts through the inertia invariants; constant damping acts on deformation rates only.
/// Rotational boundary deformations use the principal rotation-vector chart, away from its pi cut.
/// Boundary node-cloud SMC contact requires a mass-independent force law, e.g. ChContactForcePhysicalSMC.
/// Do not add nodal mass for contact. Internal-node contact and serialization are not supported.
/// All access must be serialized by the caller, including const evaluation and diagnostic access.
/// Units: those of the reduced model, converted nowhere (see ChFfrfReduction).
class ChApi ChFfrfBody : public ChPhysicsItem {
  public:
    /// Kinematic and dynamic quantities at one state, returned by Evaluate.
    /// Let nb be the retained boundary DOF count, nq the complete elastic count, nd = nq - nb, and nv = nb + 6 + nd.
    /// Solver order is boundary nodes, frame translation, frame rotation, modal tail.
    struct Evaluation {
        ChVectorDynamic<> q;                ///< nq elastic coordinates in ChFfrfReducedModel order
        ChVectorDynamic<> qd;               ///< nq elastic rates (time derivatives of q)
        ChVectorDynamic<> z;                ///< 6+nq: frame-basis translation and angular velocity, then qd
        ChVectorDynamic<> conv;             ///< 6+nq convective acceleration: zdot = B*solver_acceleration + conv
        ChVectorDynamic<> force;            ///< nv complete generalized residual forces in solver order
        ChVectorDynamic<> constraint;       ///< 6 mean-axis residuals, each Gamma^T row normalized to unit Euclidean norm
        ChVectorDynamic<> constraint_rate;  ///< 6 normalized mean-axis rates, jac times the solver speed
        ChMatrixDynamic<> R;                ///< 3x3 frame-to-absolute rotation
        ChMatrixDynamic<> B;                ///< (6+nq) x nv solver-speed-to-z map; boundary angular speeds use node axes
        ChMatrixDynamic<> Mz;               ///< (6+nq) square inertia in z coordinates at q
        ChMatrixDynamic<> mass;             ///< nv square coupled solver mass B^T Mz B
        ChMatrixDynamic<> jac;              ///< 6 x nv derivative of the normalized mean-axis residuals
        ChMatrixDynamic<> stiffness;        ///< nv square modified Newton elastic tangent; valid only with_stiffness=true
    };
    /// Optional diagnostic counts and timing (seconds) of Evaluate. Timing is disabled by default.
    struct EvaluationStatistics {
        uint64_t requests = 0;     ///< calls of Evaluate
        uint64_t evaluations = 0;  ///< calls that found a changed state and recomputed
        uint64_t tangents = 0;     ///< stiffness (tangent) computations
        double lookup = 0;         ///< time spent building and comparing the state key
        double mapping = 0;        ///< time spent on the kinematic map B and the convective terms
        double invariants = 0;     ///< time spent on the inertia invariants and generalized forces
        double projection = 0;     ///< time spent on the solver-order mass, forces and constraints
        double tangent = 0;        ///< time spent on the stiffness
    };
    /// Reset the statistics; time_evaluation enables timing until the next reset.
    void ResetEvaluationStatistics(bool time_evaluation = false) const;
    /// Statistics accumulated since the last reset.
    const EvaluationStatistics& GetEvaluationStatistics() const { return m_statistics; }

    /// Create a body from a reduced model (ChFfrfReductionResult::model) together with its boundary nodes, in the
    /// model's boundary order: xyz nodes, or xyzrot nodes if the model retains boundary rotations
    /// (ChFfrfReduction::BuildWithRotations). The nodes start at the reference positions and orientations for a frame
    /// at the origin. Add the body to the system, then call Initialize to place it.
    explicit ChFfrfBody(const ChFfrfReducedModel& model);
    ChFfrfBody(const ChFfrfBody&) = delete;
    ChFfrfBody& operator=(const ChFfrfBody&) = delete;
    /// Not supported: a copy would keep solver references to the original boundary nodes. Throws std::logic_error.
    ChFfrfBody* Clone() const override;

    /// Set this item's state. Caller must consistently initialize boundary positions, velocities and accelerations.
    /// velocity and acceleration order: frame translation (absolute), frame rotation (body), modes.
    void SetState(const ChFrame<>& frame, const ChVectorDynamic<>& eta, const ChVectorDynamic<>& velocity, const ChVectorDynamic<>& acceleration);
    /// Place this body and its boundary nodes (frame, elastic state, velocities) after adding the body to the system.
    /// Links defined from boundary node poses see the placed poses only after this call.
    /// Empty elastic vectors mean undeformed/rest. Vectors of modal-tail size specify eta; boundary displacements
    /// are then the minimum-Mbar_BB-norm solution of the mean axes. Complete CB vectors are also accepted if consistent.
    /// The prescribed pose and velocities are retained, not projected. This call solves nothing and does not check
    /// other items' constraints; it sets the accelerations of the body and of its boundary nodes and the body's
    /// reactions to zero. Once every body is placed and every link, load and contact surface is defined, call
    /// ChSystem::ComputeCollisions() and then ChSystem::DoAssembly(AssemblyAnalysis::Level::ACCELERATION), with a direct
    /// solver, to obtain consistent accelerations and reactions of the whole system at the placed state. An implicit
    /// integrator uses these accelerations in its first step: without the assembly, the first step starts from zero
    /// acceleration and its velocity misses about (1 - gamma) h a0 (HHT, Newmark; a0 the consistent initial
    /// acceleration, h the step).
    void Initialize(const ChFrame<>& frame,
                    const ChVector3d& linear_velocity = VNULL,
                    const ChVector3d& angular_velocity = VNULL,
                    const ChVectorDynamic<>& elastic_coordinates = ChVectorDynamic<>(),
                    const ChVectorDynamic<>& elastic_velocity = ChVectorDynamic<>());
    /// Current floating frame: origin and orientation (frame to absolute) of the mean-axis frame.
    ChFrame<> GetFrame() const;
    /// The reduced model this body was created with.
    const ChFfrfReducedModel& GetReducedModel() const { return m_model; }
    /// The xyz boundary nodes in the model's boundary order; empty if the model retains boundary rotations.
    const std::vector<std::shared_ptr<fea::ChNodeFEAxyz>>& GetBoundaryNodesXYZ() const { return m_nodes; }
    /// The xyzrot boundary nodes in the model's boundary order; empty if the model does not retain boundary rotations.
    const std::vector<std::shared_ptr<fea::ChNodeFEAxyzrot>>& GetBoundaryNodesXYZrot() const { return m_rot_nodes; }
    /// Number of modal-tail coordinates (fixed-interface modes, then gravity shapes), the size of eta in SetState.
    unsigned int GetNumModalCoordinates() const { return (unsigned int)m_num_coords_modal; }
    /// Add a node-cloud contact surface on boundary nodes (all of them if node_indices is empty), each node a sphere of
    /// the given radius. The surface lives on the body's private mesh. Collision models are bound when the system first
    /// initializes; for a surface added to a body already in an initialized system with a collision system, call
    /// ChCollisionSystem::BindItem with this body. A mass-independent force law is required (see the class notes).
    std::shared_ptr<ChContactSurfaceNodeCloud> AddContactNodeCloud(std::shared_ptr<ChContactMaterial> material,
                                                                   double radius,
                                                                   const std::vector<unsigned int>& node_indices = {});
    /// Current speed in solver order (nv entries): boundary node speeds (absolute translational velocity, node-axis
    /// angular velocity for rotational nodes), then frame translation (absolute), frame rotation (frame basis), and the
    /// modal-tail rates. For diagnostics; Evaluation::constraint_rate already holds jac times this vector.
    ChVectorDynamic<> GetLocalSpeed() const;
    /// Evaluate from constant reduced invariants, with no full-mesh operations. Reused for an identical state.
    /// The returned reference is valid until the next evaluation of a changed state. Copy it to retain a snapshot.
    /// Even const calls modify shared buffers and counters. The stiffness omits inertial, gravity, damping-state,
    /// and constraint-reaction derivatives; it is not the full derivative of force.
    const Evaluation& Evaluate(bool with_stiffness = false) const;

    /// Set the system of this body and of its private boundary mesh.
    void SetSystem(ChSystem* new_system) override;
    /// Mark this body and its boundary mesh as not initialized.
    void ResetInitialization() override;
    /// Assign the boundary node offsets, validate the boundary nodes and repeat the system-wide scan after a reported
    /// system or mesh change.
    void Setup() override;
    /// Update this body and its boundary mesh.
    void Update(double time, UpdateFlags update_flags) override;
    /// System checkpoints cannot reconstruct this item's reduced data and boundary references.
    bool SupportsCheckpoint() const override { return false; }
    /// Zero the speeds and accelerations of the boundary nodes, the frame and the modal tail.
    void ForceToRest() override;
    void AddCollisionModelsToSystem(ChCollisionSystem* coll_sys) const override;
    void RemoveCollisionModelsFromSystem(ChCollisionSystem* coll_sys) const override;
    void SyncCollisionModels() override;
    /// Not supported (the reduced data and boundary references are not archived). Throws std::logic_error.
    void ArchiveOut(ChArchiveOut& archive_out) override;
    /// Not supported. Throws std::logic_error.
    void ArchiveIn(ChArchiveIn& archive_in) override;

    // Physics item interface: state, residuals, constraints and solver blocks.

    unsigned int GetNumCoordsPosLevel() override;
    unsigned int GetNumCoordsVelLevel() override;
    unsigned int GetNumConstraintsBilateral() override;
    void IntStateGather(unsigned int ox, ChState& x, unsigned int ov, ChStateDelta& v, double& t) override;
    void IntStateScatter(unsigned int ox, const ChState& x, unsigned int ov, const ChStateDelta& v, double t, UpdateFlags flags) override;
    void IntStateGatherAcceleration(unsigned int off, ChStateDelta& a) override;
    void IntStateScatterAcceleration(unsigned int off, const ChStateDelta& a) override;
    void IntStateGatherReactions(unsigned int off, ChVectorDynamic<>& l) override;
    void IntStateScatterReactions(unsigned int off, const ChVectorDynamic<>& l) override;
    void IntStateIncrement(unsigned int ox, ChState& xn, const ChState& x, unsigned int ov, const ChStateDelta& dv) override;
    void IntStateGetIncrement(unsigned int ox, const ChState& xn, const ChState& x, unsigned int ov, ChStateDelta& dv) override;
    void IntLoadResidual_F(unsigned int off, ChVectorDynamic<>& r, double c) override;
    void IntLoadResidual_F_applied(unsigned int off, ChVectorDynamic<>& r, double c) override;
    void IntLoadResidual_Mv(unsigned int off, ChVectorDynamic<>& r, const ChVectorDynamic<>& v, double c) override;
    /// Not supported (the coupled mass is not diagonal; explicit integrators cannot be used). Throws std::logic_error.
    void IntLoadLumpedMass_Md(unsigned int off, ChVectorDynamic<>& md, double& err, double c) override;
    void InjectVariables(ChSystemDescriptor& d) override;
    void InjectConstraints(ChSystemDescriptor& d) override;
    void InjectKRMMatrices(ChSystemDescriptor& d) override;
    void LoadConstraintJacobians() override;
    void LoadKRMMatrices(double k, double r, double m) override;
    void IntLoadResidual_CqL(unsigned int ol, ChVectorDynamic<>& r, const ChVectorDynamic<>& l, double c) override;
    void IntLoadConstraint_C(unsigned int off, ChVectorDynamic<>& cvec, double c, double cv, bool clamp, double limit) override;
    void IntLoadConstraint_Ct(unsigned int, ChVectorDynamic<>&, double, double) override;
    void IntToDescriptor(unsigned int ov, const ChStateDelta& v, const ChVectorDynamic<>& r, unsigned int ol, const ChVectorDynamic<>& l, const ChVectorDynamic<>& qc) override;
    void IntFromDescriptor(unsigned int ov, ChStateDelta& v, unsigned int ol, ChVectorDynamic<>& l) override;

    // Legacy iterative-solver interface, forwarded to the boundary nodes only; it does not implement the coupled
    // dynamics of the body.

    void VariablesFbReset() override;
    void VariablesFbLoadForces(double factor = 1) override;
    void VariablesQbLoadSpeed() override;
    void VariablesFbIncrementMq() override;
    void VariablesQbSetSpeed(double step = 0) override;
    void VariablesQbIncrementPosition(double step) override;

  protected:
    /// Initialize the private boundary mesh with this body.
    void InitializeChildren(InitPhase phase) override;

  private:
    /// Invalidate the boundary scan when this item is initialized or its initialization is reset.
    void SetupInitial() override;
    void ValidateBoundaryNodes() const;
    void ValidateBoundary() const;
    void CollectMeshStructure(std::vector<std::array<std::uintptr_t, 3>>& structure) const;
    void SetToleranceScales();
    void AddLocal(unsigned int off, ChVectorDynamic<>& global, const ChVectorDynamic<>& local, double factor);
    ChVectorDynamic<> GatherLocal(unsigned int off, const ChVectorDynamic<>& global);

    ChFfrfReducedModel m_model;
    std::vector<std::shared_ptr<fea::ChNodeFEAxyz>> m_nodes;
    std::vector<std::shared_ptr<fea::ChNodeFEAxyzrot>> m_rot_nodes;
    std::vector<std::shared_ptr<fea::ChNodeFEAbase>> m_boundary;
    std::shared_ptr<fea::ChMesh> m_boundary_mesh;  // private element-free mesh of the boundary nodes, in no assembly
    // Coordinate counts, with the symbols of the Evaluation documentation.
    int m_num_coords_elastic;   // nq, complete elastic coordinates
    int m_num_coords_modal;     // nd = nq - nb, modal tail (fixed-interface modes, then gravity shapes)
    int m_num_coords_boundary;  // nb, boundary node coordinates retained in q
    int m_num_coords_vel;       // nv = nb + 6 + nd, velocity-level coordinates in solver order
    int m_num_coords_per_node;  // 3 for xyz boundary nodes, 6 for xyzrot
    int m_num_coords_pos_boundary;  // position-level coordinates of the boundary nodes (3 per xyz node, 7 per xyzrot)
    // Reference mass and radius of gyration about the mass center, from the rigid block of M0 for all input models.
    double m_mass, m_length;
    ChVectorDynamic<> m_inverse_elastic_scale;
    ChMatrixDynamic<> m_scaled_mean_axes;
    ChVectorDynamic<> m_pose, m_speed, m_acceleration, m_reactions;
    ChVariablesGeneric m_variables;
    std::array<ChConstraintNgeneric, 6> m_constraints;
    ChKRMBlock m_krm;
    ChMatrixDynamic<> m_mean_axes;  // 6 x nq, Gamma^T with each row normalized to unit Euclidean norm
    // Mesh structure (mesh, node count, element count) at the last successful system-wide boundary scan.
    std::vector<std::array<std::uintptr_t, 3>> m_validated_structure, m_structure_scratch;
    bool m_structure_validated = false;
    mutable EvaluationStatistics m_statistics;
    mutable bool m_time_evaluation = false;
    mutable Evaluation m_evaluation;
    mutable ChVectorDynamic<> m_state_key, m_cached_key;
    mutable bool m_cache_valid = false, m_tangent_valid = false, m_damping_valid = false;
    mutable Eigen::SparseMatrix<double> m_sparse_B, m_sparse_Bq;  // sparse copies of Evaluation::B and of its last nq rows
    mutable ChMatrixDynamic<> m_damping_B;                        // Rbar times m_sparse_Bq
};

/// @} fea_ffrf

}  // namespace fea
}  // namespace chrono

#endif
