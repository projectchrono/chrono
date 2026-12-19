// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Alessandro Tasora
// =============================================================================

#ifndef CHCMSASSEMBLY_H
#define CHCMSASSEMBLY_H

#include <array>
#include <complex>
#include <iomanip>

#include "chrono/physics/ChAssembly.h"
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChDirectSolverLS.h"

#ifdef CHRONO_FEA
    #include "chrono/fea/ChMesh.h"
#endif

#include "chrono_modal/ChApiModal.h"
#include "chrono_modal/ChCmsDamping.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"

namespace chrono {
namespace modal {

/// @addtogroup modal
/// @{

/// Class for assemblies of items, for example ChBody, ChLink, ChMesh, etc.
/// This supports component mode synthesis (CMS) to do substructuring, hence an assembly becomes a "modal body"
/// where many "internal" DOFs of finite elements will be reduced to a few modal coordinates that are superimposed
/// to the motion of a floating frame (for small deflections). Some nodes can be selected as "boundary nodes"
/// to allow connecting this modal assembly to external joints and forces.
///
/// Supported items:
///
/// The modal reduction (and the simulation of the reduced assembly) assumes that the velocity-level coordinates of
/// every boundary and internal item come in groups of 6: 3 translational coordinates (expressed in the absolute frame)
/// followed by 3 rotational coordinates (expressed in the local frame of the item). This holds for:
/// - rigid bodies (ChBody and derived classes);
/// - FEA meshes with ChNodeFEAxyzrot nodes only (e.g., Euler, IGA, or Tapered Timoshenko beams; Reissner shells);
/// - links and other items without states of their own (e.g., ChLinkMate, ChLinkLock joints, loads).
///
/// Items with a different layout of velocity-level coordinates are *not* supported in a modal reduction, neither as
/// boundary nor as internal items. These include FEA meshes with ChNodeFEAxyz nodes (3 coordinates), ChNodeFEAxyzD,
/// ChNodeFEAxyzDD, or ChNodeFEAxyzDDD nodes (ANCF cables, beams, and shells), ChNodeFEAxyzP or ChNodeFEAcurv nodes,
/// shafts (ChShaft), and links with internal states (e.g., motors with internal shafts). Such items are not detected
/// and lead to incorrect results.
///
/// These restrictions do not apply to the modal analysis of an assembly in its full (unreduced) state.
///
/// =============================================================================
/// The development of this modal reduction procedure was inspired by the research paper:
/// Sonneville, V., Scapolan, M., Shan, M. et al. Modal reduction procedures for flexible multibody dynamics. Multibody
/// Syst Dyn 51, 377–418 (2021).

class ChApiModal ChCmsAssembly : public ChAssembly {
  public:
    ChCmsAssembly();
    ChCmsAssembly(const ChCmsAssembly& other);
    ~ChCmsAssembly();

    /// "Virtual" copy constructor (covariant return type).
    virtual ChCmsAssembly* Clone() const override { return new ChCmsAssembly(*this); }

    /// Copy assignment is not supported.
    ChCmsAssembly& operator=(const ChCmsAssembly& other) = delete;

    /// Modal reduction methods.
    enum class ReductionType {
        HERTING,       ///< free-free modes are used as the modal basis, more suitable for subsystems with free boundary
                       ///< conditions, such as helicopter blades or wind turbine blades.
        CRAIG_BAMPTON  ///< clamped-clamped modes are used as the modal basis.
    };

    /// Set the type of modal reduction to be used.
    void SetReductionType(ReductionType type) { m_modal_reduction_type = type; }

    /// Get the type of modal reduction used.
    ReductionType GetReductionType() const { return m_modal_reduction_type; }

    /// Perform modal reduction on this modal assembly, from the current "full" ("boundary"+"internal") assembly.
    /// - An undamped modal analysis will be done on the full assembly, followed by a modal reduction transformation.
    ///   Use ChGeneralizedEigenSolverLanczos for the analysis if the mass and stiffness matrices are symmetric, as those
    ///   of an undeformed assembly are (except with curved IGA beams), and ChGeneralizedEigenSolverKrylovSchur otherwise.
    /// - The "boundary" nodes will be retained.
    /// - The "internal" nodes will be replaced by n_modes modal coordinates.
    template <typename EigensolverType>
    void DoModalReduction(const ChModalAnalysisUndamped<EigensolverType>& modal_solver, const ChCmsDamping& damping_model = ChCmsDampingNone());

    /// Perform modal reduction on this modal assembly that contains only the "boundary" nodes, whereas
    /// the "internal" nodes have been modeled only in an external FEA software with the
    /// full ("boundary"+"internal") modes.
    /// - with an external FEA software, the full assembly is modeled with "boundary"+"internal" nodes.
    /// - with an external FEA software, the M mass matrix and the K stiffness matrix are saved to disk.
    /// - in Chrono, M and K and the Cq constraint Jacobian (if any) are loaded from disk and stored in ChSparseMatrix
    /// objects.
    /// - in Chrono, only boundary nodes are added to a ChCmsAssembly.
    /// - in Chrono, call this function passing such M, K, and Cq matrices: a modal analysis will be done on K and M.
    /// Note that the size of M (and K) must be larger than the number of boundary coordinates at the velocity level.
    template <typename EigensolverType>
    void DoModalReduction(ChSparseMatrix& full_M,                                        ///< mass matrix of the full assembly (boundary+internal)
                          ChSparseMatrix& full_K,                                        ///< stiffness matrix of the full assembly (boundary+internal)
                          ChSparseMatrix& full_Cq,                                       ///< constraint Jacobian matrix of the full assembly (boundary+internal)
                          const ChModalAnalysisUndamped<EigensolverType>& modal_solver,  ///< settings for the modal analysis, such as the number of modes to extract
                          const ChCmsDamping& damping_model = ChCmsDampingNone()         ///< damping model
    );

    /// Set a new linear solver to use for the K_IIc^{-1} computation.
    void SetModalSolver(std::shared_ptr<ChDirectSolverLS> newsolver);

    /// Return the internal linear solver used for the K_IIc^{-1} computation.
    std::shared_ptr<ChDirectSolverLS> GetModalSolver() const;

    /// Get the floating frame F of the reduced modal assembly.
    ChFrameMoving<> GetFloatingFrameOfReference() const { return m_floating_frame_F; }

    /// Get the residual of constraint equations on the floating frame F.
    /// The configuration of the floating frame F is determined by the six constraint equations using a Newton-Raphson
    /// iteration. The residual of constraint equations is an indicator to check the convergence of the modal method.
    const ChVectorDynamic<>& GetConstraintsResidualF() const { return m_res_CF; }

    /// Set verbose output.
    void SetVerbose(bool verbose) { m_verbose = verbose; }

    /// Set whether the static correction is used. By default, it is false.
    /// When some external forces are imposed on the internal bodies and nodes, the static correction is important to
    /// obtain a reasonable accuracy of the elastic deformation and internal forces of finite elements, and of the
    /// reaction forces of constraints in the modal assembly. In this case, it is strongly recommended to set it to true.
    /// Note: the static correction can only be enabled if the internal nodes are updated (see SetInternalNodesUpdate).
    /// Therefore, SetInternalNodesUpdate(true) must be called before SetUseStaticCorrection(true).
    void SetUseStaticCorrection(bool flag);

    /// Return true if the static correction is used.
    bool IsUsingStaticCorrection() const { return m_num_coords_static_correction > 0; }

    /// Update the state of the internal nodes.
    /// Works only in the modal reduced state. It sets the state of the internal nodes of this modal assembly using the
    /// current state of the modal coordinates q given the computed eigenvectors: s = V * q, then it overlays s to the
    /// state snapshot x0 stored the last time a modal reduction was performed. This is not necessary, but useful during
    /// animations; in fact, the internal nodes would be completely neglected if internal node updates are disabled
    /// (see SetInternalNodesUpdate), but calling this function updates their changing positions for visualization,
    /// stress recovery, etc.
    /// The section forces and torques of the internal Euler and tapered Timoshenko beams are then those of the reduced
    /// model, linear in the deformation relative to the floating frame. To this end, the rotation of the floating frame is
    /// imposed on the axes of these elements as long as they are in the reduced assembly (see
    /// fea::ChElementBeam::SetImposedRotation).
    void UpdateInternalState(UpdateFlags update_flags);

    /// Reset the state of this modal assembly (both boundary and internal items) to the state snapshot in the initial
    /// configuration.
    void SetFullStateReset();

    /// Set whether the internal nodes are updated during simulations in the modal reduced state.
    /// By default, it is false. If true, the states of the internal bodies and nodes are recovered from the modal
    /// coordinates at each update, by superposition of the mode shapes, and so are the reactions of the internal
    /// constraints; the reduced assembly can then be visualized and post-processed like the full model, at some extra
    /// computational cost. If false, the internal items are not updated during simulations (UpdateInternalState can
    /// still update them on demand). Disabling the internal node updates also disables the static correction (see
    /// SetUseStaticCorrection).
    void SetInternalNodesUpdate(bool flag);

    /// If true, this modal assembly will automatically add a gravity load
    /// to all contained boundary and internal bodies/nodes (that support gravity) in the modal reduced state using the
    /// gravitational acceleration from the ChSystem.
    ///  - In modal reduced state, this flag will overwrite mesh->SetAutomaticGravity() for both boundary and internal
    /// meshes.
    ///  - In full state, this flag has no effect, and mesh->SetAutomaticGravity() is used for both boundary and
    /// internal meshes.
    /// It is recommended to use the same boolean value to ensure a consistent setting in both full and reduced state,
    /// for example:
    ///  - modal_assembly->SetModalAutomaticGravity(USE_GRAVITY);
    ///  - mesh_internal->SetAutomaticGravity(USE_GRAVITY);
    ///  - mesh_boundary->SetAutomaticGravity(USE_GRAVITY);
    void SetModalAutomaticGravity(bool gravity) { m_modal_automatic_gravity = gravity; }

    /// Return true if this modal assembly automatically adds a gravity load to all contained boundary and internal
    /// bodies/nodes in the modal reduced state.
    bool GetModalAutomaticGravity() const { return m_modal_automatic_gravity; }

    /// Get the modal mass matrix.
    const ChMatrixDynamic<>& GetModalMassMatrix() const { return this->m_modal_M; }

    /// Get the modal stiffness matrix.
    const ChMatrixDynamic<>& GetModalStiffnessMatrix() const { return this->m_modal_K; }

    /// Get the modal damping matrix.
    const ChMatrixDynamic<>& GetModalDampingMatrix() const { return this->m_modal_R; }

    /// Get the modal reduction transformation matrix 'Psi'.
    /// 'Psi' as in v_full = Psi * v_reduced,
    /// also {v_boundary; v_internal} = Psi * {v_boundary; v_modes}.
    /// Hence Psi contains the "static modes", the selected "dynamic modes" and the "static correction mode", as
    /// Psi  = [ I               0               0               ]
    ///        [ Psi_S           Psi_D           Psi_Cor         ]
    ///        [ Psi_S_LambdaI   Psi_D_LambdaI   Psi_Cor_LambdaI ]
    /// where Psi_D is the matrix of the selected eigenvectors after DoModalReduction(), Psi_Cor is the static
    /// correction mode which depends on the external forces imposed on the internal bodies and nodes.
    const ChMatrixDynamic<>& GetModalReductionMatrix() const { return this->m_Psi; }

    /// Get the modal eigenvectors, if previously computed.
    /// These are the eigenvectors of the original assembly with applied boundary conditions, depending on reduction
    /// type. They are computed by DoModalReduction(), but invalidated (cleared) once the reduction is complete, since
    /// they do not correspond to the reduced assembly.
    //// TODO: consider obsoleting since it is practically useless.
    const ChMatrixDynamic<std::complex<double>>& GetEigenVectors() const { return this->m_modal_eigvect; }

    /// Get the modal eigenvalues, if previously computed.
    /// These are the eigenvalues of the original assembly with applied boundary conditions, depending on reduction
    /// type. They are computed by DoModalReduction(), but invalidated (cleared) once the reduction is complete, since
    /// they do not correspond to the reduced assembly.
    //// TODO: consider obsoleting since it is practically useless.
    const ChVectorDynamic<std::complex<double>>& GetEigenValues() const { return this->m_modal_eigvals; }

    /// Get a vector of (undamped) modal natural frequencies [Hz], if previously computed.
    /// These are the frequencies of the original assembly with applied boundary conditions, depending on reduction
    /// type. They are computed by DoModalReduction(), but invalidated (cleared) once the reduction is complete, since
    /// they do not correspond to the reduced assembly.
    //// TODO: consider obsoleting since it is practically useless.
    const ChVectorDynamic<double>& GetUndampedFrequencies() const { return this->m_modal_freq; }

    /// Get a vector of modal damping ratios = damping/critical_damping, if previously computed.
    /// Note that these are currently not computed by DoModalReduction().
    //// TODO: consider obsoleting since it is practically useless.
    const ChVectorDynamic<double>& GetDampingRatios() const { return this->m_modal_damping_ratios; }

    /// Get the full state of the modal assembly in the deformed configuration.
    const ChVectorDynamic<>& GetDeformedState() const { return this->m_full_state_x; }

    /// Get the initial full state of the modal assembly before the modal reduction.
    const ChVectorDynamic<>& GetInitialState() const { return this->m_full_state_x0; }

    /// Get the vector of modal coordinates (positions).
    ChVectorDynamic<>& GetModalCoordinatesPosLevel() { return this->m_modal_q; }

    /// Get the vector of time derivatives of the modal coordinates (velocities).
    ChVectorDynamic<>& GetModalCoordinatesVelLevel() { return this->m_modal_q_dt; }

    /// Get the vector of 2nd time derivatives of the modal coordinates (accelerations).
    ChVectorDynamic<>& GetModalCoordinatesAccLevel() { return this->m_modal_q_dtdt; }

    // CONTAINER FUNCTIONS

    /// Remove all inserted items: bodies, links, etc., both boundary and internal.
    /// A reduced assembly also drops its modal coordinates and reduced model, so it can be populated and reduced again;
    /// its settings (reduction type, static correction, modal solver, etc.) are kept.
    void Clear();

    /// Attach an internal body to this modal assembly.
    void AddInternalBody(std::shared_ptr<ChBody> body);

    /// Attach an internal link to this modal assembly.
    ///  - AddInternalLink(): to link "boundary nodes" with "internal nodes", or "internal nodes" with "internal nodes",
    ///  which will be reduced;
    ///  - AddLink(): to link "boundary nodes" with "boundary nodes", which will be computed and updated in the full
    ///  state.
    void AddInternalLink(std::shared_ptr<ChLinkBase> link);

    /// Attach an internal ChPhysicsItem object that is not a body, link, or mesh.
    void AddInternalOtherPhysicsItem(std::shared_ptr<ChPhysicsItem> item);

    /// Attach an arbitrary internal ChPhysicsItem (e.g., ChBody, ChParticleCloud, ChLink, etc.) to the modal assembly.
    /// It will take care of adding it to the proper list of internal bodies, links, meshes, or other physics items.
    void AddInternal(std::shared_ptr<ChPhysicsItem> item);

    /// Remove an internal body from this modal assembly.
    void RemoveInternalBody(std::shared_ptr<ChBody> body);
    /// Remove an internal link from this modal assembly.
    void RemoveInternalLink(std::shared_ptr<ChLinkBase> link);
    /// Remove an internal ChPhysicsItem object that is not a body, link, or mesh.
    void RemoveInternalOtherPhysicsItem(std::shared_ptr<ChPhysicsItem> item);
    /// Remove an arbitrary internal ChPhysicsItem from the proper list of internal bodies, links, meshes, or other
    /// physics items.
    void RemoveInternal(std::shared_ptr<ChPhysicsItem> item);

    /// Remove all internal bodies from this modal assembly.
    void RemoveAllInternalBodies();
    /// Remove all internal links from this modal assembly.
    void RemoveAllInternalLinks();
    /// Remove all internal meshes from this modal assembly.
    void RemoveAllInternalMeshes();
    /// Remove all internal physics items not in the body, link, or mesh lists.
    void RemoveAllInternalOtherPhysicsItems();

    /// Get the list of both boundary and internal bodies.
    virtual const std::vector<std::shared_ptr<ChBody>>& GetBodies() const override;
    /// Get the list of both boundary and internal links.
    virtual const std::vector<std::shared_ptr<ChLinkBase>>& GetLinks() const override;
    /// Get the list of both boundary and internal physics items that are not in the body, link, or mesh lists.
    virtual const std::vector<std::shared_ptr<ChPhysicsItem>>& GetOtherPhysicsItems() const override;

    /// Get the list of internal bodies.
    const std::vector<std::shared_ptr<ChBody>>& GetBodiesInternal() const { return m_internal_bodies; }
    /// Get the list of internal links.
    const std::vector<std::shared_ptr<ChLinkBase>>& GetLinksInternal() const { return m_internal_links; }
    /// Get the list of internal physics items that are not in the body, link, or mesh lists.
    const std::vector<std::shared_ptr<ChPhysicsItem>>& GetOtherPhysicsItemsInternal() const { return m_internal_other_items; }

#ifdef CHRONO_FEA
    /// Attach an internal mesh to this modal assembly.
    void AddInternalMesh(std::shared_ptr<fea::ChMesh> mesh);

    /// Remove an internal mesh from this modal assembly.
    void RemoveInternalMesh(std::shared_ptr<fea::ChMesh> mesh);

    /// Get the list of both boundary and internal meshes.
    virtual const std::vector<std::shared_ptr<fea::ChMesh>>& GetMeshes() const override;

    /// Get the list of internal meshes.
    const std::vector<std::shared_ptr<fea::ChMesh>>& GetMeshesInternal() const { return m_internal_meshes; }
#endif

    // STATISTICS

    /// Get the number of internal bodies.
    unsigned int GetNumBodiesInternal() const { return m_num_bodies_internal; }

    /// Get the number of internal links.
    unsigned int GetNumLinksInternal() const { return m_num_links_internal; }

    /// Get the number of internal meshes.
    unsigned int GetNumMeshesInternal() const { return m_num_meshes_internal; }

    /// Get the number of other internal physics items (other than bodies, links, or meshes).
    unsigned int GetNumOtherPhysicsItemsInternal() const { return m_num_otherphysicsitems_internal; }

    /// Get the number of internal coordinates at the position level.
    /// Might differ from GetNumCoordinatesVelInternal in case of quaternions.
    unsigned int GetNumCoordinatesPosInternal() const { return m_num_coords_pos_internal; }

    /// Get the number of internal coordinates at the velocity level.
    /// Might differ from GetNumCoordinatesPosInternal in case of quaternions.
    unsigned int GetNumCoordinatesVelInternal() const { return m_num_coords_vel_internal; }

    /// Get the number of internal scalar constraints.
    unsigned int GetNumConstraintsInternal() const { return m_num_constr_internal; }

    /// Get the number of internal bilateral scalar constraints.
    unsigned int GetNumConstraintsBilateralInternal() const { return m_num_constr_bil_internal; }

    /// Get the number of internal unilateral scalar constraints.
    unsigned int GetNumConstraintsUnilateralInternal() const { return m_num_constr_uni_internal; }

    /// Get the number of boundary bodies.
    unsigned int GetNumBodiesBoundary() const { return m_num_bodies_boundary; }

    /// Get the number of boundary links.
    unsigned int GetNumLinksBoundary() const { return m_num_links_boundary; }

    /// Get the number of boundary meshes.
    unsigned int GetNumMeshesBoundary() const { return m_num_meshes_boundary; }

    /// Get the number of other boundary physics items (other than bodies, links, or meshes).
    unsigned int GetNumOtherPhysicsItemsBoundary() const { return m_num_otherphysicsitems_boundary; }

    /// Get the number of boundary coordinates at the position level.
    /// Might differ from GetNumCoordinatesVelBoundary in case of quaternions.
    unsigned int GetNumCoordinatesPosBoundary() const { return m_num_coords_pos_boundary; }

    /// Get the number of boundary coordinates at the velocity level.
    /// Might differ from GetNumCoordinatesPosBoundary in case of quaternions.
    unsigned int GetNumCoordinatesVelBoundary() const { return m_num_coords_vel_boundary; }

    /// Get the number of boundary scalar constraints.
    unsigned int GetNumConstraintsBoundary() const { return m_num_constr_boundary; }

    /// Get the number of boundary bilateral scalar constraints.
    unsigned int GetNumConstraintsBilateralBoundary() const { return m_num_constr_bil_boundary; }

    /// Get the number of boundary unilateral scalar constraints.
    unsigned int GetNumConstraintsUnilateralBoundary() const { return m_num_constr_uni_boundary; }

    /// Get the number of modal coordinates. Use DoModalReduction() to change it.
    int GetNumCoordinatesModal() const { return m_num_coords_modal; }

    // OTHER FUNCTIONS

    /// Write the mass (M), stiffness (K), damping (R), and constraint Jacobian (Cq) matrices at current configuration.
    /// Assumes the rows/columns of the matrices are ordered as the ChVariable objects used in this modal assembly,
    /// first all the "boundary" variables then all the "internal" variables (or modal variables if switched to modal
    /// reduced state). The sparse matrices are saved in COO format in [path]_M.dat [path]_K.dat [path]_R.dat, and
    /// [path]_Cq.dat. By default, uses 1-based indices (as in Matlab).
    void WriteSubassemblyMatrices(bool save_M, bool save_K, bool save_R, bool save_Cq, const std::string& path, bool one_indexed = true);

    /// Retrieve the stiffness, damping, mass, and constraint Jacobian matrices of the modal assembly.
    /// All the matrices are consistent with the ordering of objects in the modal assembly; first the "boundary"
    /// variables, followed by either the internal variables (if in full state) or the modal variables (if in modal
    /// reduced state). Note that not all loads provide a "stiffness" Jacobian, as this is optional in their
    /// implementation (i.e., -dF/dq is not available in the stiffness matrix for such objects).
    void GetSubassemblyMatrices(ChSparseMatrix* K, ChSparseMatrix* R, ChSparseMatrix* M, ChSparseMatrix* Cq);

    // PHYSICS ITEM INTERFACE

    /// Set the pointer to the parent ChSystem and
    /// also add to the new collision system / remove from the old collision system.
    virtual void SetSystem(ChSystem* m_system) override;

    virtual void SyncCollisionModels() override;

    /// Mark this assembly and all its items, including the internal ones, as not initialized.
    virtual void ResetInitialization() override;

    /// Return true if this assembly and all its items support checkpointing of their internal state.
    /// A reduced modal assembly does not: its floating frame and modal data are not saved.
    virtual bool SupportsCheckpoint() const override;

    /// Count the number of bodies, links, and meshes.
    /// Compute the offsets of object states in the global state.
    /// Assumes that this->offset_x, this->offset_w, and this->offset_L are already set
    /// as starting point for offsetting all the contained sub-objects.
    virtual void Setup() override;

    /// Update all the auxiliary data and children of
    /// bodies, forces, links, given their current state.
    virtual void Update(double time, UpdateFlags update_flags) override;

    /// Set zero speed (and zero accelerations) in state, without changing the position.
    virtual void ForceToRest() override;

    /// Get the number of scalar coordinates (e.g., dimension of the position vector).
    virtual unsigned int GetNumCoordsPosLevel() override { return m_num_coords_pos; }
    /// Get the number of scalar coordinates of variable derivatives (e.g., dimension of the speed vector).
    virtual unsigned int GetNumCoordsVelLevel() override { return m_num_coords_vel; }
    /// Get the number of scalar constraints, if any, in this item.
    virtual unsigned int GetNumConstraints() override { return m_num_constr; }
    /// Get the number of bilateral scalar constraints, if any, in this item.
    virtual unsigned int GetNumConstraintsBilateral() override { return m_num_constr_bil; }
    /// Get the number of unilateral scalar constraints, if any, in this item.
    virtual unsigned int GetNumConstraintsUnilateral() override { return m_num_constr_uni; }

    // (override/implement interfaces for global state vectors, see ChPhysicsItem for comments.)
    virtual void IntStateGather(const unsigned int off_x, ChState& x, const unsigned int off_v, ChStateDelta& v, double& T) override;
    virtual void IntStateScatter(const unsigned int off_x, const ChState& x, const unsigned int off_v, const ChStateDelta& v, const double T, UpdateFlags update_flags) override;
    virtual void IntStateGatherAcceleration(const unsigned int off_a, ChStateDelta& a) override;
    virtual void IntStateScatterAcceleration(const unsigned int off_a, const ChStateDelta& a) override;
    virtual void IntStateGatherReactions(const unsigned int off_L, ChVectorDynamic<>& L) override;
    virtual void IntStateScatterReactions(const unsigned int off_L, const ChVectorDynamic<>& L) override;
    virtual void IntStateIncrement(const unsigned int off_x, ChState& x_new, const ChState& x, const unsigned int off_v, const ChStateDelta& Dv) override;
    virtual void IntStateGetIncrement(const unsigned int off_x, const ChState& x_new, const ChState& x, const unsigned int off_v, ChStateDelta& Dv) override;
    virtual void IntLoadResidual_F(const unsigned int off, ChVectorDynamic<>& R, const double c) override;
    virtual void IntLoadResidual_Mv(const unsigned int off, ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) override;
    virtual void IntLoadLumpedMass_Md(const unsigned int off, ChVectorDynamic<>& Md, double& err, const double c) override;
    virtual void IntLoadResidual_CqL(const unsigned int off_L, ChVectorDynamic<>& R, const ChVectorDynamic<>& L, const double c) override;
    virtual void IntLoadConstraint_C(const unsigned int off, ChVectorDynamic<>& Qc, const double c, const double c_vel, bool do_clamp, double recovery_clamp) override;
    virtual void IntLoadConstraint_Ct(const unsigned int off, ChVectorDynamic<>& Qc, const double c, const double c_vel) override;
    virtual void IntToDescriptor(const unsigned int off_v,
                                 const ChStateDelta& v,
                                 const ChVectorDynamic<>& R,
                                 const unsigned int off_L,
                                 const ChVectorDynamic<>& L,
                                 const ChVectorDynamic<>& Qc) override;
    virtual void IntFromDescriptor(const unsigned int off_v, ChStateDelta& v, const unsigned int off_L, ChVectorDynamic<>& L) override;

    virtual void InjectVariables(ChSystemDescriptor& descriptor) override;

    virtual void InjectConstraints(ChSystemDescriptor& descriptor) override;
    virtual void LoadConstraintJacobians() override;

    virtual void InjectKRMMatrices(ChSystemDescriptor& descriptor) override;
    virtual void LoadKRMMatrices(double Kfactor, double Rfactor, double Mfactor) override;

    // Old bookkeeping system
    /*
    virtual void VariablesFbReset() override;
    virtual void VariablesFbLoadForces(double factor = 1) override;
    virtual void VariablesQbLoadSpeed() override;
    virtual void VariablesFbIncrementMq() override;
    virtual void VariablesQbSetSpeed(double step = 0) override;
    virtual void VariablesQbIncrementPosition(double step) override;
    virtual void ConstraintsBiReset() override;
    virtual void ConstraintsBiLoad_C(double factor = 1, double recovery_clamp = 0.1, bool do_clamp = false) override;
    virtual void ConstraintsBiLoad_Ct(double factor = 1) override;
    virtual void ConstraintsBiLoad_Qc(double factor = 1) override;
    virtual void ConstraintsFbLoadForces(double factor = 1) override;
    virtual void ConstraintsFetch_react(double factor = 1) override;
    */

    /// Get cumulative time for matrix assembly.
    double GetTimeMatrixAssembly() const { return m_timer_matrix_assembly(); }

    /// Get cumulative time for setup.
    double GetTimeSetup() const { return m_timer_setup(); }

    /// Get cumulative time for modal solver.
    double GetTimeModalSolver() const { return m_timer_modal_solver_call(); }

    /// Reset all timers.
    void ResetTimers() {
        m_timer_matrix_assembly.reset();
        m_timer_setup.reset();
        m_timer_modal_solver_call.reset();
    }

    // SERIALIZATION

    /// Method to allow serialization of transient data to archives.
    /// Only an assembly that is not reduced and has no FEA meshes can be loaded again (ArchiveIn throws otherwise).
    /// To save and load a reduced model, use SaveReducedModel and LoadReducedModel.
    virtual void ArchiveOut(ChArchiveOut& archive_out) override;

    /// Method to allow deserialization of transient data from archives.
    virtual void ArchiveIn(ChArchiveIn& archive_in) override;

    /// Load a reduced model from the given archive.
    /// The assembly must have the same items as the one whose reduced model was saved, added in the same order.
    virtual bool LoadReducedModel(ChArchiveIn& archive_in);

    /// Save the reduced model to the given archive.
    virtual bool SaveReducedModel(ChArchiveOut& archive_out) const;

  private:
    /// Set the model as reduced. Cannot go back (from reduced to full state) for now.
    void FlagModelAsReduced();

    /// Initialize the modal assembly: (1) the initial undeformed configuration; (2) the floating frame F.
    void Initialize();

    /// Compute the undamped modes from M and K matrices. Used by DoModalReduction().
    template <typename EigensolverType>
    bool ComputeModesExternalData(const ChSparseMatrix& full_M,
                                  const ChSparseMatrix& full_K,
                                  const ChSparseMatrix& full_Cq,
                                  const ChModalAnalysisUndamped<EigensolverType>& modal_solver);

    /// Compute the mass properties of the assembly.
    /// Used to initialize the floating frame F.
    void ComputeMassCenterFrame();

    /// Calculate the projection matrix.
    void ComputeProjectionMatrix();

    /// Update the floating frame of reference F.
    void UpdateFloatingFrameOfReference();

    /// Update the transformation matrices used in the modal method.
    void UpdateTransformationMatrix();

    /// Recover the local M, K, Cq matrices, which are required in the modal analysis.
    void ComputeLocalFullKMCqMatrices(ChSparseMatrix& full_M, ChSparseMatrix& full_K, ChSparseMatrix& full_Cq);

    /// Prepare the sub-block matrices of M, K, R, Cq in the local frame of F.
    void PartitionLocalSystemMatrices();

    /// Update the static correction mode if SetUseStaticCorrection(true),
    /// in case of external forces imposed on the internal bodies and nodes.
    void UpdateStaticCorrectionMode();

    /// Compute the modal M, R, K, Cq matrices, which are the tangent matrices used in the time stepper.
    void ComputeModalKRMmatricesGlobal(double Kfactor = 1.0, double Rfactor = 1.0, double Mfactor = 1.0);

    /// [INTERNAL USE ONLY]
    /// Both Herting and Craig-Bampton reductions are implemented in this function.
    void ApplyModeAccelerationTransformation(const ChCmsDamping& damping_model = ChCmsDampingNone());

    /// Compute the increment of the modal assembly (the increment of the current configuration with respect
    /// to the initial "undeformed" configuration), and also get the current speed.
    /// u_locred = P_W^T*[\delta qB; \delta eta]: corotated local displacement.
    /// e_locred = [qB^bar; eta]: local elastic displacement vector.
    /// edt_locred = [qB^bar_dt; eta_dt]: local elastic velocity vector.
    /// u_locred, e_locred and edt_locred are all expressed in the local floating frame of reference F.
    void GetLocalDeformations(ChVectorDynamic<>& u_locred, ChVectorDynamic<>& e_locred, ChVectorDynamic<>& edt_locred);

    /// Internal use only. Compute P_W * H * P_W^T.
    ChMatrixDynamic<> GetCorotationalTransformation(const ChMatrixDynamic<>& H);

    /// Internal use only. Compute v_W = P_W * v_F.
    ChVectorDynamic<> TransformCorotationalToAbs(const ChVectorDynamic<>& v_F);

    /// Internal use only. Compute v_F = P_W^T * v_W.
    ChVectorDynamic<> TransformAbsToCorotational(const ChVectorDynamic<>& v_W);

    /// Get the initial position of an item in F0 and the rotation matrix from F0 to the initial frame of the item.
    /// Items are numbered as their groups of 6 velocity-level coordinates, boundary items first.
    void GetInitialItemFrame(unsigned int item, ChVector3d& pos_F0, ChMatrix33<>& rot_F0) const;

    /// Compute the inertia invariants of the quadratic velocity terms of the inertial forces.
    /// Only their rows and columns from the given reduced coordinate on are computed (to update them for the static
    /// correction mode). See the definition for the formulation.
    void ComputeInertiaInvariants(unsigned int first_coord = 0);

    /// Compute the quadratic velocity terms of the inertial forces, in the floating frame F.
    /// The argument holds the velocities of the reduced coordinates, with the translational velocities of the boundary
    /// items rotated to F (as TransformAbsToCorotational returns them).
    ChVectorDynamic<> ComputeQuadraticVelocityTerms(const ChVectorDynamic<>& v_loc) const;

    /// Compute the Jacobian of the quadratic velocity terms of the inertial forces with respect to the velocities.
    /// Both are expressed in the floating frame F, as in ComputeQuadraticVelocityTerms.
    ChMatrixDynamic<> ComputeQuadraticVelocityJacobian(const ChVectorDynamic<>& v_loc) const;

    /// Run the specified initialization phase on all items, including the internal ones.
    virtual void InitializeChildren(InitPhase phase) override;

    /// Collect pointers to all items, including the internal ones.
    virtual void CollectItems(std::vector<ChPhysicsItem*>& items) const override;

    /// Run both initialization phases on all items not yet initialized, including the internal ones.
    void InitializeItems();

    /// Resize the modal matrices and hook up the variables to the M, K, R block for the solver. To be called every
    /// time the number of modes of the modal reduction (m_num_coords_modal) changes.
    void SetupModalData(unsigned int nmodes_reduction);

    // list of BOUNDARY items: [no data, just use the body list, link list, etc. in parent ChAssembly class.]

    // list of INTERNAL items:
    std::vector<std::shared_ptr<ChBody>> m_internal_bodies;              ///< list of internal rigid bodies
    std::vector<std::shared_ptr<ChLinkBase>> m_internal_links;           ///< list of internal joints (links)
    std::vector<std::shared_ptr<ChPhysicsItem>> m_internal_other_items;  ///< list of internal other physics objects

    // dummy vectors to provide seamless behavior in either full or reduced state
    mutable std::vector<std::shared_ptr<ChBody>> m_all_bodies;              ///< list of boundary and internal rigid bodies
    mutable std::vector<std::shared_ptr<ChLinkBase>> m_all_links;           ///< list of boundary and internal links
    mutable std::vector<std::shared_ptr<ChPhysicsItem>> m_all_other_items;  ///< list of boundary and internal other physics objects

#ifdef CHRONO_FEA
    std::vector<std::shared_ptr<fea::ChMesh>> m_internal_meshes;     ///< list of internal meshes
    mutable std::vector<std::shared_ptr<fea::ChMesh>> m_all_meshes;  ///< list of boundary and internal meshes
#endif

    // MODAL:
    std::unique_ptr<ChVariablesGenericDiagonalMass> m_modal_variables;  ///< variables for the modal coordinates
    ChKRMBlock m_modal_H_block;                                         ///< block of the modal K, R, M matrices for the solver
    ChVectorDynamic<> m_modal_q;                                        ///< modal coordinates
    ChVectorDynamic<> m_modal_q_dt;                                     ///< modal velocities
    ChVectorDynamic<> m_modal_q_dtdt;                                   ///< modal accelerations

    ChMatrixDynamic<> m_modal_M;          ///< tangent mass matrix in the modal reduced state
    ChMatrixDynamic<> m_modal_K;          ///< tangent stiffness matrix in the modal reduced state
    ChMatrixDynamic<> m_modal_R;          ///< tangent damping matrix in the modal reduced state
    ChMatrixDynamic<> m_Psi;              ///< mode transformation matrix
    ChMatrixDynamic<> m_Psi_S;            ///< static mode transformation matrix - corresponding to internal DOFs
    ChMatrixDynamic<> m_Psi_D;            ///< dynamic mode transformation matrix - corresponding to internal DOFs
    ChMatrixDynamic<> m_Psi_Cor;          ///< static correction mode - corresponding to internal DOFs
    ChMatrixDynamic<> m_Psi_S_LambdaI;    ///< static mode transformation matrix - corresponding to internal Lagrange multipliers
    ChMatrixDynamic<> m_Psi_D_LambdaI;    ///< dynamic mode transformation matrix - corresponding to internal Lagrange multipliers
    ChMatrixDynamic<> m_Psi_Cor_LambdaI;  ///< static correction mode - corresponding to internal Lagrange multipliers

    std::shared_ptr<ChDirectSolverLS> m_solver_invKIIc;  ///< linear solver for K_IIc^{-1}

    // results of the eigenvalue analysis performed in DoModalReduction() (cleared once the reduction is complete):
    ChMatrixDynamic<std::complex<double>> m_modal_eigvect;  ///< eigenvectors
    ChVectorDynamic<std::complex<double>> m_modal_eigvals;  ///< eigenvalues
    ChVectorDynamic<double> m_modal_freq;                   ///< undamped natural frequencies [Hz]
    ChVectorDynamic<double> m_modal_damping_ratios;         ///< damping ratios

    // floating frame of reference F
    bool m_is_initialized = false;        ///< true if the initial configuration and the floating frame F are initialized
    ChFrameMoving<> m_cog_frame;          ///< center of mass frame of reference
    ChFrameMoving<> m_floating_frame_F0;  ///< floating frame of reference F in the initial undeformed configuration
    ChFrameMoving<> m_floating_frame_F;   ///< floating frame of reference F in the deformed configuration
    ChVectorDynamic<> m_res_CF;  ///< residual of the six constraint equations on the floating frame F
    double m_tol_CF = 0;         ///< tolerance of the Newton-Raphson iteration for the floating frame F (0: set automatically)

    ChState m_full_state_x0;  ///< full state snapshot of assembly in the initial undeformed configuration
    ChState m_full_state_x;   ///< full state snapshot of assembly in the deformed configuration

    // projection matrices
    ChSparseMatrix m_U_locred;                 ///< rigid-body modes of the reduced modal assembly in the deformed configuration
    ChSparseMatrix m_U_locred_0;               ///< rigid-body modes of the reduced modal assembly in the initial configuration
    ChMatrixDynamic<> m_Q_0;                   ///< mapping matrix for the displacement of the floating frame F (constant)
    ChMatrixDynamic<> m_P_parallel_0;          ///< parallel projector (constant)
    ChMatrixDynamic<> m_P_perp_0;              ///< perpendicular projector (constant)
    bool m_is_projection_initialized = false;  ///< true if the projection matrices are initialized

    // rigid-body modes in local frame F
    ChSparseMatrix m_Uloc_B;  ///< rigid-body modes of the boundary part in the deformed configuration
    ChSparseMatrix m_Uloc_I;  ///< rigid-body modes of the internal part in the deformed configuration

    // corotational transformation matrices
    ChMatrixDynamic<> m_P_F;  ///< rotation matrix for the floating frame F, = diag[R_F, I]

    ChVectorDynamic<> m_full_forces_internal;  ///< external forces imposed on the internal items. These forces are
                                               ///< eventually transformed into modal forces and applied on the
                                               ///< reduced modal assembly.

    // full system matrices in the local floating frame of reference F
    ChSparseMatrix m_full_M_loc;   ///< full mass matrix in the local frame F
    ChSparseMatrix m_full_K_loc;   ///< full stiffness matrix in the local frame F
    ChSparseMatrix m_full_R_loc;   ///< full damping matrix in the local frame F
    ChSparseMatrix m_full_Cq_loc;  ///< full constraint Jacobian in the local frame F

    // the extended K M R matrices for modal assembly with constraints
    ChSparseMatrix m_full_K_loc_ext;  ///< [Kloc, CqIloc^T; CqIloc, 0]
    ChSparseMatrix m_full_M_loc_ext;  ///< [Mloc, 0; 0, 0]

    // reduced system matrices in the local floating frame of reference F
    ChMatrixDynamic<> m_M_red;  ///< Psi^T * full_M_loc_ext * Psi
    ChMatrixDynamic<> m_K_red;  ///< Psi^T * full_K_loc_ext * Psi
    ChMatrixDynamic<> m_R_red;  ///< Psi^T * full_R_loc_ext * Psi

    // cache the partitioned M, K block matrices for the sake of the computation of M_red, K_red
    ChSparseMatrix m_M_BB_loc;   ///< boundary-boundary block of the local mass matrix
    ChSparseMatrix m_M_BI_loc;   ///< boundary-internal block of the local mass matrix
    ChSparseMatrix m_M_IB_loc;   ///< internal-boundary block of the local mass matrix
    ChSparseMatrix m_M_II_loc;   ///< internal-internal block of the local mass matrix
    ChSparseMatrix m_K_BB_loc;   ///< boundary-boundary block of the local stiffness matrix
    ChSparseMatrix m_K_BI_loc;   ///< boundary-internal block of the local stiffness matrix
    ChSparseMatrix m_K_IB_loc;   ///< internal-boundary block of the local stiffness matrix
    ChSparseMatrix m_K_II_loc;   ///< internal-internal block of the local stiffness matrix
    ChSparseMatrix m_Cq_IB_loc;  ///< block of the local constraint Jacobian (internal constraints, boundary coordinates)
    ChSparseMatrix m_Cq_II_loc;  ///< block of the local constraint Jacobian (internal constraints, internal coordinates)
    ChSparseMatrix m_Cq_I_loc;   ///< local constraint Jacobian of the internal constraints (all coordinates)

    ChSparseMatrix m_MBI_PsiST_MII;  ///< intermediate matrix frequently used when SetUseStaticCorrection(true)
    ChMatrixDynamic<> m_PTKredP;     ///< intermediate matrix, = P_perp_0^T * K_red * P_perp_0, which needs to be
                                     ///< recomputed if the static correction is used
    ChMatrixDynamic<> m_PTRredP;     ///< intermediate matrix, = P_perp_0^T * R_red * P_perp_0, which might need to be
                                     ///< recomputed if the static correction is used

    // inertia invariants of the quadratic velocity terms of the inertial forces (see ComputeInertiaInvariants)
    std::array<ChMatrixDynamic<>, 3> m_N_red;  ///< skew-symmetric invariants, linear in the angular velocity of F
    ChMatrixDynamic<> m_C_red;                 ///< invariants quadratic in the angular velocity of F

    ReductionType m_modal_reduction_type = ReductionType::CRAIG_BAMPTON;  ///< modal reduction method (default: Craig-Bampton)

    bool m_is_model_reduced = false;  ///< flag to indicate whether in the modal "reduced" state

    bool m_verbose = false;  ///< enable verbose output

    bool m_internal_nodes_update = false;  ///< flag to indicate whether the internal nodes will update for
                                           ///< visualization/post-processing

    bool m_modal_automatic_gravity = true;  ///< enable the automatic gravity load in the modal reduced state

    double m_scaling_factor_CqI = 1.0;  ///< scaling factor on the internal part of Cq, to improve the numerical stability

    // Statistics:

    // INTERNAL bodies, meshes etc. are NOT considered in equations of motion. These are
    // used anyway when computing modal analysis for component mode synthesis.
    unsigned int m_num_bodies_internal;             ///< number of internal bodies
    unsigned int m_num_links_internal;              ///< number of internal links
    unsigned int m_num_meshes_internal;             ///< number of internal meshes
    unsigned int m_num_otherphysicsitems_internal;  ///< number of internal other physics items

    unsigned int m_num_coords_pos_internal;  ///< number of scalar coordinates at position level for all active internal objects
    unsigned int m_num_coords_vel_internal;  ///< number of scalar coordinates at velocity level for all active internal objects

    unsigned int m_num_constr_internal;      ///< number of scalar constraints (velocity level), for all active internal objects
    unsigned int m_num_constr_bil_internal;  ///< number of bilateral scalar constraints (velocity level) of internal objects
    unsigned int m_num_constr_uni_internal;  ///< number of unilateral scalar constraints (velocity level) of internal objects

    // BOUNDARY bodies, meshes etc.: those of the parent class ChAssembly.
    unsigned int m_num_bodies_boundary;             ///< number of boundary bodies
    unsigned int m_num_links_boundary;              ///< number of boundary links
    unsigned int m_num_meshes_boundary;             ///< number of boundary meshes
    unsigned int m_num_otherphysicsitems_boundary;  ///< number of boundary other physics items

    unsigned int m_num_coords_pos_boundary;  ///< number of scalar coordinates at position level for all active boundary objects
    unsigned int m_num_coords_vel_boundary;  ///< number of scalar coordinates at velocity level for all active boundary objects

    unsigned int m_num_constr_boundary;      ///< number of scalar constraints (velocity level), for all active boundary objects
    unsigned int m_num_constr_bil_boundary;  ///< number of bilateral scalar constraints (velocity level) at boundary
    unsigned int m_num_constr_uni_boundary;  ///< number of unilateral scalar constraints (velocity level) at boundary

    // MODES: represent the motion of the modal assembly (internal, boundary nodes)
    unsigned int m_num_coords_modal = 0;  ///< number of scalar coordinates at modal level (position and velocity level are the same)

    unsigned int m_num_coords_static_correction = 0;  ///< number of static correction modes
                                                      ///< (1 if SetUseStaticCorrection(true), 0 otherwise)

    mutable ChTimer m_timer_matrix_assembly;    ///< timer for matrix assembly
    mutable ChTimer m_timer_modal_solver_call;  ///< timer for modal solver calls
    mutable ChTimer m_timer_setup;              ///< timer for setup

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

template <typename EigensolverType>
bool ChCmsAssembly::ComputeModesExternalData(const ChSparseMatrix& full_M,
                                             const ChSparseMatrix& full_K,
                                             const ChSparseMatrix& full_Cq,
                                             const ChModalAnalysisUndamped<EigensolverType>& modal_solver) {
    // SOLVE EIGENVALUE
    // for undamped system
    // - Must work with large dimension and sparse matrices only
    // - Must work also in free-free cases, with 6 rigid body modes at 0 frequency.

    // An eigenvalue solver for symmetric matrices returns real modes.

    m_timer_modal_solver_call.start();
    ChMatrixDynamic<typename EigensolverType::ScalarType> eigvects;
    ChVectorDynamic<typename EigensolverType::ScalarType> eigvals;
    modal_solver.Solve(full_K, full_M, full_Cq, eigvects, eigvals, m_modal_freq);
    m_modal_eigvect = eigvects.template cast<std::complex<double>>();
    m_modal_eigvals = eigvals.template cast<std::complex<double>>();
    m_timer_modal_solver_call.stop();

    return true;
}

template <typename EigensolverType>
void ChCmsAssembly::DoModalReduction(const ChModalAnalysisUndamped<EigensolverType>& modal_solver, const ChCmsDamping& damping_model) {
    if (m_is_model_reduced)
        return;

    // 1) fetch the full (not reduced) mass and stiffness
    ChSparseMatrix full_K, full_M, full_Cq;
    GetSubassemblyMatrices(&full_K, nullptr, &full_M, &full_Cq);

    // 2) compute modal reduction from full_M, full_K
    this->DoModalReduction(full_M, full_K, full_Cq, modal_solver, damping_model);
}

template <typename EigensolverType>
void ChCmsAssembly::DoModalReduction(ChSparseMatrix& full_M,
                                     ChSparseMatrix& full_K,
                                     ChSparseMatrix& full_Cq,
                                     const ChModalAnalysisUndamped<EigensolverType>& modal_solver,
                                     const ChCmsDamping& damping_model) {
    if (m_is_model_reduced)
        return;

    InitializeItems();
    Setup();
    Update(ChTime, UpdateFlags::UPDATE_ALL);

    Initialize();

    // in modal reduced state, m_modal_automatic_gravity overwrites the gravity settings for both boundary and internal
    // meshes.
    if (m_modal_automatic_gravity) {
        // Note: the gravity on boundary bodies (ChBody) cannot turn off via SetAutomaticGravity()!
        for (auto& mesh_boundary : meshlist)
            mesh_boundary->SetAutomaticGravity(false);
        for (auto& mesh_internal : m_internal_meshes)
            mesh_internal->SetAutomaticGravity(false);
    }

    // recover the local M,K,Cq (m_full_M_loc, m_full_K_loc, m_full_Cq_loc) matrices
    // through rotating back to the local frame of F
    ComputeLocalFullKMCqMatrices(full_M, full_K, full_Cq);

    // prepare sub-block matrices of M K R
    PartitionLocalSystemMatrices();

    //// start of modal reduction transformation
    // 1) compute eigenvalue and eigenvectors
    if (m_modal_reduction_type == ReductionType::HERTING) {
        if (modal_solver.GetNumRequestedModes() < 6) {
            std::cout << "*** At least six rigid-body modes are required for the HERTING modal reduction. "
                      << "The default settings are used." << std::endl;
            throw std::runtime_error("Herting reduction method requires at least six rigid-body modes.");
        }

        ComputeModesExternalData(m_full_M_loc, m_full_K_loc, m_full_Cq_loc, modal_solver);

    } else if (m_modal_reduction_type == ReductionType::CRAIG_BAMPTON) {
        ComputeModesExternalData(m_M_II_loc, m_K_II_loc, m_Cq_II_loc, modal_solver);

    } else {
        std::cerr << "Wrong modal reduction method requested." << std::endl;
        throw std::invalid_argument("Wrong modal reduction method requested.");
    }

    if (m_verbose) {
        if (m_modal_reduction_type == ReductionType::HERTING)
            std::cout << "*** Herting reduction is used." << std::endl;
        else
            std::cout << "*** Craig-Bampton reduction is used." << std::endl;

        for (unsigned int i = 0; i < m_modal_eigvals.size(); ++i)
            std::cout << " Undamped mode n." << i + 1 << "  Frequency [Hz]: " << m_modal_freq(i) << std::endl;
    }

    // 2) bound ChVariables etc. to the modal coordinates, resize matrices, set as modal mode
    FlagModelAsReduced();
    SetupModalData(m_modal_eigvect.cols());

    // 3) compute the transformation matrices, also the local rigid-body modes
    UpdateTransformationMatrix();

    // 4) do the Mode Acceleration reduction as in Sonneville2021
    ApplyModeAccelerationTransformation(damping_model);
    //// end of modal reduction transformation

    // initialize the projection matrices
    ComputeProjectionMatrix();

    // compute the inertia invariants of the quadratic velocity terms
    ComputeInertiaInvariants();

    // initialize the modal K R M matrices
    ComputeModalKRMmatricesGlobal();
}

/// @} modal

}  // end namespace modal

CH_CLASS_VERSION(modal::ChCmsAssembly, 0)

}  // end namespace chrono

#endif
