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

#include <cmath>

#include "chrono_modal/ChCmsAssembly.h"
#include "chrono/solver/ChGeneralizedEigenSolverBase.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/core/ChSparsityPatternLearner.h"
#include "chrono/fea/ChElementBeam.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"

namespace chrono {

#ifdef CHRONO_FEA
using namespace fea;
#endif

namespace modal {

namespace {

// ChBody overrides the state and solver functions of ChPhysicsItem as private members. Call them through the
// public interface of the base class.
ChPhysicsItem* AsPhysicsItem(const std::shared_ptr<ChBody>& body) {
    return body.get();
}

#ifdef CHRONO_FEA
// The deformation of a reduced assembly is linear in its floating frame. Its beam elements must measure it along the
// axes they have in the initial configuration, carried by that frame. Axes computed from the displaced nodes turn with
// the bending beam: along them, a linear displacement field shows an axial strain that the reduced model does not have.

// Impose a rotation on the axes of the beam elements of a mesh.
void ImposeBeamRotation(const ChMesh& mesh, const ChQuaternion<>& rotation) {
    for (const auto& element : mesh.GetElements()) {
        if (auto beam = dynamic_cast<ChElementBeam*>(element.get()))
            beam->SetImposedRotation(rotation);
    }
}

// Let the beam elements of a mesh compute their axes from the nodes again.
void ClearBeamRotation(const ChMesh& mesh) {
    for (const auto& element : mesh.GetElements()) {
        if (auto beam = dynamic_cast<ChElementBeam*>(element.get())) {
            beam->ClearImposedRotation();
            beam->Update();
        }
    }
}
#endif

}  // namespace

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChCmsAssembly)

ChCmsAssembly::ChCmsAssembly() {
    m_solver_invKIIc = chrono_types::make_shared<ChSolverSparseQR>();
    m_solver_invKIIc->LockSparsityPattern(false);
}

ChCmsAssembly::ChCmsAssembly(const ChCmsAssembly& other) : ChAssembly(other) {
    m_modal_reduction_type = other.m_modal_reduction_type;
    m_num_coords_modal = other.m_num_coords_modal;
    m_num_coords_static_correction = other.m_num_coords_static_correction;
    m_is_model_reduced = other.m_is_model_reduced;
    m_internal_nodes_update = other.m_internal_nodes_update;
    m_modal_automatic_gravity = other.m_modal_automatic_gravity;

    m_modal_q = other.m_modal_q;
    m_modal_q_dt = other.m_modal_q_dt;
    m_modal_q_dtdt = other.m_modal_q_dtdt;

    m_full_forces_internal = other.m_full_forces_internal;

    //// TODO
    //// deep copy of the object lists
    //// (m_internal_bodies, m_internal_links, m_internal_meshes, m_internal_other_items)
}

ChCmsAssembly::~ChCmsAssembly() {
    RemoveAllInternalBodies();
    RemoveAllInternalLinks();
    RemoveAllInternalMeshes();
    RemoveAllInternalOtherPhysicsItems();
}

void ChCmsAssembly::FlagModelAsReduced() {
    m_is_model_reduced = true;
    Setup();

#ifdef CHRONO_FEA
    // From now on, the internal beam elements keep their current axes, carried by the floating frame
    for (auto& mesh : m_internal_meshes)
        ImposeBeamRotation(*mesh, QUNIT);
#endif
}

void ChCmsAssembly::SetModalSolver(std::shared_ptr<ChDirectSolverLS> newsolver) {
    m_solver_invKIIc = newsolver;
    m_solver_invKIIc->LockSparsityPattern(false);
}

std::shared_ptr<ChDirectSolverLS> ChCmsAssembly::GetModalSolver() const {
    return m_solver_invKIIc;
}

void ChCmsAssembly::SetUseStaticCorrection(bool flag) {
    if (m_internal_nodes_update)
        m_num_coords_static_correction = flag ? 1 : 0;
    else  // if internal nodes are not required to update
        m_num_coords_static_correction = 0;
}

void ChCmsAssembly::SetInternalNodesUpdate(bool flag) {
    m_internal_nodes_update = flag;
    if (!m_internal_nodes_update)
        m_num_coords_static_correction = 0;  // disable the static correction mode
}

void ChCmsAssembly::Clear() {
    ChAssembly::Clear();  // parent

    RemoveAllInternalBodies();
    RemoveAllInternalLinks();
    RemoveAllInternalMeshes();
    RemoveAllInternalOtherPhysicsItems();

    // Return to the unreduced state of a new assembly, with no modal coordinates and no data from the removed items;
    // the settings (reduction type, static correction, modal solver, etc.) are kept.
    m_is_model_reduced = false;
    m_is_initialized = false;
    m_is_projection_initialized = false;

    m_num_coords_modal = 0;
    m_modal_variables.reset();
    m_modal_H_block.SetVariables(std::vector<ChVariables*>());
    m_modal_q.resize(0);
    m_modal_q_dt.resize(0);
    m_modal_q_dtdt.resize(0);
    m_full_forces_internal.resize(0);

    m_modal_M.resize(0, 0);
    m_modal_K.resize(0, 0);
    m_modal_R.resize(0, 0);
    m_Psi.resize(0, 0);
    m_Psi_S.resize(0, 0);
    m_Psi_D.resize(0, 0);
    m_Psi_Cor.resize(0, 0);
    m_Psi_S_LambdaI.resize(0, 0);
    m_Psi_D_LambdaI.resize(0, 0);
    m_Psi_Cor_LambdaI.resize(0, 0);

    m_modal_eigvect.resize(0, 0);
    m_modal_eigvals.resize(0);
    m_modal_freq.resize(0);
    m_modal_damping_ratios.resize(0);

    m_cog_frame = ChFrameMoving<>();
    m_floating_frame_F0 = ChFrameMoving<>();
    m_floating_frame_F = ChFrameMoving<>();
    m_res_CF.resize(0);
    m_full_state_x0.setZero(0, nullptr);
    m_full_state_x.setZero(0, nullptr);

    m_U_locred.resize(0, 0);
    m_U_locred_0.resize(0, 0);
    m_Q_0.resize(0, 0);
    m_P_parallel_0.resize(0, 0);
    m_P_perp_0.resize(0, 0);
    m_Uloc_B.resize(0, 0);
    m_Uloc_I.resize(0, 0);
    m_P_F.resize(0, 0);

    m_full_M_loc.resize(0, 0);
    m_full_K_loc.resize(0, 0);
    m_full_R_loc.resize(0, 0);
    m_full_Cq_loc.resize(0, 0);
    m_full_K_loc_ext.resize(0, 0);
    m_full_M_loc_ext.resize(0, 0);
    m_M_red.resize(0, 0);
    m_K_red.resize(0, 0);
    m_R_red.resize(0, 0);
    m_M_BB_loc.resize(0, 0);
    m_M_BI_loc.resize(0, 0);
    m_M_IB_loc.resize(0, 0);
    m_M_II_loc.resize(0, 0);
    m_K_BB_loc.resize(0, 0);
    m_K_BI_loc.resize(0, 0);
    m_K_IB_loc.resize(0, 0);
    m_K_II_loc.resize(0, 0);
    m_Cq_IB_loc.resize(0, 0);
    m_Cq_II_loc.resize(0, 0);
    m_Cq_I_loc.resize(0, 0);
    m_MBI_PsiST_MII.resize(0, 0);
    m_PTKredP.resize(0, 0);
    m_PTRredP.resize(0, 0);
}

// Assembly a sparse matrix by bordering square H with rectangular Cq.
//    HCQ = [ H  Cq' ]
//          [ Cq  0  ]
void util_sparse_assembly_2x2symm(ChSparseMatrix& HCQ,       // resulting square sparse matrix
                                  const ChSparseMatrix& H,   // square sparse H matrix, [n_v, n_v]
                                  const ChSparseMatrix& Cq,  // rectangular sparse Cq [n_c, n_v]
                                  bool resize_and_reserve = true) {
    unsigned int n_v = H.rows();
    unsigned int n_c = Cq.rows();
    if (resize_and_reserve) {
        HCQ.resize(n_v + n_c, n_v + n_c);
        HCQ.reserve(H.nonZeros() + 2 * Cq.nonZeros());
    }
    HCQ.setZero();

    for (unsigned int k = 0; k < H.outerSize(); ++k)
        for (ChSparseMatrix::InnerIterator it(H, k); it; ++it) {
            HCQ.insert(it.row(), it.col()) = it.value();
        }

    for (unsigned int k = 0; k < Cq.outerSize(); ++k)
        for (ChSparseMatrix::InnerIterator it(Cq, k); it; ++it) {
            HCQ.insert(it.row() + n_v, it.col()) = it.value();  // insert Cq
            HCQ.insert(it.col(), it.row() + n_v) = it.value();  // insert Cq'
        }

    // This seems necessary in Release mode
    HCQ.makeCompressed();

    // NOTE
    // for some reason the HCQ matrix created via .insert() or .elementRef() or triplet insert, is
    // corrupt in Release mode, not in Debug mode.
    // TODO find the cause of the release/debug difference.
}

void util_convert_to_colmajor(Eigen::SparseMatrix<double, Eigen::ColMajor, int>& H_col,  // resulting sparse matrix (column major)
                              const ChSparseMatrix& H)                                   // input sparse matrix (row major)
{
    H_col.resize(H.rows(), H.cols());
    H_col.reserve(H.nonZeros());
    H_col.setZero();

    for (unsigned int k = 0; k < H.outerSize(); ++k)
        for (ChSparseMatrix::InnerIterator it(H, k); it; ++it) {
            H_col.insert(it.row(), it.col()) = it.value();
        }

    // This seems necessary in Release mode
    H_col.makeCompressed();
}

//---------------------------------------------------------------------------------------

void ChCmsAssembly::ComputeMassCenterFrame() {
#ifdef CHRONO_FEA
    // Build a temporary mesh to collect all nodes and elements in the modal assembly because it happens
    // that the boundary nodes are added in the boundary 'meshlist' whereas their associated elements might
    // be in the 'm_internal_meshes', leading to a mess in the mass computation.
    auto mesh_bou_int = chrono_types::make_shared<ChMesh>();
    // collect both boundary and internal meshes
    for (const auto& itemvec : {meshlist, m_internal_meshes})
        for (const auto& item : itemvec) {
            if (const auto mesh = std::dynamic_pointer_cast<ChMesh>(item)) {
                for (auto& node : mesh->GetNodes())
                    mesh_bou_int->AddNode(node);
                for (auto& ele : mesh->GetElements())
                    mesh_bou_int->AddElement(ele);
            }
        }
#endif

    double mass_total = 0;
    ChVector3d mass_weighted_radius(0);
    ChMatrix33<> inertial_total(0);

    // for both boundary and internal bodies
    for (const auto& bodyvec : {bodylist, m_internal_bodies}) {
        for (const auto& body : bodyvec) {
            if (body->IsActive()) {
                mass_total += body->GetMass();
                mass_weighted_radius += body->GetMass() * body->GetPos();
                inertial_total +=
                    body->GetInertia() + body->GetMass() * (body->GetPos().Length2() * ChMatrix33<>(1.0) - body->GetPos().eigen() * body->GetPos().eigen().transpose());
            }
        }
    }

#ifdef CHRONO_FEA
    // compute the mass properties of the mesh
    double mesh_mass = 0;
    ChVector3d mesh_cog(0);
    ChMatrix33<> mesh_inertia(0);
    mesh_bou_int->ComputeMassProperties(mesh_mass, mesh_cog, mesh_inertia);

    // mass property for the whole modal assembly
    mass_total += mesh_mass;
    mass_weighted_radius += mesh_mass * mesh_cog;
    inertial_total += mesh_inertia;
#endif

    if (mass_total) {
        ChVector3d cog_x = mass_weighted_radius / mass_total;
        m_cog_frame.SetPos(cog_x);

        // The inertia tensor about cog, but still aligned with the absolute frame
        ChMatrix33<> inertia_cog = inertial_total - mass_total * (cog_x.Length2() * ChMatrix33<>(1.0) - cog_x.eigen() * cog_x.eigen().transpose());
        Eigen::EigenSolver<Eigen::MatrixXd> es(inertia_cog);
        ChVector3d prin_inertia = es.eigenvalues().real();  // principal moments of inertia: Jxx, Jyy, Jzz
        ChMatrix33<> prin_axis = es.eigenvectors().real();  // principal axes of inertia

        // the eigenvectors might do not comply with the right-hand rule of coordinate system,
        // thus we do it manually to construct the proper rotation matrix
        ChVector3d axis_X = prin_axis.col(0).normalized();
        ChVector3d axis_Y = prin_axis.col(1).normalized();
        ChVector3d axis_Z = Vcross(axis_X, axis_Y);
        ChMatrix33<> prin_axis_righthand(axis_X, axis_Y, axis_Z);

        ChQuaternion cog_qrot = prin_axis_righthand.GetQuaternion().GetNormalized();
        m_cog_frame.SetRot(cog_qrot);

    } else {
        // place at the position of the first boundary body/node of this modal assembly
        ChVector3d cog_x = m_full_state_x0.segment(0, 3);
        m_cog_frame.SetPos(cog_x);

        ChQuaternion cog_qrot = m_full_state_x0.segment(3, 4);
        m_cog_frame.SetRot(cog_qrot);

        std::cout << "Info: the center of mass is specified at the first boundary body/node of the modal assembly. " << std::endl;
    }
}

void ChCmsAssembly::UpdateFloatingFrameOfReference() {
    // If it is in full state, do nothing.
    if (!m_is_model_reduced)
        return;

    // when it is in the modal reduced state,
    // update the configuration of the floating frame F using Newton-Raphson iteration
    // to satisfy the constraint equation: C_F = U_loc^T * M * e_loc = 0.

    unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

    auto ComputeConstraintResidualF = [&](ChVectorDynamic<>& mConstr_F) {
        UpdateTransformationMatrix();
        ComputeProjectionMatrix();

        ChVectorDynamic<> u_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> e_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> edt_locred(num_coords_vel_bou_mod);
        GetLocalDeformations(u_locred, e_locred, edt_locred);

        // the constraint vector C_F to eliminate the redundant DOFs of the floating frame F
        mConstr_F = m_U_locred_0.transpose() * m_M_red * e_locred;  // of size 6*1, expected to be zero
    };

    if (!m_tol_CF)
        m_tol_CF = 1.e-8 * m_M_red.norm();  // compute only once

    unsigned int ite_count = 0;
    unsigned int NR_limit = 10;
    bool converged_flag_F = false;

    while (!converged_flag_F && ite_count < NR_limit) {
        ChVectorDynamic<> constr_F(6);
        ComputeConstraintResidualF(constr_F);

        // Jacobian of the constraint vector C_F w.r.t. the floating frame F
        ChMatrixDynamic<> jac_F(6, 6);
        jac_F.setZero();
        jac_F = -m_U_locred_0.transpose() * m_M_red * m_U_locred * m_P_F.transpose();

        ChVectorDynamic<> delta_F(6);
        delta_F = jac_F.colPivHouseholderQr().solve(-constr_F);

        ChVector3d pos_F = m_floating_frame_F.GetPos() + delta_F.head(3);

        ChQuaternion<> incr_rotF(QNULL);
        incr_rotF.SetFromRotVec(ChVector3d(delta_F.tail(3)));  // rot.in local basis - as in system wise vectors
        ChQuaternion<> rot_F = m_floating_frame_F.GetRot() * incr_rotF;

        m_floating_frame_F.SetPos(pos_F);
        m_floating_frame_F.SetRot(rot_F);

        if (constr_F.norm() < m_tol_CF)
            converged_flag_F = true;

        ite_count++;

        if (!converged_flag_F && ite_count == NR_limit)
            std::cout << "--->>> Warning: NR iterations to search for F might be divergent..." << std::endl;
    }

    double fooT;
    ChState x_mod;
    ChStateDelta v_mod;
    x_mod.setZero(m_num_coords_pos, nullptr);
    v_mod.setZero(m_num_coords_vel, nullptr);
    IntStateGather(0, x_mod, 0, v_mod, fooT);

    ChVectorDynamic<> v_mod_loc(m_num_coords_vel);
    v_mod_loc.tail(m_num_coords_modal) = v_mod.tail(m_num_coords_modal);
    for (unsigned int i_node = 0; i_node < m_num_coords_vel_boundary / 6; ++i_node) {
        v_mod_loc.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().RotateBack(v_mod.segment(6 * i_node, 3)).eigen();
        v_mod_loc.segment(6 * i_node + 3, 3) = v_mod.segment(6 * i_node + 3, 3);
    }

    // update the velocity of the floating frame F
    ChVectorDynamic<> vel_F(6);  // qdt_F
    vel_F = m_P_F * (m_Q_0 * v_mod_loc);
    m_floating_frame_F.SetPosDt(vel_F.head(3));
    m_floating_frame_F.SetAngVelLocal(vel_F.tail(3));

    ComputeConstraintResidualF(m_res_CF);

    if (m_verbose) {
        ChVector3d pos_F = m_floating_frame_F.GetPos();
        ChVector3d theta_F = m_floating_frame_F.GetRot().GetRotVec() * CH_RAD_TO_DEG;
        std::cout << "floating_frame_F: pos: " << pos_F.x() << "  " << pos_F.y() << "  " << pos_F.z() << "  rot[deg]: " << theta_F.x() << "  " << theta_F.y() << "  " << theta_F.z()
                  << std::endl;
    }
}

void ChCmsAssembly::UpdateTransformationMatrix() {
    // transformation matrix for the floating frame F
    m_P_F.setIdentity(6, 6);
    m_P_F.topLeftCorner(3, 3) = m_floating_frame_F.GetRotMat();

    unsigned int num_coords_pos_bou_mod = m_num_coords_pos_boundary + m_num_coords_modal;
    unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

    // fetch the state snapshot (modal reduced)
    double fooT;
    ChState x_mod;       // =[qB; eta]
    ChStateDelta v_mod;  // =[qB_dt; eta_dt]
    x_mod.setZero(num_coords_pos_bou_mod, nullptr);
    v_mod.setZero(num_coords_vel_bou_mod, nullptr);
    IntStateGather(0, x_mod, 0, v_mod, fooT);

    //  rigid-body modes of boundary bodies and nodes
    m_Uloc_B.resize(m_num_coords_vel_boundary, 6);
    m_Uloc_B.reserve(m_num_coords_vel_boundary * 3);  // n_B/6 nodes, 18 non-zeros for one node
    m_Uloc_B.setZero();
    for (unsigned int i_node = 0; i_node < m_num_coords_vel_boundary / 6; i_node++) {
        for (int k = 0; k < 3; ++k)
            m_Uloc_B.insert(6 * i_node + k, k) = 1.0;  // I33

        ChVector3d X_B = m_floating_frame_F.GetRot().RotateBack(ChVector3d(x_mod.segment(7 * i_node, 3)) - m_floating_frame_F.GetPos());
        // = - tilde(X_B)
        m_Uloc_B.insert(6 * i_node, 4) = X_B.z();
        m_Uloc_B.insert(6 * i_node, 5) = -X_B.y();
        m_Uloc_B.insert(6 * i_node + 1, 3) = -X_B.z();
        m_Uloc_B.insert(6 * i_node + 1, 5) = X_B.x();
        m_Uloc_B.insert(6 * i_node + 2, 3) = X_B.y();
        m_Uloc_B.insert(6 * i_node + 2, 4) = -X_B.x();

        ChQuaternion<> quat_bou = x_mod.segment(7 * i_node + 3, 4);
        ChMatrix33 RB_F = ChMatrix33<>(quat_bou.GetConjugate() * m_floating_frame_F.GetRot());
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                m_Uloc_B.insert(6 * i_node + 3 + r, 3 + c) = RB_F(r, c);  // RB^T*RF
    }
    m_Uloc_B.makeCompressed();

    //  rigid-body modes of internal bodies and nodes, only used in the Herting modal reduction procedure
    if (m_modal_reduction_type == ReductionType::HERTING && (!m_Uloc_I.nonZeros()))  // m_Uloc_I is used in Herting reduction transformation once
    {
        m_Uloc_I.resize(m_num_coords_vel_internal, 6);
        m_Uloc_I.reserve(m_num_coords_vel_internal * 3);  // n_I/6 nodes, 18 non-zeros for one node
        m_Uloc_I.setZero();

        for (unsigned int i_node = 0; i_node < m_num_coords_vel_internal / 6; i_node++) {
            for (int k = 0; k < 3; ++k)
                m_Uloc_I.insert(6 * i_node + k, k) = 1.0;  // I33

            ChVector3d X_I = m_floating_frame_F.GetRot().RotateBack(ChVector3d(m_full_state_x.segment(m_num_coords_pos_boundary + 7 * i_node, 3)) - m_floating_frame_F.GetPos());
            // = - tilde(X_I)
            m_Uloc_I.insert(6 * i_node, 4) = X_I.z();
            m_Uloc_I.insert(6 * i_node, 5) = -X_I.y();
            m_Uloc_I.insert(6 * i_node + 1, 3) = -X_I.z();
            m_Uloc_I.insert(6 * i_node + 1, 5) = X_I.x();
            m_Uloc_I.insert(6 * i_node + 2, 3) = X_I.y();
            m_Uloc_I.insert(6 * i_node + 2, 4) = -X_I.x();

            ChQuaternion<> quat_int = m_full_state_x.segment(m_num_coords_pos_boundary + 7 * i_node + 3, 4);
            ChMatrix33 RI_F = ChMatrix33<>(quat_int.GetConjugate() * m_floating_frame_F.GetRot());
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    m_Uloc_I.insert(6 * i_node + 3 + r, 3 + c) = RI_F(r, c);  // RI^T*RF
        }
        m_Uloc_I.makeCompressed();
    }
}

void ChCmsAssembly::ComputeProjectionMatrix() {
    unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

    // Rigid-body modes m_U_locred in the deformed configuration are used to update the floating frame F
    m_U_locred.resize(num_coords_vel_bou_mod, 6);
    m_U_locred.reserve(m_Uloc_B.nonZeros());
    m_U_locred.setZero();
    for (unsigned int k = 0; k < m_Uloc_B.outerSize(); ++k)
        for (ChSparseMatrix::InnerIterator it(m_Uloc_B, k); it; ++it) {
            m_U_locred.insert(it.row(), it.col()) = it.value();
        }
    m_U_locred.makeCompressed();

    if (!m_is_projection_initialized) {
        m_U_locred_0 = m_U_locred;

        Eigen::ColPivHouseholderQR<ChMatrixDynamic<>> UTMU_solver = (m_U_locred_0.transpose() * m_M_red * m_U_locred_0).colPivHouseholderQr();
        m_Q_0.setZero(6, num_coords_vel_bou_mod);
        m_Q_0 = UTMU_solver.solve(m_U_locred_0.transpose() * m_M_red);

        m_P_parallel_0.setZero(num_coords_vel_bou_mod, num_coords_vel_bou_mod);
        m_P_parallel_0 = m_U_locred_0 * m_Q_0;

        ChMatrixDynamic<> I_bm;
        I_bm.setIdentity(num_coords_vel_bou_mod, num_coords_vel_bou_mod);
        m_P_perp_0.setZero(num_coords_vel_bou_mod, num_coords_vel_bou_mod);
        m_P_perp_0 = I_bm - m_P_parallel_0;

        m_is_projection_initialized = true;
        if (m_verbose)
            std::cout << "Projection matrices are initialized.\n";
    }
}

void ChCmsAssembly::ComputeLocalFullKMCqMatrices(ChSparseMatrix& full_M, ChSparseMatrix& full_K, ChSparseMatrix& full_Cq) {
    ChSparseMatrix L_BI;

    unsigned int n_v = full_M.rows();
    L_BI.resize(n_v, n_v);
    L_BI.reserve(2 * n_v);  // n_v/6 nodes, 12 non-zeros in R_F and I33 for one node
    L_BI.setZero();

    unsigned int num_coords_vel_bou_int = m_num_coords_vel_boundary + m_num_coords_vel_internal;
    for (unsigned int i_node = 0; i_node < num_coords_vel_bou_int / 6; i_node++) {
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                L_BI.insert(6 * i_node + r, 6 * i_node + c) = m_floating_frame_F.GetRotMat()(r, c);  // R_F

        for (int k = 0; k < 3; ++k)
            L_BI.insert(6 * i_node + 3 + k, 6 * i_node + 3 + k) = 1.0;  // I33
    }
    L_BI.makeCompressed();

    m_full_M_loc = L_BI.transpose() * full_M * L_BI;
    m_full_K_loc = L_BI.transpose() * full_K * L_BI;
    m_full_Cq_loc = full_Cq * L_BI;

    m_full_M_loc.makeCompressed();
    m_full_K_loc.makeCompressed();
    m_full_Cq_loc.makeCompressed();

    // temporarily retrieve the original local damping matrix
    // todo: develop a more reasonable modal damping model, and remove below code
    ChSparseMatrix full_R;
    GetSubassemblyMatrices(nullptr, &full_R, nullptr, nullptr);
    m_full_R_loc = L_BI.transpose() * full_R * L_BI;
    m_full_R_loc.makeCompressed();
}

void ChCmsAssembly::PartitionLocalSystemMatrices() {
    // mass matrix
    m_M_BB_loc = m_full_M_loc.block(0, 0, m_num_coords_vel_boundary, m_num_coords_vel_boundary);
    m_M_BI_loc = m_full_M_loc.block(0, m_num_coords_vel_boundary, m_num_coords_vel_boundary, m_num_coords_vel_internal);
    m_M_IB_loc = m_full_M_loc.block(m_num_coords_vel_boundary, 0, m_num_coords_vel_internal, m_num_coords_vel_boundary);
    m_M_II_loc = m_full_M_loc.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary, m_num_coords_vel_internal, m_num_coords_vel_internal);
    m_M_BB_loc.makeCompressed();
    m_M_BI_loc.makeCompressed();
    m_M_IB_loc.makeCompressed();
    m_M_II_loc.makeCompressed();

    // stiffness matrix
    m_K_BB_loc = m_full_K_loc.block(0, 0, m_num_coords_vel_boundary, m_num_coords_vel_boundary);
    m_K_BI_loc = m_full_K_loc.block(0, m_num_coords_vel_boundary, m_num_coords_vel_boundary, m_num_coords_vel_internal);
    m_K_IB_loc = m_full_K_loc.block(m_num_coords_vel_boundary, 0, m_num_coords_vel_internal, m_num_coords_vel_boundary);
    m_K_II_loc = m_full_K_loc.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary, m_num_coords_vel_internal, m_num_coords_vel_internal);
    m_K_BB_loc.makeCompressed();
    m_K_BI_loc.makeCompressed();
    m_K_IB_loc.makeCompressed();
    m_K_II_loc.makeCompressed();

    // constraint matrix
    if (m_num_constr_internal) {
        m_Cq_I_loc = m_full_Cq_loc.bottomRows(m_num_constr_internal);
        m_Cq_IB_loc = m_full_Cq_loc.block(m_num_constr_boundary, 0, m_num_constr_internal, m_num_coords_vel_boundary);
        m_Cq_II_loc = m_full_Cq_loc.block(m_num_constr_boundary, m_num_coords_vel_boundary, m_num_constr_internal, m_num_coords_vel_internal);
        m_Cq_I_loc.makeCompressed();
        m_Cq_IB_loc.makeCompressed();
        m_Cq_II_loc.makeCompressed();
    }

    // extended K R M matrices with constraints in local frame
    if (m_num_constr_internal) {
        // scale Cq as preconditioning
        m_scaling_factor_CqI = m_full_K_loc.diagonal().mean();
        {
            // pre-allocate according to sparsity pattern
            unsigned int dim = m_full_K_loc.rows() + m_Cq_I_loc.rows();
            ChSparsityPatternLearner full_K_loc_ext_spl(dim, dim);
            full_K_loc_ext_spl.Apply(m_full_K_loc_ext);
        }
        util_sparse_assembly_2x2symm(m_full_K_loc_ext, m_full_K_loc, m_Cq_I_loc * m_scaling_factor_CqI, false);

        ChSparseMatrix temp_zero(m_Cq_I_loc.rows(), m_Cq_I_loc.cols());
        temp_zero.setZero();
        {
            // pre-allocate according to sparsity pattern
            unsigned int dim = m_full_M_loc.rows() + temp_zero.rows();
            ChSparsityPatternLearner full_M_loc_ext_spl(dim, dim);
            full_M_loc_ext_spl.Apply(m_full_M_loc_ext);
        }
        util_sparse_assembly_2x2symm(m_full_M_loc_ext, m_full_M_loc, temp_zero);
    } else {
        m_full_K_loc_ext = m_full_K_loc;
        m_full_M_loc_ext = m_full_M_loc;
    }
    m_full_K_loc_ext.makeCompressed();
    m_full_M_loc_ext.makeCompressed();
}

void ChCmsAssembly::ApplyModeAccelerationTransformation(const ChCmsDamping& damping_model) {
    if (m_modal_reduction_type == ReductionType::HERTING && m_modal_eigvect.cols() < 6) {
        std::cerr << "ChCmsAssembly: at least six rigid-body modes are required for Herting reduction method" << std::endl;
        throw std::invalid_argument("Error: at least six rigid-body modes are required for Herting reduction method.");
    }

    if (m_num_constr_boundary) {
        // It is forbidden to call AddLink() to connect internal bodies/nodes, thus Cq_BI should be zero.
        ChSparseMatrix Cq_BI_loc = m_full_Cq_loc.block(0, m_num_coords_vel_boundary, m_num_constr_boundary, m_num_coords_vel_internal);
        if (Cq_BI_loc.nonZeros())
            throw std::runtime_error("Error: it is forbidden to use AddLink() to connect internal bodies/nodes in ChCmsAssembly().");
    }

    // avoid computing K_IIc^{-1}, effectively do n times a linear solve:
    ChSparseMatrix H_II;
    if (m_num_constr_internal) {
        // K_IIc = [  K_II   Cq_II' ]
        //         [ Cq_II     0    ]
        util_sparse_assembly_2x2symm(H_II, m_K_II_loc, m_Cq_II_loc * m_scaling_factor_CqI);
        m_solver_invKIIc->GetMatrix() = H_II;
        m_solver_invKIIc->SetupCurrent();
    } else {
        m_solver_invKIIc->GetMatrix() = m_K_II_loc;
        m_solver_invKIIc->SetupCurrent();
    }

    // 1) Matrix of static modes (constrained, so use K_IIc instead of K_II,
    // the original unconstrained static reduction is: Psi_S = - K_II^{-1} * K_IB.
    // for constrained subsystem:
    // Psi_S_C = {Psi_S; Psi_S_LambdaI} = - K_IIc^{-1} * {K_IB ; Cq_IB} )
    m_Psi_S.setZero(m_num_coords_vel_internal, m_num_coords_vel_boundary);
    if (m_num_constr_internal)
        m_Psi_S_LambdaI.setZero(m_num_constr_internal, m_num_coords_vel_boundary);

    for (unsigned int i = 0; i < m_num_coords_vel_boundary; ++i) {
        ChVectorDynamic<> rhs(m_num_coords_vel_internal + m_num_constr_internal);
        if (m_num_constr_internal)
            rhs << m_K_IB_loc.col(i).toDense(), m_Cq_IB_loc.col(i).toDense() * m_scaling_factor_CqI;
        else
            rhs << m_K_IB_loc.col(i).toDense();

        m_solver_invKIIc->b() = rhs;
        m_solver_invKIIc->SolveCurrent();
        ChVectorDynamic<>& x = m_solver_invKIIc->x();

        m_Psi_S.col(i) = -x.head(m_num_coords_vel_internal);
        if (m_num_constr_internal)
            m_Psi_S_LambdaI.col(i) = -x.tail(m_num_constr_internal);
    }

    // 2) Matrix of dynamic modes (V_B and V_I already computed, reuse K_IIc already factored before.
    // the original unconstrained dynamic reduction is:
    //  - Herting:       Psi_D = - K_II^{-1} * (M_IB * V_B + M_II * V_I)
    //  - Craig-Bampton: Psi_D = - K_II^{-1} * (             M_II * V_I)
    // for constrained subsystem:
    // Psi_D_C = {Psi_D; Psi_D_LambdaI} = - K_IIc^{-1} * {(M_IB * V_B + M_II * V_I) ; 0} ).
    m_Psi_D.setZero(m_num_coords_vel_internal, m_num_coords_modal - m_num_coords_static_correction);
    if (m_num_constr_internal)
        m_Psi_D_LambdaI.setZero(m_num_constr_internal, m_num_coords_modal - m_num_coords_static_correction);

    if (m_modal_reduction_type == ReductionType::HERTING) {  // for Herting reduction
        // The modal shapes of the first six rigid-body modes solved from the eigensolver might be not accurate,
        // leading to potential numerical instability. Thus, we construct the rigid-body modal shapes directly.
        m_modal_eigvect.block(0, 0, m_num_coords_vel_boundary, 6) = m_Uloc_B.toDense();
        m_modal_eigvect.block(m_num_coords_vel_boundary, 0, m_num_coords_vel_internal, 6) = m_Uloc_I.toDense();
    }

    ChMatrixDynamic<> rhs_dyn(m_num_coords_vel_internal, m_modal_eigvect.cols());
    if (m_modal_reduction_type == ReductionType::HERTING) {  // for Herting reduction
        ChMatrixDynamic<> V_B = m_modal_eigvect.topRows(m_num_coords_vel_boundary).real();
        ChMatrixDynamic<> V_I = m_modal_eigvect.middleRows(m_num_coords_vel_boundary, m_num_coords_vel_internal).real();
        rhs_dyn = m_M_IB_loc * V_B + m_M_II_loc * V_I;
    } else if (m_modal_reduction_type == ReductionType::CRAIG_BAMPTON) {  // for Craig-Bampton reduction
        ChMatrixDynamic<> V_I = m_modal_eigvect.real();
        rhs_dyn = m_M_II_loc * V_I;
    }

    for (unsigned int i = 0; i < m_num_coords_modal - m_num_coords_static_correction; ++i) {
        ChVectorDynamic<> rhs(m_num_coords_vel_internal + m_num_constr_internal);
        if (m_num_constr_internal)
            rhs << rhs_dyn.col(i), Eigen::VectorXd::Zero(m_num_constr_internal);
        else
            rhs << rhs_dyn.col(i);

        m_solver_invKIIc->b() = rhs;
        m_solver_invKIIc->SolveCurrent();
        ChVectorDynamic<>& x = m_solver_invKIIc->x();

        m_Psi_D.col(i) = -x.head(m_num_coords_vel_internal);
        if (m_num_constr_internal)
            m_Psi_D_LambdaI.col(i) = -x.tail(m_num_constr_internal);
    }

    ChMatrixDynamic<> M_SS = m_M_BB_loc + m_M_BI_loc * m_Psi_S + m_Psi_S.transpose() * m_M_IB_loc + m_Psi_S.transpose() * m_M_II_loc * m_Psi_S;
    ChMatrixDynamic<> M_DD = m_Psi_D.transpose() * m_M_II_loc * m_Psi_D;

    // Find proper coefficients to normalize 'm_modal_eigvect' to improve the condition number of 'm_M_red'.
    ChVectorDynamic<> modes_scaling_factor(m_modal_eigvect.cols());
    modes_scaling_factor.setOnes();
    double expected_generalized_mass = M_SS.diagonal().mean();
    for (unsigned int i_mode = 0; i_mode < m_modal_eigvect.cols(); ++i_mode)
        if (M_DD(i_mode, i_mode))
            modes_scaling_factor(i_mode) = std::sqrt(expected_generalized_mass / M_DD(i_mode, i_mode));

    // Scale eigenvectors of dynamic modes, to improve the numerical stability
    for (unsigned int i_mode = 0; i_mode < m_modal_eigvect.cols(); ++i_mode) {
        m_modal_eigvect.col(i_mode) *= modes_scaling_factor(i_mode);
        m_Psi_D.col(i_mode) *= modes_scaling_factor(i_mode);
        if (m_num_constr_internal)
            m_Psi_D_LambdaI.col(i_mode) *= modes_scaling_factor(i_mode);
    }

    // 3) Matrix of static correction mode. The external forces imposed on the internal nodes are required to compute
    // it, here it is initialized as a unit force vector.
    // the original unconstrained dynamic reduction is: Psi_Cor = K_II^{-1} * f_loc.
    // for constrained subsystem:
    // Psi_Cor_C = {Psi_Cor; Psi_Cor_LambdaI} = K_IIc^{-1} * {f_loc ; 0}
    m_Psi_Cor.setZero(m_num_coords_vel_internal, m_num_coords_static_correction);
    if (m_num_constr_internal)
        m_Psi_Cor_LambdaI.setZero(m_num_constr_internal, m_num_coords_static_correction);

    if (m_num_coords_static_correction) {
        ChVectorDynamic<> f_loc(m_num_coords_vel_internal);
        f_loc.setOnes();  // initialization
        ChVectorDynamic<> rhs(m_num_coords_vel_internal + m_num_constr_internal);
        if (m_num_constr_internal)
            rhs << f_loc, Eigen::VectorXd::Zero(m_num_constr_internal);
        else
            rhs << f_loc;

        m_solver_invKIIc->b() = rhs;
        m_solver_invKIIc->SolveCurrent();
        ChVectorDynamic<>& x = m_solver_invKIIc->x();

        m_Psi_Cor = x.head(m_num_coords_vel_internal);
        if (m_num_constr_internal)
            m_Psi_Cor_LambdaI = x.tail(m_num_constr_internal);

        // Scale the eigenvector of the static correction mode, to improve the numerical stability
        ChMatrixDynamic<> M_rr = m_Psi_Cor.transpose() * m_M_II_loc * m_Psi_Cor;
        double static_scaling_factor = std::sqrt(expected_generalized_mass / M_rr(0, 0));
        m_Psi_Cor *= static_scaling_factor;
        if (m_num_constr_internal)
            m_Psi_Cor_LambdaI *= static_scaling_factor;
    }

    // cols =   n_B      +      n_eta     +     1                      rows:
    // Psi  = [ I               0               0               ]      n_B
    //        [ Psi_S           Psi_D           Psi_Cor         ]    + n_I
    //        [ Psi_S_LambdaI   Psi_D_LambdaI   Psi_Cor_LambdaI ]    + n_LambdaI
    m_Psi.setZero(m_num_coords_vel_boundary + m_num_coords_vel_internal + m_num_constr_internal, m_num_coords_vel_boundary + m_num_coords_modal);
    //***TODO*** maybe prefer sparse Psi matrix, especially for upper blocks...
    if (m_num_constr_internal)
        m_Psi << Eigen::MatrixXd::Identity(m_num_coords_vel_boundary, m_num_coords_vel_boundary), Eigen::MatrixXd::Zero(m_num_coords_vel_boundary, m_num_coords_modal), m_Psi_S,
            m_Psi_D, m_Psi_Cor, m_Psi_S_LambdaI, m_Psi_D_LambdaI, m_Psi_Cor_LambdaI;
    else
        m_Psi << Eigen::MatrixXd::Identity(m_num_coords_vel_boundary, m_num_coords_vel_boundary), Eigen::MatrixXd::Zero(m_num_coords_vel_boundary, m_num_coords_modal), m_Psi_S,
            m_Psi_D, m_Psi_Cor;

    // Store this matrix, which will be used in the recomputation of the static correction mode in every time step
    m_MBI_PsiST_MII = m_M_BI_loc + m_Psi_S.transpose() * m_M_II_loc;
    m_MBI_PsiST_MII.makeCompressed();

    // Modal reduction transformation on the local M K matrices.
    // Now we assume there is no prestress in the initial configuration,
    // so only material mass and stiffness matrices are used here.
    m_M_red.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_M_red.topLeftCorner(m_num_coords_vel_boundary, m_num_coords_vel_boundary) = M_SS;

    m_M_red.block(0, m_num_coords_vel_boundary, m_num_coords_vel_boundary, m_num_coords_modal - m_num_coords_static_correction) = m_MBI_PsiST_MII * m_Psi_D;
    m_M_red.block(m_num_coords_vel_boundary, 0, m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary) =
        m_M_red.block(0, m_num_coords_vel_boundary, m_num_coords_vel_boundary,
                      m_num_coords_modal - m_num_coords_static_correction)
            .transpose();  // symmetric block
    m_M_red.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary, m_num_coords_modal - m_num_coords_static_correction, m_num_coords_modal - m_num_coords_static_correction) =
        m_Psi_D.transpose() * m_M_II_loc * m_Psi_D;
    if (m_num_coords_static_correction) {  // static correction blocks
        m_M_red.block(0, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction) =
            m_MBI_PsiST_MII * m_Psi_Cor;
        m_M_red.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_D.transpose() * m_M_II_loc * m_Psi_Cor;

        m_M_red.block(m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, 0, m_num_coords_static_correction, m_num_coords_vel_boundary) =
            m_M_red.block(0, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction)
                .transpose();  // symmetric block

        m_M_red.block(m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction) =
            m_M_red
                .block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                       m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction)
                .transpose();  // symmetric block

        m_M_red.bottomRightCorner(m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_Cor.transpose() * m_M_II_loc * m_Psi_Cor;
    }

    m_K_red.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_K_red.topLeftCorner(m_num_coords_vel_boundary, m_num_coords_vel_boundary) =
        m_K_BB_loc + m_K_BI_loc * m_Psi_S + m_Psi_S.transpose() * m_K_IB_loc + m_Psi_S.transpose() * m_K_II_loc * m_Psi_S;
    m_K_red.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary, m_num_coords_modal - m_num_coords_static_correction, m_num_coords_modal - m_num_coords_static_correction) =
        m_Psi_D.transpose() * m_K_II_loc * m_Psi_D;
    if (m_num_coords_static_correction) {  // static correction blocks
        m_K_red.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_D.transpose() * m_K_II_loc * m_Psi_Cor;

        m_K_red.block(m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction) =
            m_K_red
                .block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                       m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction)
                .transpose();  // symmetric block

        m_K_red.bottomRightCorner(m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_Cor.transpose() * m_K_II_loc * m_Psi_Cor;
    }

    {
        // Initialize the reduced damping matrix
        m_R_red.setZero(m_K_red.rows(), m_K_red.cols());
        // Modal reduction of R damping matrix: compute using user-provided damping model.
        damping_model.ComputeR(*this, m_M_red, m_K_red, m_Psi, m_R_red);
    }

    // For strict symmetry, copy L=U because the computations above might lead to small errors because of numerical
    // roundoff
    for (int row = 0; row < m_M_red.rows() - 1; ++row)
        for (int col = row + 1; col < m_M_red.cols(); ++col) {
            m_M_red(row, col) = m_M_red(col, row);
            m_K_red(row, col) = m_K_red(col, row);

            // todo: maybe need to remove after completing the development of a proper modal damping model
            m_R_red(row, col) = m_R_red(col, row);
        }

    // Reset to zero all the atomic masses of the boundary nodes because now their mass is represented by
    // modal_M.
    // NOTE! this should be made more generic and future-proof by implementing a virtual method ex.
    // RemoveMass() in all ChPhysicsItem
    for (auto& body : bodylist) {
        body->SetMass(0);
        body->SetInertia(VNULL);
    }

#ifdef CHRONO_FEA
    for (auto& item : meshlist) {
        if (auto mesh = std::dynamic_pointer_cast<ChMesh>(item)) {
            for (auto& node : mesh->GetNodes()) {
                if (auto xyz = std::dynamic_pointer_cast<ChNodeFEAxyz>(node))
                    xyz->SetMass(0);
                if (auto xyzrot = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node)) {
                    xyzrot->SetMass(0);
                    xyzrot->GetInertia().setZero();
                }
            }
        }
    }
#endif

    // Invalidate results of the initial eigenvalue analysis because now the DOFs are different after reduction,
    // to avoid that one could be tempted to plot those eigenmodes, which now are not exactly the ones of the
    // reduced assembly.
    m_modal_damping_ratios.resize(0);
    m_modal_eigvals.resize(0);
    m_modal_freq.resize(0);
    m_modal_eigvect.resize(0, 0);
}

void ChCmsAssembly::UpdateStaticCorrectionMode() {
    if (!m_num_coords_static_correction)
        return;

    // Psi_Cor_C = {Psi_Cor; Psi_Cor_LambdaI} = K_IIc^{-1} * {f_loc ; 0}
    m_Psi_Cor.setZero(m_num_coords_vel_internal, m_num_coords_static_correction);
    if (m_num_constr_internal)
        m_Psi_Cor_LambdaI.setZero(m_num_constr_internal, m_num_coords_static_correction);

    ChVectorDynamic<> f_loc(m_num_coords_vel_internal);
    if (!m_full_forces_internal.isZero()) {
        for (unsigned int i_node = 0; i_node < m_num_coords_vel_internal / 6; ++i_node) {
            f_loc.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().RotateBack(m_full_forces_internal.segment(6 * i_node, 3)).eigen();
            f_loc.segment(6 * i_node + 3, 3) = m_full_forces_internal.segment(6 * i_node + 3, 3);
        }
    }
    // else {
    //    // todo:
    //    // When the external forces imposed on the internal nodes disappear suddenly, or change too fast,
    //    // there is an impulse in the system response due to the change of the static correction modal basis.
    //    // How to optimize further?
    // }
    ChVectorDynamic<> rhs(m_num_coords_vel_internal + m_num_constr_internal);
    if (m_num_constr_internal)
        rhs << f_loc, Eigen::VectorXd::Zero(m_num_constr_internal);
    else
        rhs << f_loc;

    m_solver_invKIIc->b() = rhs;
    m_solver_invKIIc->SolveCurrent();
    ChVectorDynamic<>& x = m_solver_invKIIc->x();

    m_Psi_Cor = x.head(m_num_coords_vel_internal);
    if (m_num_constr_internal)
        m_Psi_Cor_LambdaI = x.tail(m_num_constr_internal);

    // IMPORTANT: scale the static correction mode to improve the numerical stability
    double expected_generalized_mass = m_M_red.topLeftCorner(m_num_coords_vel_boundary, m_num_coords_vel_boundary).diagonal().mean();
    ChMatrixDynamic<> M_rr = m_Psi_Cor.transpose() * m_M_II_loc * m_Psi_Cor;
    double static_scaling_factor = std::sqrt(expected_generalized_mass / M_rr(0, 0));
    m_Psi_Cor *= static_scaling_factor;
    if (m_num_constr_internal)
        m_Psi_Cor_LambdaI *= static_scaling_factor;

    // update Psi
    m_Psi.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_internal,
                m_num_coords_static_correction) = m_Psi_Cor;
    if (m_num_constr_internal)
        m_Psi.bottomRightCorner(m_num_constr_internal, m_num_coords_static_correction) = m_Psi_Cor_LambdaI;
}

ChMatrixDynamic<> ChCmsAssembly::GetCorotationalTransformation(const ChMatrixDynamic<>& H) {
    ChMatrixDynamic<> H_out = H;
    for (unsigned int r = 0; r < m_num_coords_vel_boundary / 6; ++r)
        for (unsigned int c = 0; c < m_num_coords_vel_boundary / 6; ++c) {
            H_out.block<3, 3>(6 * r, 6 * c) = m_floating_frame_F.GetRotMat() * H.block<3, 3>(6 * r, 6 * c) * m_floating_frame_F.GetRotMat().transpose();
            H_out.block<3, 3>(6 * r + 3, 6 * c) = H.block<3, 3>(6 * r + 3, 6 * c) * m_floating_frame_F.GetRotMat().transpose();
            H_out.block<3, 3>(6 * r, 6 * c + 3) = m_floating_frame_F.GetRotMat() * H.block<3, 3>(6 * r, 6 * c + 3);
        }

    for (unsigned int i_node = 0; i_node < m_num_coords_vel_boundary / 6; ++i_node) {
        // top-right block
        H_out.block(6 * i_node, m_num_coords_vel_boundary, 3, m_num_coords_modal) =
            m_floating_frame_F.GetRotMat() * H.block(6 * i_node, m_num_coords_vel_boundary, 3, m_num_coords_modal);

        // bottom-left block
        H_out.block(m_num_coords_vel_boundary, 6 * i_node, m_num_coords_modal, 3) =
            H.block(m_num_coords_vel_boundary, 6 * i_node, m_num_coords_modal, 3) * m_floating_frame_F.GetRotMat().transpose();
    }

    return H_out;
}

// L_W in paper
ChVectorDynamic<> ChCmsAssembly::TransformCorotationalToAbs(const ChVectorDynamic<>& v_F) {
    ChVectorDynamic<> v_W = v_F;
    for (unsigned int r = 0; r < m_num_coords_vel_boundary; r += 6) {
        v_W.segment(r, 3) = m_floating_frame_F.GetRotMat() * v_F.segment(r, 3);
    }

    return v_W;
}

// L_W^T in paper
ChVectorDynamic<> ChCmsAssembly::TransformAbsToCorotational(const ChVectorDynamic<>& v_W) {
    ChVectorDynamic<> v_F = v_W;
    for (unsigned int r = 0; r < m_num_coords_vel_boundary; r += 6) {
        v_F.segment(r, 3) = m_floating_frame_F.GetRotMat().transpose() * v_W.segment(r, 3);
    }

    return v_F;
}

void ChCmsAssembly::GetInitialItemFrame(unsigned int item, ChVector3d& pos_F0, ChMatrix33<>& rot_F0) const {
    ChVector3d pos0(m_full_state_x0.segment(7 * item, 3));
    ChQuaternion<> rot0(m_full_state_x0.segment(7 * item + 3, 4));
    pos_F0 = m_floating_frame_F0.GetRot().RotateBack(pos0 - m_floating_frame_F0.GetPos());
    rot_F0 = ChMatrix33<>(rot0.GetConjugate() * m_floating_frame_F0.GetRot());
}

// Quadratic velocity terms of the inertial forces of the reduced assembly.
//
// They are the projection, with the reduction matrix Psi, of the inertial forces of the full model for the velocities
// that the reduced coordinates give to all its items, in the floating frame F (a Galerkin projection). As for the rest
// of the reduced model, the deformation is small: the change of the inertia with the deformation is left out. With v
// the velocities of the reduced coordinates in F (the translational velocities of the boundary items rotated to F) and
// w the angular velocity of F, expressed in F, they are
//   g = sum_k w_k N_k v - sum_kl w_k w_l C_kl - M_red h_B,
// with the inertia invariants
//   N_k = Psi^T (M E_k + E_k M - J_k) Psi,
//   C_kl = Psi^T (M c_kl + d_kl),
// where M is the full mass matrix in F and, for each item (initial position X0 in F0, rotation matrix A0 from F0 to its
// initial frame, rotational inertia J, the diagonal block of M for its rotations):
// - E_k holds the skew-symmetric matrix of the unit vector e_k in the translational block and that of A0 e_k in the
//   rotational block, and J_k holds that of J A0 e_k in the rotational block;
// - c_kl = e_k x (e_l x X0) in the translational block (centripetal acceleration);
// - d_kl = (A0 e_k) x J (A0 e_l) in the rotational block (gyroscopic torque).
// They give the accelerations of the items due to the rotation of F (Coriolis and centripetal) and the gyroscopic
// torques of their rotational inertia. For each boundary item, h_B holds 2 w x v_t - w x (w x X0) in the translational
// block and (A0 w) x v_r in the rotational block: the part of these accelerations that M_red * dv/dt already contains.
// N_k is skew-symmetric, so the terms bilinear in w and v do no work. A free reduced assembly in rigid motion moves as
// the full model does.
void ChCmsAssembly::ComputeInertiaInvariants(unsigned int first_coord) {
    unsigned int num_items = (m_num_coords_vel_boundary + m_num_coords_vel_internal) / 6;
    unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;
    unsigned int num_new = num_coords_vel_bou_mod - first_coord;

    // velocity rows of the reduction matrix (without the internal Lagrange multipliers), and the columns to process
    auto Psi = m_Psi.topRows(6 * num_items);
    ChMatrixDynamic<> Psi_new = Psi.rightCols(num_new);
    ChMatrixDynamic<> MPsi_new = m_full_M_loc * Psi_new;

    std::vector<ChVector3d> pos_F0(num_items);
    std::vector<ChMatrix33<>> rot_F0(num_items);
    std::vector<ChMatrix33<>> inertia(num_items);
    for (unsigned int i = 0; i < num_items; ++i) {
        GetInitialItemFrame(i, pos_F0[i], rot_F0[i]);
        inertia[i] = m_full_M_loc.block(6 * i + 3, 6 * i + 3, 3, 3).toDense();
    }

    if (first_coord == 0) {
        for (auto& N : m_N_red)
            N.setZero(num_coords_vel_bou_mod, num_coords_vel_bou_mod);
        m_C_red.setZero(num_coords_vel_bou_mod, 9);
    }

    // new columns of N_k, and its new rows by skew symmetry
    for (int k = 0; k < 3; ++k) {
        ChVector3d e_k(0, 0, 0);
        e_k[k] = 1;
        ChMatrixDynamic<> EPsi(6 * num_items, num_new);  // E_k * Psi
        ChMatrixDynamic<> SPsi(6 * num_items, num_new);  // (M E_k + E_k M - J_k) * Psi
        for (unsigned int i = 0; i < num_items; ++i) {
            ChStarMatrix33<> E_t(e_k);
            ChStarMatrix33<> E_r(rot_F0[i] * e_k);
            ChStarMatrix33<> J_k(inertia[i] * (rot_F0[i] * e_k));
            EPsi.middleRows(6 * i, 3) = E_t * Psi_new.middleRows(6 * i, 3);
            EPsi.middleRows(6 * i + 3, 3) = E_r * Psi_new.middleRows(6 * i + 3, 3);
            SPsi.middleRows(6 * i, 3) = E_t * MPsi_new.middleRows(6 * i, 3);
            SPsi.middleRows(6 * i + 3, 3) = E_r * MPsi_new.middleRows(6 * i + 3, 3) - J_k * Psi_new.middleRows(6 * i + 3, 3);
        }
        SPsi += m_full_M_loc * EPsi;

        ChMatrixDynamic<> N_new = Psi.transpose() * SPsi;
        ChMatrixDynamic<> N_corner = N_new.bottomRows(num_new);
        m_N_red[k].rightCols(num_new) = N_new;
        m_N_red[k].bottomRows(num_new) = -N_new.transpose();
        m_N_red[k].bottomRightCorner(num_new, num_new) = 0.5 * (N_corner - N_corner.transpose());
    }

    // new rows of C, whose column 3 k + l is C_kl
    ChMatrixDynamic<> c_full(6 * num_items, 9);
    ChMatrixDynamic<> d_full(6 * num_items, 9);
    c_full.setZero();
    d_full.setZero();
    for (int k = 0; k < 3; ++k) {
        for (int l = 0; l < 3; ++l) {
            ChVector3d e_k(0, 0, 0);
            ChVector3d e_l(0, 0, 0);
            e_k[k] = 1;
            e_l[l] = 1;
            for (unsigned int i = 0; i < num_items; ++i) {
                c_full.block<3, 1>(6 * i, 3 * k + l) = e_k.Cross(e_l.Cross(pos_F0[i])).eigen();
                d_full.block<3, 1>(6 * i + 3, 3 * k + l) = (rot_F0[i] * e_k).Cross(inertia[i] * (rot_F0[i] * e_l)).eigen();
            }
        }
    }
    m_C_red.bottomRows(num_new) = MPsi_new.transpose() * c_full + Psi_new.transpose() * d_full;
}

ChVectorDynamic<> ChCmsAssembly::ComputeQuadraticVelocityTerms(const ChVectorDynamic<>& v_loc) const {
    ChVector3d w_F = m_floating_frame_F.GetAngVelLocal();

    ChVectorDynamic<> h_B(v_loc.size());
    h_B.setZero();
    for (unsigned int i = 0; i < m_num_coords_vel_boundary / 6; ++i) {
        ChVector3d pos_F0;
        ChMatrix33<> rot_F0;
        GetInitialItemFrame(i, pos_F0, rot_F0);
        ChVector3d v_t(v_loc.segment(6 * i, 3));
        ChVector3d v_r(v_loc.segment(6 * i + 3, 3));
        h_B.segment(6 * i, 3) = (2.0 * w_F.Cross(v_t) - w_F.Cross(w_F.Cross(pos_F0))).eigen();
        h_B.segment(6 * i + 3, 3) = (rot_F0 * w_F).Cross(v_r).eigen();
    }

    ChVectorN<double, 9> ww;
    for (int k = 0; k < 3; ++k)
        for (int l = 0; l < 3; ++l)
            ww(3 * k + l) = w_F[k] * w_F[l];

    return w_F.x() * (m_N_red[0] * v_loc) + w_F.y() * (m_N_red[1] * v_loc) + w_F.z() * (m_N_red[2] * v_loc) - m_C_red * ww - m_M_red * h_B;
}

ChMatrixDynamic<> ChCmsAssembly::ComputeQuadraticVelocityJacobian(const ChVectorDynamic<>& v_loc) const {
    auto n = v_loc.size();
    ChVector3d w_F = m_floating_frame_F.GetAngVelLocal();

    // derivatives of h_B with respect to v (at constant w) and to w
    ChMatrixDynamic<> dh_dv(n, n);
    ChMatrixDynamic<> dh_dw(n, 3);
    dh_dv.setZero();
    dh_dw.setZero();
    for (unsigned int i = 0; i < m_num_coords_vel_boundary / 6; ++i) {
        ChVector3d pos_F0;
        ChMatrix33<> rot_F0;
        GetInitialItemFrame(i, pos_F0, rot_F0);
        ChVector3d v_t(v_loc.segment(6 * i, 3));
        ChVector3d v_r(v_loc.segment(6 * i + 3, 3));
        dh_dv.block<3, 3>(6 * i, 6 * i) = 2.0 * ChStarMatrix33<>(w_F);
        dh_dv.block<3, 3>(6 * i + 3, 6 * i + 3) = ChStarMatrix33<>(rot_F0 * w_F);
        // the derivative of w x (w x X0) is (w.X0) I + w X0^T - 2 X0 w^T
        dh_dw.block<3, 3>(6 * i, 0) =
            -2.0 * ChStarMatrix33<>(v_t) - Vdot(w_F, pos_F0) * ChMatrix33<>(1.0) - w_F.eigen() * pos_F0.eigen().transpose() + 2.0 * pos_F0.eigen() * w_F.eigen().transpose();
        dh_dw.block<3, 3>(6 * i + 3, 0) = -ChStarMatrix33<>(v_r) * rot_F0;
    }

    // derivatives of the products w_k w_l (column 3 k + l of C) with respect to w
    ChMatrixNM<double, 9, 3> dww_dw;
    dww_dw.setZero();
    for (int k = 0; k < 3; ++k) {
        for (int l = 0; l < 3; ++l) {
            dww_dw(3 * k + l, k) += w_F[l];
            dww_dw(3 * k + l, l) += w_F[k];
        }
    }

    // derivative of the quadratic velocity terms with respect to w, which depends on v through w = Q_0.bottomRows(3) * v
    ChMatrixDynamic<> dg_dw(n, 3);
    for (int k = 0; k < 3; ++k)
        dg_dw.col(k) = m_N_red[k] * v_loc;
    dg_dw -= m_C_red * dww_dw + m_M_red * dh_dw;

    return w_F.x() * m_N_red[0] + w_F.y() * m_N_red[1] + w_F.z() * m_N_red[2] - m_M_red * dh_dv + dg_dw * m_Q_0.bottomRows(3);
}

void ChCmsAssembly::ComputeModalKRMmatricesGlobal(double Kfactor, double Rfactor, double Mfactor) {
    if (!m_is_model_reduced)
        return;

    // Update the reduced M K R matrices, but only for those blocks affected by the static correction mode
    if (m_num_coords_static_correction) {
        // Update the blocks of reduced mass matrix corresponding to the static correction mode
        m_M_red.block(0, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction) =
            m_MBI_PsiST_MII * m_Psi_Cor;
        m_M_red.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_D.transpose() * m_M_II_loc * m_Psi_Cor;

        m_M_red.block(m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, 0, m_num_coords_static_correction, m_num_coords_vel_boundary) =
            m_M_red.block(0, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction)
                .transpose();  // symmetric block

        m_M_red.block(m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction) =
            m_M_red
                .block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                       m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction)
                .transpose();  // symmetric block

        m_M_red.bottomRightCorner(m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_Cor.transpose() * m_M_II_loc * m_Psi_Cor;
    }

    if (m_num_coords_static_correction) {
        // Update the blocks of reduced stiffness matrix corresponding to the static correction mode
        m_K_red.block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_D.transpose() * m_K_II_loc * m_Psi_Cor;

        m_K_red.block(m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction, m_num_coords_vel_boundary, m_num_coords_static_correction,
                      m_num_coords_modal - m_num_coords_static_correction) =
            m_K_red
                .block(m_num_coords_vel_boundary, m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction,
                       m_num_coords_modal - m_num_coords_static_correction, m_num_coords_static_correction)
                .transpose();  // symmetric block

        m_K_red.bottomRightCorner(m_num_coords_static_correction, m_num_coords_static_correction) = m_Psi_Cor.transpose() * m_K_II_loc * m_Psi_Cor;
    }

    // Update the inertia invariants for the static correction mode
    if (m_num_coords_static_correction)
        ComputeInertiaInvariants(m_num_coords_vel_boundary + m_num_coords_modal - m_num_coords_static_correction);

    // Since we might do not have the information of R_II_loc, we have to neglect the effect of the static correction
    // mode in terms of damping

    m_modal_M.setZero();
    m_modal_K.setZero();
    m_modal_R.setZero();

    // Inertial mass matrix
    if (Mfactor)
        m_modal_M = GetCorotationalTransformation(m_M_red);

    if (m_num_coords_static_correction || !(m_PTKredP.any()))  // avoid duplicate computing if possible
        m_PTKredP = m_P_perp_0.transpose() * m_K_red * m_P_perp_0;

    // material stiffness matrix of reduced modal assembly
    if (Kfactor)
        m_modal_K = GetCorotationalTransformation(m_PTKredP);

    if (m_num_coords_static_correction || !(m_PTRredP.any()))  // avoid duplicate computing if possible
        m_PTRredP = m_P_perp_0.transpose() * m_R_red * m_P_perp_0;

    // material damping matrix of the reduced modal assembly
    if (Rfactor)
        m_modal_R = GetCorotationalTransformation(m_PTRredP);

    unsigned int num_coords_pos_bou_mod = m_num_coords_pos_boundary + m_num_coords_modal;
    unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

    double fooT;
    ChState x_mod;       // =[qB; eta]
    ChStateDelta v_mod;  // =[qB_dt; eta_dt]
    x_mod.setZero(num_coords_pos_bou_mod, nullptr);
    v_mod.setZero(num_coords_vel_bou_mod, nullptr);
    IntStateGather(0, x_mod, 0, v_mod, fooT);

    // geometric stiffness matrix of reduced modal assembly
    if (Kfactor) {
        ChVectorDynamic<> u_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> e_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> edt_locred(num_coords_vel_bou_mod);
        GetLocalDeformations(u_locred, e_locred, edt_locred);

        ChVectorDynamic<> g_loc_alpha(num_coords_vel_bou_mod);
        g_loc_alpha = m_P_perp_0.transpose() * (m_K_red * e_locred);

        ChMatrixDynamic<> V_F1;
        V_F1.setZero(num_coords_vel_bou_mod, 6);
        ChMatrixDynamic<> V_F2;
        V_F2.setZero(num_coords_vel_bou_mod, 6);

        for (unsigned int i_bou = 0; i_bou < m_num_coords_vel_boundary / 6; i_bou++) {
            V_F1.block<3, 3>(6 * i_bou, 3) = ChStarMatrix33<>(g_loc_alpha.segment(6 * i_bou, 3));
            V_F2.block<3, 3>(6 * i_bou, 3) = ChStarMatrix33<>(u_locred.segment(6 * i_bou, 3));
        }
        m_modal_K.noalias() += GetCorotationalTransformation((-V_F1 + m_PTKredP * V_F2) * m_P_F * m_Q_0);
    }

    // Inertial (gyroscopic) damping matrix: the Jacobian of the quadratic velocity terms of the inertial forces with
    // respect to the velocities. Their Jacobian with respect to the positions (inertial stiffness) is left out.
    if (Rfactor)
        m_modal_R.noalias() += GetCorotationalTransformation(ComputeQuadraticVelocityJacobian(TransformAbsToCorotational(v_mod)));
}

void ChCmsAssembly::SetupModalData(unsigned int nmodes_reduction) {
    // modal coordinates are composed of two parts:
    //  - the elastic modal coordinates, \eta
    //  - the static correction mode, \eta_cor
    m_num_coords_modal = nmodes_reduction + m_num_coords_static_correction;

    Setup();

    m_Uloc_I.resize(m_num_coords_vel_internal, 6);
    m_Uloc_I.reserve(m_num_coords_vel_internal * 3);  // n_I/6 nodes, 18 non-zeros for one node
    m_Uloc_I.setZero();

    m_P_F.setZero(6, 6);

    m_Q_0.setZero(6, m_num_coords_vel_boundary + m_num_coords_modal);
    m_P_parallel_0.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_P_perp_0.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_PTKredP.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_PTRredP.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);

    m_M_red.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_K_red.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_R_red.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);

    m_modal_M.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_modal_K.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);
    m_modal_R.setZero(m_num_coords_vel_boundary + m_num_coords_modal, m_num_coords_vel_boundary + m_num_coords_modal);

    if (!m_modal_variables || (m_modal_variables->GetDOF() != m_num_coords_modal)) {
        // Initialize ChVariable object used for modal variables
        m_modal_variables = chrono_types::make_unique<ChVariablesGenericDiagonalMass>(m_num_coords_modal);
        m_modal_variables->GetMassDiagonal().setZero();  // diag. mass not needed, the mass will be defined via m_modal_H_block

        // Initialize the m_modal_H_block, which is a ChKRMBlock referencing all ChVariable items:
        std::vector<ChVariables*> mvars;
        // - for BOUNDARY variables: trick to collect all ChVariable references..
        ChSystemDescriptor temporary_descriptor;
        for (auto& body : bodylist)
            AsPhysicsItem(body)->InjectVariables(temporary_descriptor);
        for (auto& link : linklist)
            link->InjectVariables(temporary_descriptor);
#ifdef CHRONO_FEA
        for (auto& mesh : meshlist)
            mesh->InjectVariables(temporary_descriptor);
#endif
        for (auto& item : otherphysicslist)
            item->InjectVariables(temporary_descriptor);
        mvars = temporary_descriptor.GetVariables();
        // - for the MODAL variables:
        mvars.push_back(m_modal_variables.get());

        // NOTE! Purge the not active variables, so that there is a  1-to-1 mapping
        // between the assembly's matrices m_modal_M, m_modal_K, m_modal_R and the m_modal_H_block.GetMatrix() block.
        // In fact the ChKRMBlock m_modal_H_block could also handle the not active vars, but the m_modal_M, K etc
        // are computed for the active-only variables for simplicity in the HERTING transformation.
        std::vector<ChVariables*> mvars_active;
        for (auto mvar : mvars) {
            if (mvar->IsActive())
                mvars_active.push_back(mvar);
        }

        m_modal_H_block.SetVariables(mvars_active);

        // Initialize vectors to be used with modal coordinates:
        m_modal_q.setZero(m_num_coords_modal);
        m_modal_q_dt.setZero(m_num_coords_modal);
        m_modal_q_dtdt.setZero(m_num_coords_modal);
        m_full_forces_internal.setZero(m_num_coords_vel_internal);
    }
}

void ChCmsAssembly::UpdateInternalState(UpdateFlags update_flags) {
    if (!m_is_model_reduced)
        return;

    unsigned int num_coords_pos_bou_int = m_num_coords_pos_boundary + m_num_coords_pos_internal;
    unsigned int num_coords_vel_bou_int = m_num_coords_vel_boundary + m_num_coords_vel_internal;
    unsigned int num_coords_pos_bou_mod = m_num_coords_pos_boundary + m_num_coords_modal;
    unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

    if (m_Psi.rows() != (num_coords_vel_bou_int + m_num_constr_internal) || m_Psi.cols() != num_coords_vel_bou_mod)
        return;

    double fooT;
    ChState x_mod;       // =[qB; eta]
    ChStateDelta v_mod;  // =[qB_dt; eta_dt]
    x_mod.setZero(num_coords_pos_bou_mod, nullptr);
    v_mod.setZero(num_coords_vel_bou_mod, nullptr);
    IntStateGather(0, x_mod, 0, v_mod, fooT);

    // Update w.r.t. the initial undeformed configuration

    ChVectorDynamic<> u_locred(num_coords_vel_bou_mod);
    ChVectorDynamic<> e_locred(num_coords_vel_bou_mod);
    ChVectorDynamic<> edt_locred(num_coords_vel_bou_mod);
    GetLocalDeformations(u_locred, e_locred, edt_locred);

    // the local deformation of internal bodies and nodes
    ChStateDelta Dx_internal_loc;  // =[delta_qI^bar]
    Dx_internal_loc.setZero(m_num_coords_vel_internal, nullptr);
    Dx_internal_loc.segment(0, m_num_coords_vel_internal) =
        m_Psi_S * e_locred.segment(0, m_num_coords_vel_boundary) + m_Psi_D * e_locred.segment(m_num_coords_vel_boundary, m_num_coords_modal - m_num_coords_static_correction);
    // add the contribution of the static correction mode
    if (m_num_coords_static_correction)
        Dx_internal_loc.segment(0, m_num_coords_vel_internal) += m_Psi_Cor * e_locred.tail(m_num_coords_static_correction);

    // the new configuration of both boundary and internal containers
    ChState assembly_x_new;  // =[qB_new; qI_new]
    assembly_x_new.setZero(num_coords_pos_bou_int, nullptr);
    assembly_x_new.head(m_num_coords_pos_boundary) = x_mod.head(m_num_coords_pos_boundary);

    for (unsigned int i_int = 0; i_int < m_num_coords_vel_internal / 6; i_int++) {
        unsigned int offset = m_num_coords_pos_boundary + 7 * i_int;
        ChVector3d r_IF0 = m_floating_frame_F0.GetRotMat().transpose() * (m_full_state_x0.segment(offset, 3) - m_floating_frame_F0.GetPos().eigen());
        ChVector3d r_I = m_floating_frame_F.GetPos() + m_floating_frame_F.GetRotMat() * (r_IF0 + Dx_internal_loc.segment(6 * i_int, 3));
        assembly_x_new.segment(offset, 3) = r_I.eigen();

        ChQuaternion<> q_delta;
        q_delta.SetFromRotVec(Dx_internal_loc.segment(6 * i_int + 3, 3));
        ChQuaternion<> quat_int0 = m_full_state_x0.segment(offset + 3, 4);
        ChQuaternion<> quat_int = m_floating_frame_F.GetRot() * m_floating_frame_F0.GetRot().GetConjugate() * quat_int0 * q_delta;
        assembly_x_new.segment(offset + 3, 4) = quat_int.eigen();
    }

    // the new velocity of both boundary and internal containers
    ChStateDelta assembly_v_new;  // =[qB_dt; qI_dt]
    assembly_v_new.setZero(num_coords_vel_bou_int, nullptr);
    assembly_v_new.segment(0, m_num_coords_vel_boundary) = v_mod.segment(0, m_num_coords_vel_boundary);
    // recover the velocity of internal nodes
    ChVectorDynamic<> vloc_bou(m_num_coords_vel_boundary);
    for (unsigned int i_node = 0; i_node < m_num_coords_vel_boundary / 6; ++i_node) {
        vloc_bou.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().RotateBack(v_mod.segment(6 * i_node, 3)).eigen();
        vloc_bou.segment(6 * i_node + 3, 3) = v_mod.segment(6 * i_node + 3, 3);
    }
    ChVectorDynamic<> vloc_int = m_Psi_S * vloc_bou + m_Psi_D * v_mod.segment(m_num_coords_vel_boundary, m_num_coords_modal - m_num_coords_static_correction);
    ChVectorDynamic<> vpar_int(m_num_coords_vel_internal);
    for (unsigned int i_node = 0; i_node < m_num_coords_vel_internal / 6; ++i_node) {
        vpar_int.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().Rotate(vloc_int.segment(6 * i_node, 3)).eigen();
        vpar_int.segment(6 * i_node + 3, 3) = vloc_int.segment(6 * i_node + 3, 3);
    }
    assembly_v_new.segment(m_num_coords_vel_boundary, m_num_coords_vel_internal) = vpar_int;
    // add the contribution of the static correction mode
    if (m_num_coords_static_correction) {
        ChVectorDynamic<> vloc_int_static = m_Psi_Cor * v_mod.tail(m_num_coords_static_correction);
        ChVectorDynamic<> vpar_int_static(m_num_coords_vel_internal);
        for (unsigned int i_node = 0; i_node < m_num_coords_vel_internal / 6; ++i_node) {
            vpar_int_static.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().Rotate(vloc_int_static.segment(6 * i_node, 3)).eigen();
            vpar_int_static.segment(6 * i_node + 3, 3) = vloc_int_static.segment(6 * i_node + 3, 3);
        }
        assembly_v_new.segment(m_num_coords_vel_boundary, m_num_coords_vel_internal) += vpar_int_static;
    }

    bool needs_temporary_bou_int = m_is_model_reduced;
    if (needs_temporary_bou_int)
        m_is_model_reduced = false;

    // scatter to internal nodes only and update them
    double T = GetChTime();
    for (auto& body : m_internal_bodies) {
        if (body->IsActive())
            AsPhysicsItem(body)->IntStateScatter(body->GetOffset_x() - offset_x, assembly_x_new, body->GetOffset_w() - offset_w, assembly_v_new, T, update_flags);
        else
            body->Update(T, update_flags);
    }
#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes) {
        ImposeBeamRotation(*mesh, m_floating_frame_F.GetRot() * m_floating_frame_F0.GetRot().GetConjugate());
        mesh->IntStateScatter(mesh->GetOffset_x() - offset_x, assembly_x_new, mesh->GetOffset_w() - offset_w, assembly_v_new, T, update_flags);
    }
#endif
    for (auto& link : m_internal_links) {
        if (link->IsActive())
            link->IntStateScatter(link->GetOffset_x() - offset_x, assembly_x_new, link->GetOffset_w() - offset_w, assembly_v_new, T, update_flags);
        else
            link->Update(T, update_flags);
    }
    for (auto& item : m_internal_other_items) {
        if (item->IsActive())
            item->IntStateScatter(item->GetOffset_x() - offset_x, assembly_x_new, item->GetOffset_w() - offset_w, assembly_v_new, T, update_flags);
    }

    if (needs_temporary_bou_int)
        m_is_model_reduced = true;

    // store the full state for the computation in next time step
    m_full_state_x = assembly_x_new;
}

void ChCmsAssembly::SetFullStateReset() {
    if (m_full_state_x0.rows() != m_num_coords_pos)
        return;

    double fooT = 0;
    ChStateDelta assembly_v;

    assembly_v.setZero(m_num_coords_vel, nullptr);

    IntStateScatter(0, m_full_state_x0, 0, assembly_v, fooT, UpdateFlags::UPDATE_ALL);

    Update(ChTime, UpdateFlags::UPDATE_ALL_NO_VISUAL);
}

//---------------------------------------------------------------------------------------

// Note: removing items from the assembly incurs linear time cost

void ChCmsAssembly::AddInternalBody(std::shared_ptr<ChBody> body) {
    assert(std::find(std::begin(m_internal_bodies), std::end(m_internal_bodies), body) == m_internal_bodies.end());
    assert(body->GetSystem() == nullptr);  // should remove from other system before adding here

    // set system and also add collision models to system
    body->SetSystem(system);
    m_internal_bodies.push_back(body);

    SetInitializationPending();
    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::RemoveInternalBody(std::shared_ptr<ChBody> body) {
    auto itr = std::find(std::begin(m_internal_bodies), std::end(m_internal_bodies), body);
    assert(itr != m_internal_bodies.end());

    m_internal_bodies.erase(itr);
    body->SetSystem(nullptr);

    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::AddInternalLink(std::shared_ptr<ChLinkBase> link) {
    assert(std::find(std::begin(m_internal_links), std::end(m_internal_links), link) == m_internal_links.end());

    link->SetSystem(system);
    m_internal_links.push_back(link);

    SetInitializationPending();
    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::RemoveInternalLink(std::shared_ptr<ChLinkBase> link) {
    auto itr = std::find(std::begin(m_internal_links), std::end(m_internal_links), link);
    assert(itr != m_internal_links.end());

    m_internal_links.erase(itr);
    link->SetSystem(nullptr);

    if (system)
        system->ForceUpdate();
}

#ifdef CHRONO_FEA
void ChCmsAssembly::AddInternalMesh(std::shared_ptr<fea::ChMesh> mesh) {
    assert(std::find(std::begin(m_internal_meshes), std::end(m_internal_meshes), mesh) == m_internal_meshes.end());

    mesh->SetSystem(system);
    m_internal_meshes.push_back(mesh);

    SetInitializationPending();
    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::RemoveInternalMesh(std::shared_ptr<fea::ChMesh> mesh) {
    auto itr = std::find(std::begin(m_internal_meshes), std::end(m_internal_meshes), mesh);
    assert(itr != m_internal_meshes.end());

    m_internal_meshes.erase(itr);
    mesh->SetSystem(nullptr);
    if (m_is_model_reduced)
        ClearBeamRotation(*mesh);

    if (system)
        system->ForceUpdate();
}
#endif

void ChCmsAssembly::AddInternalOtherPhysicsItem(std::shared_ptr<ChPhysicsItem> item) {
    assert(!std::dynamic_pointer_cast<ChBody>(item));
    assert(!std::dynamic_pointer_cast<ChShaft>(item));
    assert(!std::dynamic_pointer_cast<ChLinkBase>(item));
    assert(!std::dynamic_pointer_cast<ChMesh>(item));
    assert(std::find(std::begin(m_internal_other_items), std::end(m_internal_other_items), item) == m_internal_other_items.end());
    assert(item->GetSystem() == nullptr || item->GetSystem() == system);

    // set system and also add collision models to system
    item->SetSystem(system);
    m_internal_other_items.push_back(item);

    SetInitializationPending();
    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::RemoveInternalOtherPhysicsItem(std::shared_ptr<ChPhysicsItem> item) {
    auto itr = std::find(std::begin(m_internal_other_items), std::end(m_internal_other_items), item);
    assert(itr != m_internal_other_items.end());

    m_internal_other_items.erase(itr);
    item->SetSystem(nullptr);

    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::AddInternal(std::shared_ptr<ChPhysicsItem> item) {
    if (auto body = std::dynamic_pointer_cast<ChBody>(item)) {
        AddInternalBody(body);
        return;
    }

    if (auto link = std::dynamic_pointer_cast<ChLinkBase>(item)) {
        AddInternalLink(link);
        return;
    }

#ifdef CHRONO_FEA
    if (auto mesh = std::dynamic_pointer_cast<fea::ChMesh>(item)) {
        AddInternalMesh(mesh);
        return;
    }
#endif

    AddInternalOtherPhysicsItem(item);
}

void ChCmsAssembly::RemoveInternal(std::shared_ptr<ChPhysicsItem> item) {
    if (auto body = std::dynamic_pointer_cast<ChBody>(item)) {
        RemoveInternalBody(body);
        return;
    }

    if (auto link = std::dynamic_pointer_cast<ChLinkBase>(item)) {
        RemoveInternalLink(link);
        return;
    }

#ifdef CHRONO_FEA
    if (auto mesh = std::dynamic_pointer_cast<fea::ChMesh>(item)) {
        RemoveInternalMesh(mesh);
        return;
    }
#endif

    RemoveInternalOtherPhysicsItem(item);
}

void ChCmsAssembly::RemoveAllInternalBodies() {
    for (auto& body : m_internal_bodies) {
        body->SetSystem(nullptr);
    }
    m_internal_bodies.clear();

    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::RemoveAllInternalLinks() {
    for (auto& link : m_internal_links) {
        link->SetSystem(nullptr);
    }
    m_internal_links.clear();

    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::RemoveAllInternalMeshes() {
#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes) {
        mesh->SetSystem(nullptr);
        if (m_is_model_reduced)
            ClearBeamRotation(*mesh);
    }
    m_internal_meshes.clear();
#endif

    if (system)
        system->ForceUpdate();
}

void ChCmsAssembly::RemoveAllInternalOtherPhysicsItems() {
    for (auto& item : m_internal_other_items) {
        item->SetSystem(nullptr);
    }
    m_internal_other_items.clear();

    if (system)
        system->ForceUpdate();
}

const std::vector<std::shared_ptr<ChBody>>& ChCmsAssembly::GetBodies() const {
    if (!system || !system->IsUpdated()) {
        m_all_bodies.resize(bodylist.size() + m_internal_bodies.size());
        for (auto boundary_sel = 0; boundary_sel < bodylist.size(); ++boundary_sel)
            m_all_bodies[boundary_sel] = bodylist[boundary_sel];

        for (auto internal_sel = 0; internal_sel < m_internal_bodies.size(); ++internal_sel)
            m_all_bodies[internal_sel + bodylist.size()] = m_internal_bodies[internal_sel];
    }

    return m_all_bodies;
}

const std::vector<std::shared_ptr<ChLinkBase>>& ChCmsAssembly::GetLinks() const {
    if (!system || !system->IsUpdated()) {
        m_all_links.resize(linklist.size() + m_internal_links.size());
        for (auto boundary_sel = 0; boundary_sel < linklist.size(); ++boundary_sel)
            m_all_links[boundary_sel] = linklist[boundary_sel];

        for (auto internal_sel = 0; internal_sel < m_internal_links.size(); ++internal_sel)
            m_all_links[internal_sel + linklist.size()] = m_internal_links[internal_sel];
    }

    return m_all_links;
}

#ifdef CHRONO_FEA
const std::vector<std::shared_ptr<fea::ChMesh>>& ChCmsAssembly::GetMeshes() const {
    if (!system || !system->IsUpdated()) {
        m_all_meshes.resize(meshlist.size() + m_internal_meshes.size());
        for (auto boundary_sel = 0; boundary_sel < meshlist.size(); ++boundary_sel)
            m_all_meshes[boundary_sel] = meshlist[boundary_sel];

        for (auto internal_sel = 0; internal_sel < m_internal_meshes.size(); ++internal_sel)
            m_all_meshes[internal_sel + meshlist.size()] = m_internal_meshes[internal_sel];
    }

    return m_all_meshes;
}
#endif

const std::vector<std::shared_ptr<ChPhysicsItem>>& ChCmsAssembly::GetOtherPhysicsItems() const {
    if (!system || !system->IsUpdated()) {
        m_all_other_items.resize(otherphysicslist.size() + m_internal_other_items.size());
        for (auto boundary_sel = 0; boundary_sel < otherphysicslist.size(); ++boundary_sel)
            m_all_other_items[boundary_sel] = otherphysicslist[boundary_sel];

        for (auto internal_sel = 0; internal_sel < m_internal_other_items.size(); ++internal_sel)
            m_all_other_items[internal_sel + otherphysicslist.size()] = m_internal_other_items[internal_sel];
    }

    return m_all_other_items;
}

// -----------------------------------------------------------------------------

void ChCmsAssembly::GetSubassemblyMatrices(ChSparseMatrix* K, ChSparseMatrix* R, ChSparseMatrix* M, ChSparseMatrix* Cq) {
    InitializeItems();
    Setup();
    Update(ChTime, UpdateFlags::UPDATE_ALL_NO_VISUAL);

    ChSystemDescriptor temp_descriptor;

    InjectVariables(temp_descriptor);
    InjectKRMMatrices(temp_descriptor);
    InjectConstraints(temp_descriptor);

    if (K) {
        // Load all KRM matrices with the K part only
        LoadKRMMatrices(1.0, 0, 0);
        // For ChVariable objects without a ChKRMBlock, but still with a mass:
        temp_descriptor.SetMassFactor(0.0);

        // Fill system-level K matrix
        ChSparsityPatternLearner spl(temp_descriptor.CountActiveVariables(), temp_descriptor.CountActiveVariables());
        temp_descriptor.PasteMassKRMMatrixInto(spl);
        spl.Apply(*K);
        K->setZeroValues();
        temp_descriptor.PasteMassKRMMatrixInto(*K);
    }

    if (R) {
        // Load all KRM matrices with the R part only
        LoadKRMMatrices(0, 1.0, 0);
        // For ChVariable objects without a ChKRMBlock, but still with a mass:
        temp_descriptor.SetMassFactor(0.0);

        // Fill system-level R matrix
        ChSparsityPatternLearner spl(temp_descriptor.CountActiveVariables(), temp_descriptor.CountActiveVariables());
        temp_descriptor.PasteMassKRMMatrixInto(spl);
        spl.Apply(*R);
        R->setZeroValues();
        temp_descriptor.PasteMassKRMMatrixInto(*R);
    }

    if (M) {
        // Load all KRM matrices with the M part only
        LoadKRMMatrices(0, 0, 1.0);
        // For ChVariable objects without a ChKRMBlock, but still with a mass:
        temp_descriptor.SetMassFactor(1.0);

        // Fill system-level M matrix
        ChSparsityPatternLearner spl(temp_descriptor.CountActiveVariables(), temp_descriptor.CountActiveVariables());
        temp_descriptor.PasteMassKRMMatrixInto(spl);
        spl.Apply(*M);
        M->setZeroValues();
        temp_descriptor.PasteMassKRMMatrixInto(*M);
    }

    if (Cq) {
        // Load all Jacobian matrices
        LoadConstraintJacobians();

        // Fill system-level R matrix
        ChSparsityPatternLearner spl(temp_descriptor.CountActiveConstraints(), temp_descriptor.CountActiveVariables());
        temp_descriptor.PasteConstraintsJacobianMatrixInto(spl);
        spl.Apply(*Cq);
        Cq->setZeroValues();
        temp_descriptor.PasteConstraintsJacobianMatrixInto(*Cq);
    }
}

void ChCmsAssembly::WriteSubassemblyMatrices(bool save_M, bool save_K, bool save_R, bool save_Cq, const std::string& path, bool one_indexed) {
    ChSparseMatrix K, R, M, Cq;
    GetSubassemblyMatrices(save_K ? &K : nullptr, save_R ? &R : nullptr, save_M ? &M : nullptr, save_Cq ? &Cq : nullptr);

    if (save_M) {
        std::ofstream file_M(path + "_M.dat");
        file_M << std::setprecision(12) << std::scientific;
        StreamOut(M, file_M, one_indexed);
    }
    if (save_K) {
        std::ofstream file_K(path + "_K.dat");
        file_K << std::setprecision(12) << std::scientific;
        StreamOut(K, file_K, one_indexed);
    }
    if (save_R) {
        std::ofstream file_R(path + "_R.dat");
        file_R << std::setprecision(12) << std::scientific;
        StreamOut(R, file_R, one_indexed);
    }
    if (save_Cq) {
        std::ofstream file_Cq(path + "_Cq.dat");
        file_Cq << std::setprecision(12) << std::scientific;
        StreamOut(Cq, file_Cq, one_indexed);
    }
}

// -----------------------------------------------------------------------------

void ChCmsAssembly::SetSystem(ChSystem* m_system) {
    ChAssembly::SetSystem(m_system);  // parent

    for (auto& body : m_internal_bodies) {
        body->SetSystem(m_system);
    }
    for (auto& link : m_internal_links) {
        link->SetSystem(m_system);
    }
#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes) {
        mesh->SetSystem(m_system);
    }
#endif
    for (auto& item : m_internal_other_items) {
        item->SetSystem(m_system);
    }
}

void ChCmsAssembly::SyncCollisionModels() {
    ChAssembly::SyncCollisionModels();  // parent

    for (auto& body : m_internal_bodies) {
        body->SyncCollisionModels();
    }
    for (auto& link : m_internal_links) {
        link->SyncCollisionModels();
    }
#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes) {
        mesh->SyncCollisionModels();
    }
#endif
    for (auto& item : m_internal_other_items) {
        item->SyncCollisionModels();
    }
}

// -----------------------------------------------------------------------------
// UPDATING ROUTINES

void ChCmsAssembly::InitializeChildren(InitPhase phase) {
    ChAssembly::InitializeChildren(phase);  // parent

    for (auto& body : m_internal_bodies) {
        body->InitializePhase(phase);
    }
    for (auto& link : m_internal_links) {
        link->InitializePhase(phase);
    }
#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes) {
        mesh->InitializePhase(phase);
    }
#endif
    for (auto& item : m_internal_other_items) {
        item->InitializePhase(phase);
    }
}

void ChCmsAssembly::ResetInitialization() {
    ChAssembly::ResetInitialization();  // parent

    for (auto& body : m_internal_bodies) {
        body->ResetInitialization();
    }
    for (auto& link : m_internal_links) {
        link->ResetInitialization();
    }
#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes) {
        mesh->ResetInitialization();
    }
#endif
    for (auto& item : m_internal_other_items) {
        item->ResetInitialization();
    }
}

void ChCmsAssembly::CollectItems(std::vector<ChPhysicsItem*>& items) const {
    ChAssembly::CollectItems(items);  // parent

    for (const auto& body : m_internal_bodies)
        items.push_back(body.get());
    for (const auto& link : m_internal_links)
        items.push_back(link.get());
#ifdef CHRONO_FEA
    for (const auto& mesh : m_internal_meshes)
        items.push_back(mesh.get());
#endif
    for (const auto& item : m_internal_other_items)
        items.push_back(item.get());
}

bool ChCmsAssembly::SupportsCheckpoint() const {
    return !m_is_model_reduced && ChAssembly::SupportsCheckpoint();
}

void ChCmsAssembly::InitializeItems() {
    InitializePhase(InitPhase::STRUCTURE);
    InitializePhase(InitPhase::STATE);
}

// Count all bodies, links, meshes, and other physics items.
// Set counters (DOF, num constraints, etc) and offsets.
void ChCmsAssembly::Setup() {
    ChAssembly::Setup();  // parent

    m_num_bodies_boundary = m_num_bodies_active;
    m_num_links_boundary = m_num_links_active;
    m_num_meshes_boundary = m_num_meshes;
    m_num_otherphysicsitems_boundary = m_num_otherphysicsitems_active;
    m_num_coords_pos_boundary = m_num_coords_pos;
    m_num_coords_vel_boundary = m_num_coords_vel;
    m_num_constr_boundary = m_num_constr;
    m_num_constr_bil_boundary = m_num_constr_bil;
    m_num_constr_uni_boundary = m_num_constr_uni;

    m_num_bodies_internal = 0;
    m_num_links_internal = 0;
    m_num_meshes_internal = 0;
    m_num_otherphysicsitems_internal = 0;
    m_num_coords_pos_internal = 0;
    m_num_coords_vel_internal = 0;
    m_num_constr_internal = 0;
    m_num_constr_bil_internal = 0;
    m_num_constr_uni_internal = 0;

    // For the "internal" items:
    //

    unsigned int offset_x_for_internals = offset_x + m_num_coords_pos_boundary;
    unsigned int offset_w_for_internals = offset_w + m_num_coords_vel_boundary;
    unsigned int offset_L_for_internals = offset_L + m_num_constr_boundary;

    for (auto& body : m_internal_bodies) {
        if (body->IsFixed()) {
            // a fixed body has no internal coordinates
        } else if (body->IsSleeping()) {
            // a sleeping body has no internal coordinates
        } else {
            m_num_bodies_internal++;

            body->SetOffset_x(offset_x_for_internals + m_num_coords_pos_internal);
            body->SetOffset_w(offset_w_for_internals + m_num_coords_vel_internal);
            body->SetOffset_L(offset_L_for_internals + m_num_constr_internal);

            body->Setup();  // currently, no-op

            m_num_coords_pos_internal += body->GetNumCoordsPosLevel();
            m_num_coords_vel_internal += body->GetNumCoordsVelLevel();
            m_num_constr_internal += body->GetNumConstraints();  // not really needed since ChBody introduces no constraints
        }
    }

    for (auto& link : m_internal_links) {
        if (link->IsActive()) {
            m_num_links_internal++;

            link->SetOffset_x(offset_x_for_internals + m_num_coords_pos_internal);
            link->SetOffset_w(offset_w_for_internals + m_num_coords_vel_internal);
            link->SetOffset_L(offset_L_for_internals + m_num_constr_internal);

            link->Setup();  // compute DOFs etc. and sets the offsets also in child items, if any

            m_num_coords_pos_internal += link->GetNumCoordsPosLevel();
            m_num_coords_vel_internal += link->GetNumCoordsVelLevel();
            m_num_constr_internal += link->GetNumConstraints();
            m_num_constr_bil_internal += link->GetNumConstraintsBilateral();
            m_num_constr_uni_internal += link->GetNumConstraintsUnilateral();
        }
    }

#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes) {
        m_num_meshes_internal++;

        mesh->SetOffset_x(offset_x_for_internals + m_num_coords_pos_internal);
        mesh->SetOffset_w(offset_w_for_internals + m_num_coords_vel_internal);
        mesh->SetOffset_L(offset_L_for_internals + m_num_constr_internal);

        mesh->Setup();  // compute DOFs and iteratively call Setup for child items

        m_num_coords_pos_internal += mesh->GetNumCoordsPosLevel();
        m_num_coords_vel_internal += mesh->GetNumCoordsVelLevel();
        m_num_constr_internal += mesh->GetNumConstraints();
        m_num_constr_bil_internal += mesh->GetNumConstraintsBilateral();
        m_num_constr_uni_internal += mesh->GetNumConstraintsUnilateral();
    }
#endif

    for (auto& item : m_internal_other_items) {
        m_num_otherphysicsitems_internal++;

        item->SetOffset_x(offset_x_for_internals + m_num_coords_pos_internal);
        item->SetOffset_w(offset_w_for_internals + m_num_coords_vel_internal);
        item->SetOffset_L(offset_L_for_internals + m_num_constr_internal);

        item->Setup();

        m_num_coords_pos_internal += item->GetNumCoordsPosLevel();
        m_num_coords_vel_internal += item->GetNumCoordsVelLevel();
        m_num_constr_internal += item->GetNumConstraints();
        m_num_constr_bil_internal += item->GetNumConstraintsBilateral();
        m_num_constr_uni_internal += item->GetNumConstraintsUnilateral();
    }

    m_full_forces_internal.setZero(m_num_coords_vel_internal);

    // For the modal part:
    //

    // (nothing to count)

    // For the entire assembly:
    //

    if (!m_is_model_reduced) {
        m_num_coords_pos = m_num_coords_pos_boundary + m_num_coords_pos_internal;
        m_num_coords_vel = m_num_coords_vel_boundary + m_num_coords_vel_internal;
        m_num_constr = m_num_constr_boundary + m_num_constr_internal;
        m_num_constr_bil = m_num_constr_bil_boundary + m_num_constr_bil_internal;
        m_num_constr_uni = m_num_constr_uni_boundary + m_num_constr_uni_internal;
        m_num_bodies_active += m_num_bodies_internal;
        m_num_links_active += m_num_links_internal;
        m_num_meshes += m_num_meshes_internal;
        m_num_otherphysicsitems_active += m_num_otherphysicsitems_internal;
    } else {
        m_num_coords_pos = m_num_coords_pos_boundary + m_num_coords_modal;
        m_num_coords_vel = m_num_coords_vel_boundary + m_num_coords_modal;
        m_num_constr = m_num_constr_boundary;
        m_num_constr_bil = m_num_constr_bil_boundary;
        m_num_constr_uni = m_num_constr_uni_boundary;
    }
}

void ChCmsAssembly::Initialize() {
    if (m_is_initialized)
        return;

    // fetch the initial state of assembly, full not reduced, as an initialization
    // TODO: shall we temporary unset m_is_model_reduced so to retrieve the full state in any case?
    double fooT;
    m_full_state_x0.setZero(m_num_coords_pos, nullptr);
    ChStateDelta full_assembly_v;
    full_assembly_v.setZero(m_num_coords_vel, nullptr);
    IntStateGather(0, m_full_state_x0, 0, full_assembly_v, fooT);

    // also initialize m_full_state_x
    m_full_state_x = m_full_state_x0;

    // the floating frame F is initialized at COG in the initial configuration
    ComputeMassCenterFrame();

    m_floating_frame_F = m_cog_frame;

    // store the initial floating frame of reference F0 in the initial configuration
    m_floating_frame_F0 = m_floating_frame_F;

    m_res_CF.setZero(6);

    m_is_initialized = true;
}

// Update all physical items (bodies, links, meshes, etc), including their auxiliary variables.
// Updates all forces (automatic, as children of bodies)
// Updates all markers (automatic, as children of bodies).
void ChCmsAssembly::Update(double time, UpdateFlags update_flags) {
    ChAssembly::Update(time, update_flags);

    if (m_is_model_reduced) {
        // If in modal reduced state, the internal parts would not be updated (actually, these could even be
        // removed) However one still might want to see the internal nodes "moving" during animations.
        if (m_internal_nodes_update)
            UpdateInternalState(update_flags);

        // always update the floating frame F if possible, to improve the numerical accuracy and stability
        UpdateFloatingFrameOfReference();
        //// NOTE: do not switch these to range for loops (may want to use OMP for)

    } else {
        for (unsigned int ip = 0; ip < m_internal_bodies.size(); ++ip) {
            m_internal_bodies[ip]->Update(time, update_flags);
        }
#ifdef CHRONO_FEA
        for (unsigned int ip = 0; ip < m_internal_meshes.size(); ++ip) {
            m_internal_meshes[ip]->Update(time, update_flags);
        }
#endif
        for (unsigned int ip = 0; ip < m_internal_other_items.size(); ++ip) {
            m_internal_other_items[ip]->Update(time, update_flags);
        }
        for (unsigned int ip = 0; ip < m_internal_links.size(); ++ip) {
            m_internal_links[ip]->Update(time, update_flags);
        }
    }
}

void ChCmsAssembly::ForceToRest() {
    ChAssembly::ForceToRest();  // parent

    if (m_is_model_reduced) {
        m_modal_q_dt.setZero(m_num_coords_modal);
        m_modal_q_dtdt.setZero(m_num_coords_modal);
    } else {
        for (auto& body : m_internal_bodies) {
            body->ForceToRest();
        }
        for (auto& link : m_internal_links) {
            link->ForceToRest();
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->ForceToRest();
        }
#endif
        for (auto& item : m_internal_other_items) {
            item->ForceToRest();
        }
    }
}

void ChCmsAssembly::GetLocalDeformations(ChVectorDynamic<>& u_locred, ChVectorDynamic<>& e_locred, ChVectorDynamic<>& edt_locred) {
    if (!m_is_model_reduced)
        return;

    unsigned int num_coords_pos_bou_mod = m_num_coords_pos_boundary + m_num_coords_modal;
    unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

    u_locred.setZero(num_coords_vel_bou_mod);    // =u_locred =P_W^T*[\delta qB; \delta eta]
    e_locred.setZero(num_coords_vel_bou_mod);    // =e_locred =[qB^bar; eta]
    edt_locred.setZero(num_coords_vel_bou_mod);  // =edt_locred =[qB^bar_dt; eta_dt]

    // fetch the state snapshot (modal reduced)
    double fooT;
    ChState x_mod;       // =[qB; eta]
    ChStateDelta v_mod;  // =[qB_dt; eta_dt]
    x_mod.setZero(num_coords_pos_bou_mod, nullptr);
    v_mod.setZero(num_coords_vel_bou_mod, nullptr);
    IntStateGather(0, x_mod, 0, v_mod, fooT);

    u_locred.tail(m_num_coords_modal) = x_mod.segment(m_num_coords_pos_boundary, m_num_coords_modal);
    for (unsigned int i_bou = 0; i_bou < m_num_coords_vel_boundary / 6; i_bou++) {
        // Computed with respect to the initial configuration
        u_locred.segment(6 * i_bou, 3) =
            m_floating_frame_F.GetRot().RotateBack(x_mod.segment(7 * i_bou, 3)).eigen() - m_floating_frame_F0.GetRot().RotateBack(m_full_state_x0.segment(7 * i_bou, 3)).eigen();

        ChQuaternion<> q_F0 = m_floating_frame_F0.GetRot();
        ChQuaternion<> q_F = m_floating_frame_F.GetRot();
        ChQuaternion<> q_B0 = m_full_state_x0.segment(7 * i_bou + 3, 4);
        ChQuaternion<> q_B = x_mod.segment(7 * i_bou + 3, 4);
        ChQuaternion<> rel_q = q_B0.GetConjugate() * q_F0 * q_F.GetConjugate() * q_B;

        double delta_rot_angle;
        ChVector3d delta_rot_dir;
        rel_q.GetAngleAxis(delta_rot_angle, delta_rot_dir);
        u_locred.segment(6 * i_bou + 3, 3) = delta_rot_angle * delta_rot_dir.eigen();
    }

    // local elastic displacement
    e_locred.tail(m_num_coords_modal) = x_mod.segment(m_num_coords_pos_boundary, m_num_coords_modal);
    for (unsigned int i_bou = 0; i_bou < m_num_coords_vel_boundary / 6; i_bou++) {
        ChVector3d r_B = x_mod.segment(7 * i_bou, 3);
        ChVector3d r_BF_0 = m_floating_frame_F0.GetRot().RotateBack((m_full_state_x0.segment(7 * i_bou, 3) - m_floating_frame_F0.GetPos().eigen()));
        e_locred.segment(6 * i_bou, 3) = (m_floating_frame_F.GetRot().RotateBack((r_B - m_floating_frame_F.GetPos())) - r_BF_0).eigen();

        ChQuaternion<> quat_bou = x_mod.segment(7 * i_bou + 3, 4);
        ChQuaternion<> quat_bou0 = m_full_state_x0.segment(7 * i_bou + 3, 4);
        ChQuaternion<> q_delta = quat_bou0.GetConjugate() * m_floating_frame_F0.GetRot() * m_floating_frame_F.GetRot().GetConjugate() * quat_bou;

        double delta_rot_angle;
        ChVector3d delta_rot_dir;
        q_delta.GetAngleAxis(delta_rot_angle, delta_rot_dir);
        e_locred.segment(6 * i_bou + 3, 3) = delta_rot_angle * delta_rot_dir.eigen();
    }

    // local elastic velocity
    edt_locred.tail(m_num_coords_modal) = v_mod.segment(m_num_coords_vel_boundary, m_num_coords_modal);
    for (unsigned int i_bou = 0; i_bou < m_num_coords_vel_boundary / 6; i_bou++) {
        ChVector3d r_B = x_mod.segment(7 * i_bou, 3);
        ChVector3d v_B = v_mod.segment(6 * i_bou, 3);
        ChVector3d r_BF_loc = m_floating_frame_F.GetRot().RotateBack(r_B - m_floating_frame_F.GetPos());
        edt_locred.segment(6 * i_bou, 3) =
            (m_floating_frame_F.GetRot().RotateBack(v_B - m_floating_frame_F.GetPosDt()) + ChStarMatrix33(r_BF_loc) * m_floating_frame_F.GetAngVelLocal()).eigen();

        ChVector3d wloc_B = v_mod.segment(6 * i_bou + 3, 3);
        ChQuaternion<> quat_bou = x_mod.segment(7 * i_bou + 3, 4);
        edt_locred.segment(6 * i_bou + 3, 3) = (wloc_B - quat_bou.RotateBack(m_floating_frame_F.GetAngVelParent())).eigen();
    }

    //// DEVELOPER NOTES
    // Do not try to do the following since it causes instabilities:
    // local elastic displacement
    // e_locred = m_P_perp_0 * u_locred;

    // local elastic velocity
    // edt_locred = m_P_perp_0 * (P_W.transpose() * v_mod);
}

void ChCmsAssembly::IntStateGather(const unsigned int off_x, ChState& x, const unsigned int off_v, ChStateDelta& v, double& T) {
    ChAssembly::IntStateGather(off_x, x, off_v, v, T);  // parent

    unsigned int displ_x = off_x - offset_x;
    unsigned int displ_v = off_v - offset_w;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntStateGather(displ_x + body->GetOffset_x(), x, displ_v + body->GetOffset_w(), v, T);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateGather(displ_x + link->GetOffset_x(), x, displ_v + link->GetOffset_w(), v, T);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateGather(displ_x + mesh->GetOffset_x(), x, displ_v + mesh->GetOffset_w(), v, T);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateGather(displ_x + item->GetOffset_x(), x, displ_v + item->GetOffset_w(), v, T);
        }
    } else {
        x.segment(off_x + m_num_coords_pos_boundary, m_num_coords_modal) = m_modal_q;
        v.segment(off_v + m_num_coords_vel_boundary, m_num_coords_modal) = m_modal_q_dt;

        T = GetChTime();
    }
}

void ChCmsAssembly::IntStateScatter(const unsigned int off_x, const ChState& x, const unsigned int off_v, const ChStateDelta& v, const double T, UpdateFlags update_flags) {
    ChAssembly::IntStateScatter(off_x, x, off_v, v, T, update_flags);  // parent

    unsigned int displ_x = off_x - offset_x;
    unsigned int displ_v = off_v - offset_w;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntStateScatter(displ_x + body->GetOffset_x(), x, displ_v + body->GetOffset_w(), v, T, update_flags);
            else
                body->Update(T, update_flags);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateScatter(displ_x + mesh->GetOffset_x(), x, displ_v + mesh->GetOffset_w(), v, T, update_flags);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateScatter(displ_x + item->GetOffset_x(), x, displ_v + item->GetOffset_w(), v, T, update_flags);
            else
                item->Update(T, update_flags);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateScatter(displ_x + link->GetOffset_x(), x, displ_v + link->GetOffset_w(), v, T, update_flags);
            else
                link->Update(T, update_flags);
        }
    } else {
        m_modal_q = x.segment(off_x + m_num_coords_pos_boundary, m_num_coords_modal);
        m_modal_q_dt = v.segment(off_v + m_num_coords_vel_boundary, m_num_coords_modal);

        // Update:
        Update(T, update_flags);
    }

    SetChTime(T);
}

void ChCmsAssembly::IntStateGatherAcceleration(const unsigned int off_a, ChStateDelta& a) {
    ChAssembly::IntStateGatherAcceleration(off_a, a);  // parent

    unsigned int displ_a = off_a - offset_w;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntStateGatherAcceleration(displ_a + body->GetOffset_w(), a);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateGatherAcceleration(displ_a + link->GetOffset_w(), a);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateGatherAcceleration(displ_a + mesh->GetOffset_w(), a);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateGatherAcceleration(displ_a + item->GetOffset_w(), a);
        }
    } else {
        a.segment(off_a + m_num_coords_vel_boundary, m_num_coords_modal) = m_modal_q_dtdt;
    }
}

// From state derivative (acceleration) to system, sometimes might be needed
void ChCmsAssembly::IntStateScatterAcceleration(const unsigned int off_a, const ChStateDelta& a) {
    ChAssembly::IntStateScatterAcceleration(off_a, a);  // parent

    unsigned int displ_a = off_a - offset_w;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntStateScatterAcceleration(displ_a + body->GetOffset_w(), a);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateScatterAcceleration(displ_a + mesh->GetOffset_w(), a);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateScatterAcceleration(displ_a + item->GetOffset_w(), a);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateScatterAcceleration(displ_a + link->GetOffset_w(), a);
        }
    } else {
        // Todo: shall we also update the acceleration of internal nodes if m_internal_nodes_update==true ?
        // The algorithm is similar as the recovery of the internal velocity.

        m_modal_q_dtdt = a.segment(off_a + m_num_coords_vel_boundary, m_num_coords_modal);
    }
}

// From system to reaction forces (last computed) - some timestepper might need this
void ChCmsAssembly::IntStateGatherReactions(const unsigned int off_L, ChVectorDynamic<>& L) {
    ChAssembly::IntStateGatherReactions(off_L, L);  // parent

    unsigned int displ_L = off_L - offset_L;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                body->IntStateGatherReactions(displ_L + body->GetOffset_L(), L);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateGatherReactions(displ_L + link->GetOffset_L(), L);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateGatherReactions(displ_L + mesh->GetOffset_L(), L);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateGatherReactions(displ_L + item->GetOffset_L(), L);
        }
    } else {
        // there is no internal Lagrange multiplier in the reduced state
    }
}

// From reaction forces to system, ex. store last computed reactions in ChLinkBase objects for plotting etc.
void ChCmsAssembly::IntStateScatterReactions(const unsigned int off_L, const ChVectorDynamic<>& L) {
    ChAssembly::IntStateScatterReactions(off_L, L);  // parent

    if (!m_is_model_reduced) {
        unsigned int displ_L = off_L - offset_L;

        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                body->IntStateScatterReactions(displ_L + body->GetOffset_L(), L);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateScatterReactions(displ_L + mesh->GetOffset_L(), L);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateScatterReactions(displ_L + item->GetOffset_L(), L);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateScatterReactions(displ_L + link->GetOffset_L(), L);
        }
    } else if (m_internal_nodes_update && m_num_constr_internal) {
        unsigned int num_coords_vel_bou_int = m_num_coords_vel_boundary + m_num_coords_vel_internal;
        unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

        if (m_Psi.rows() != (num_coords_vel_bou_int + m_num_constr_internal) || m_Psi.cols() != num_coords_vel_bou_mod)
            return;

        ChVectorDynamic<> u_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> e_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> edt_locred(num_coords_vel_bou_mod);
        GetLocalDeformations(u_locred, e_locred, edt_locred);

        // the new Lagrange multipliers of internal constraints
        ChVectorDynamic<> Lambda_internal(m_num_constr_internal);  // =[Lambda_I]
        Lambda_internal = m_Psi_S_LambdaI * e_locred.segment(0, m_num_coords_vel_boundary) +
                          m_Psi_D_LambdaI * e_locred.segment(m_num_coords_vel_boundary, m_num_coords_modal - m_num_coords_static_correction);
        if (m_num_coords_static_correction)
            Lambda_internal += m_Psi_Cor_LambdaI * e_locred.tail(m_num_coords_static_correction);

        // flip the sign, and scale back
        Lambda_internal *= -m_scaling_factor_CqI;

        bool needs_temporary_bou_int = m_is_model_reduced;
        if (needs_temporary_bou_int)
            m_is_model_reduced = false;

        // scatter the Lagrange multipliers for the internal links and update them
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                body->IntStateScatterReactions(body->GetOffset_L() - offset_L - m_num_constr_boundary, Lambda_internal);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateScatterReactions(mesh->GetOffset_L() - offset_L - m_num_constr_boundary, Lambda_internal);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateScatterReactions(item->GetOffset_L() - offset_L - m_num_constr_boundary, Lambda_internal);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateScatterReactions(link->GetOffset_L() - offset_L - m_num_constr_boundary, Lambda_internal);
        }

        if (needs_temporary_bou_int)
            m_is_model_reduced = true;
    }
}

void ChCmsAssembly::IntStateIncrement(const unsigned int off_x, ChState& x_new, const ChState& x, const unsigned int off_v, const ChStateDelta& Dv) {
    ChAssembly::IntStateIncrement(off_x, x_new, x, off_v, Dv);  // parent

    if (!m_is_model_reduced) {
        unsigned int displ_x = off_x - offset_x;
        unsigned int displ_v = off_v - offset_w;

        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntStateIncrement(displ_x + body->GetOffset_x(), x_new, x, displ_v + body->GetOffset_w(), Dv);
        }

        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateIncrement(displ_x + link->GetOffset_x(), x_new, x, displ_v + link->GetOffset_w(), Dv);
        }

#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateIncrement(displ_x + mesh->GetOffset_x(), x_new, x, displ_v + mesh->GetOffset_w(), Dv);
        }
#endif

        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateIncrement(displ_x + item->GetOffset_x(), x_new, x, displ_v + item->GetOffset_w(), Dv);
        }
    } else {
        x_new.segment(off_x + m_num_coords_pos_boundary, m_num_coords_modal) =
            x.segment(off_x + m_num_coords_pos_boundary, m_num_coords_modal) + Dv.segment(off_v + m_num_coords_vel_boundary, m_num_coords_modal);
    }
}

void ChCmsAssembly::IntStateGetIncrement(const unsigned int off_x, const ChState& x_new, const ChState& x, const unsigned int off_v, ChStateDelta& Dv) {
    ChAssembly::IntStateGetIncrement(off_x, x_new, x, off_v, Dv);  // parent

    unsigned int displ_x = off_x - offset_x;
    unsigned int displ_v = off_v - offset_w;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntStateGetIncrement(displ_x + body->GetOffset_x(), x_new, x, displ_v + body->GetOffset_w(), Dv);
        }

        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntStateGetIncrement(displ_x + link->GetOffset_x(), x_new, x, displ_v + link->GetOffset_w(), Dv);
        }

#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntStateGetIncrement(displ_x + mesh->GetOffset_x(), x_new, x, displ_v + mesh->GetOffset_w(), Dv);
        }
#endif

        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntStateGetIncrement(displ_x + item->GetOffset_x(), x_new, x, displ_v + item->GetOffset_w(), Dv);
        }
    } else {
        Dv.segment(off_v + m_num_coords_vel_boundary, m_num_coords_modal) =
            x_new.segment(off_x + m_num_coords_pos_boundary, m_num_coords_modal) - x.segment(off_x + m_num_coords_pos_boundary, m_num_coords_modal);
    }
}

void ChCmsAssembly::IntLoadResidual_F(const unsigned int off,  // offset in R residual
                                      ChVectorDynamic<>& R,    // result: the R residual, R += c*F
                                      const double c           // a scaling factor
) {
    ChAssembly::IntLoadResidual_F(off, R, c);  // parent, takes care of boundary elements

    unsigned int displ_v = off - offset_w;

    if (!m_is_model_reduced) {
        // takes care of internal elements
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntLoadResidual_F(displ_v + body->GetOffset_w(), R, c);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntLoadResidual_F(displ_v + link->GetOffset_w(), R, c);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntLoadResidual_F(displ_v + mesh->GetOffset_w(), R, c);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntLoadResidual_F(displ_v + item->GetOffset_w(), R, c);
        }

    } else {
        unsigned int num_coords_pos_bou_mod = m_num_coords_pos_boundary + m_num_coords_modal;
        unsigned int num_coords_vel_bou_mod = m_num_coords_vel_boundary + m_num_coords_modal;

        // 1. add elastic forces from current modal deformations
        ChVectorDynamic<> u_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> e_locred(num_coords_vel_bou_mod);
        ChVectorDynamic<> edt_locred(num_coords_vel_bou_mod);
        GetLocalDeformations(u_locred, e_locred, edt_locred);

        ChVectorDynamic<> f_mod_loc = m_P_perp_0.transpose() * (m_K_red * e_locred + m_R_red * edt_locred);
        ChVectorDynamic<> f_mod(num_coords_vel_bou_mod);
        f_mod.tail(m_num_coords_modal) = f_mod_loc.tail(m_num_coords_modal);
        for (unsigned int i_node = 0; i_node < m_num_coords_vel_boundary / 6; ++i_node) {
            f_mod.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().Rotate(f_mod_loc.segment(6 * i_node, 3)).eigen();
            f_mod.segment(6 * i_node + 3, 3) = f_mod_loc.segment(6 * i_node + 3, 3);
        }
        // note: - sign
        R.segment(off, m_num_coords_vel_boundary + m_num_coords_modal) -= c * f_mod;

        // 2. add the quadratic velocity terms of the inertial forces (see ComputeInertiaInvariants)
        {
            double fooT;
            ChState x_mod;       // =[qB; eta]
            ChStateDelta v_mod;  // =[qB_dt; eta_dt]
            x_mod.setZero(num_coords_pos_bou_mod, nullptr);
            v_mod.setZero(num_coords_vel_bou_mod, nullptr);
            IntStateGather(0, x_mod, 0, v_mod, fooT);

            ChVectorDynamic<> g_quadvel = TransformCorotationalToAbs(ComputeQuadraticVelocityTerms(TransformAbsToCorotational(v_mod)));

            // note: - sign
            R.segment(off, m_num_coords_vel_boundary + m_num_coords_modal) -= c * g_quadvel;
        }

        // 3. update the external forces imposed on the internal items.
        // Each internal item loads its own applied loads (without gravity and gyroscopic terms, which are accounted
        // for separately) at its offset relative to the start of the internal coordinates.
        {
            m_full_forces_internal.setZero(m_num_coords_vel_internal);
            unsigned int offset_internal = offset_w + m_num_coords_vel_boundary;

            std::unordered_map<ChBody*, unsigned int> body_to_offset;

            for (auto& body : m_internal_bodies) {
                if (body->IsActive()) {
                    body_to_offset[body.get()] = body->GetOffset_w() - offset_internal;
                    AsPhysicsItem(body)->IntLoadResidual_F_applied(body->GetOffset_w() - offset_internal, m_full_forces_internal, 1.0);
                }
            }
            for (auto& link : m_internal_links) {
                if (link->IsActive())
                    link->IntLoadResidual_F_applied(link->GetOffset_w() - offset_internal, m_full_forces_internal, 1.0);
            }
#ifdef CHRONO_FEA
            for (auto& mesh : m_internal_meshes) {
                mesh->IntLoadResidual_F_applied(mesh->GetOffset_w() - offset_internal, m_full_forces_internal, 1.0);
            }
#endif
            for (auto& item : m_internal_other_items) {
                if (item->IsActive())
                    item->IntLoadResidual_F_applied(item->GetOffset_w() - offset_internal, m_full_forces_internal, 1.0);
            }

            for (unsigned int ip = 0; ip < m_internal_other_items.size(); ++ip) {
                const auto& physicsitem = m_internal_other_items[ip];
                if (auto loadcontainer = std::dynamic_pointer_cast<ChLoadContainer>(physicsitem)) {
                    // Note that we cannot directly use loadcontainer->LoadIntLoadResidual_F(0, global_forces, 1.0)
                    // because it may scatter forces to connected bodies, nodes etc. whose offsets are still referred to the full system.
                    // Moreover, some stiff loads generate tangent stiffness matrices, and if so, the modal assembly already
                    // computes a corresponding reduced force vector as "K * local deformations", so adding forces also here would be redundant.
                    // Anyway, we can handle at least NON-stiff loads on a per-case basis:
                    for (auto& load : loadcontainer->GetLoadList()) {
                        if (!load->IsStiff()) {
                            if (auto bload = std::dynamic_pointer_cast<ChLoadBodyForce>(load)) {
                                bload->ComputeQ(nullptr, nullptr);
                                auto body = std::dynamic_pointer_cast<ChBody>(bload->loadable);
                                auto boffset = body_to_offset.find(body.get());
                                if (boffset != body_to_offset.end())
                                    m_full_forces_internal.segment(boffset->second, 6) += bload->GetQ();
                            }
                            if (auto bload = std::dynamic_pointer_cast<ChLoadBodyTorque>(load)) {
                                bload->ComputeQ(nullptr, nullptr);
                                auto body = std::dynamic_pointer_cast<ChBody>(bload->loadable);
                                auto boffset = body_to_offset.find(body.get());
                                if (boffset != body_to_offset.end())
                                    m_full_forces_internal.segment(boffset->second, 6) += bload->GetQ();
                            }
                            if (auto bload = std::dynamic_pointer_cast<ChLoadBodyBody>(load)) {
                                bload->ComputeQ(nullptr, nullptr);
                                auto bodyA = std::dynamic_pointer_cast<ChBody>(bload->GetBodyA());
                                auto bodyB = std::dynamic_pointer_cast<ChBody>(bload->GetBodyB());
                                auto boffsetA = body_to_offset.find(bodyA.get());
                                auto boffsetB = body_to_offset.find(bodyB.get());
                                if (boffsetA != body_to_offset.end())
                                    m_full_forces_internal.segment(boffsetA->second, 6) += bload->GetQ().segment(0, 6);
                                if (boffsetB != body_to_offset.end())
                                    m_full_forces_internal.segment(boffsetB->second, 6) += bload->GetQ().segment(6, 6);
                            }
                        }
                    }
                }
            }
        }

        // 4. update the gravitational force on the internal bodies and nodes
        if (m_modal_automatic_gravity) {
            ChVectorDynamic<> g_acc_loc;
            g_acc_loc.setZero(m_num_coords_vel_boundary + m_num_coords_vel_internal);

            unsigned int offset_loc = 0;
            Eigen::Vector3d gloc = m_floating_frame_F.GetRot().RotateBack(GetSystem()->GetGravitationalAcceleration()).eigen();
            // boundary bodies
            for (unsigned int ip = 0; ip < bodylist.size(); ++ip) {
                if (!bodylist[ip]->IsActive())
                    continue;
                g_acc_loc.segment(offset_loc, 3) = gloc;
                offset_loc += bodylist[ip]->GetNumCoordsVelLevel();
            }
            // internal bodies
            for (unsigned int ip = 0; ip < m_internal_bodies.size(); ++ip) {
                if (!m_internal_bodies[ip]->IsActive())
                    continue;
                g_acc_loc.segment(offset_loc, 3) = gloc;
                offset_loc += m_internal_bodies[ip]->GetNumCoordsVelLevel();
            }
#ifdef CHRONO_FEA
            // boundary nodes
            for (unsigned int ip = 0; ip < meshlist.size(); ++ip) {
                for (auto& node : meshlist[ip]->GetNodes()) {
                    if (node->IsFixed())
                        continue;
                    if (auto xyz = std::dynamic_pointer_cast<ChNodeFEAxyz>(node)) {
                        g_acc_loc.segment(offset_loc, xyz->GetNumCoordsVelLevel()) = gloc;
                        offset_loc += xyz->GetNumCoordsVelLevel();
                    }
                    if (auto xyzrot = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node)) {
                        g_acc_loc.segment(offset_loc, 3) = gloc;
                        offset_loc += xyzrot->GetNumCoordsVelLevel();
                    }
                }
            }
            // internal nodes
            for (unsigned int ip = 0; ip < m_internal_meshes.size(); ++ip) {
                for (auto& node : m_internal_meshes[ip]->GetNodes()) {
                    if (node->IsFixed())
                        continue;
                    if (auto xyz = std::dynamic_pointer_cast<ChNodeFEAxyz>(node)) {
                        g_acc_loc.segment(offset_loc, xyz->GetNumCoordsVelLevel()) = gloc;
                        offset_loc += xyz->GetNumCoordsVelLevel();
                    }
                    if (auto xyzrot = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node)) {
                        g_acc_loc.segment(offset_loc, 3) = gloc;
                        offset_loc += xyzrot->GetNumCoordsVelLevel();
                    }
                }
            }
#endif
            // gravitational forces for all boundary and internal items
            ChVectorDynamic<> f_gravity;
            f_gravity.setZero(m_num_coords_vel_boundary + m_num_coords_vel_internal);
            ChVectorDynamic<> f_gravity_loc = m_full_M_loc * g_acc_loc;
            for (unsigned int i_node = 0; i_node < f_gravity.size() / 6; ++i_node) {
                f_gravity.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().Rotate(f_gravity_loc.segment(6 * i_node, 3)).eigen();
            }

            // only add the gravitational forces for internal part since it has been inherited from the parent methods
            // for the boundary part
            m_full_forces_internal.tail(m_num_coords_vel_internal) += f_gravity.tail(m_num_coords_vel_internal);

            // add the gravity load for boundary bodies and nodes.
            R.segment(off, m_num_coords_vel_boundary) += c * f_gravity.head(m_num_coords_vel_boundary);

            // remove the duplicated gravity load of boundary bodies (ChBoby) since it has been included in the parent
            // method ChAssembly::IntLoadResidual_F().
            for (auto& body : bodylist) {
                if (body->IsActive())
                    R.segment(displ_v + body->GetOffset_w(), 3) -= c * body->GetMass() * GetSystem()->GetGravitationalAcceleration().eigen();
            }
        }

        // 5. add the collected forces of internal items (bodies, nodes) on the generalized coordinates
        if (!m_full_forces_internal.isZero()) {
            ChVectorDynamic<> f_loc(m_num_coords_vel_internal);
            for (unsigned int i_node = 0; i_node < m_num_coords_vel_internal / 6; ++i_node) {
                f_loc.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().RotateBack(m_full_forces_internal.segment(6 * i_node, 3)).eigen();
                f_loc.segment(6 * i_node + 3, 3) = m_full_forces_internal.segment(6 * i_node + 3, 3);
            }

            ChVectorDynamic<> f_reduced(m_num_coords_vel_boundary + m_num_coords_modal);
            f_reduced.setZero();

            // the static contribution of the external forces imposed on the internal nodes
            ChVectorDynamic<> f_loc_static = m_Psi_S.transpose() * f_loc;
            for (unsigned int i_node = 0; i_node < m_num_coords_vel_boundary / 6; ++i_node) {
                f_reduced.segment(6 * i_node, 3) = m_floating_frame_F.GetRot().Rotate(f_loc_static.segment(6 * i_node, 3)).eigen();
                f_reduced.segment(6 * i_node + 3, 3) = f_loc_static.segment(6 * i_node + 3, 3);
            }

            // the dynamic contribution of the external forces imposed on the internal nodes
            f_reduced.segment(m_num_coords_vel_boundary, m_num_coords_modal - m_num_coords_static_correction) = m_Psi_D.transpose() * f_loc;

            // the static correction part
            if (m_num_coords_static_correction) {
                // update the static correction mode
                UpdateStaticCorrectionMode();

                f_reduced.tail(m_num_coords_static_correction) = m_Psi_Cor.transpose() * f_loc;
            }

            R.segment(off, m_num_coords_vel_boundary + m_num_coords_modal) += c * f_reduced;
        }
    }
}

void ChCmsAssembly::IntLoadResidual_Mv(const unsigned int off,      // offset in R residual
                                       ChVectorDynamic<>& R,        // result: the R residual, R += c*M*v
                                       const ChVectorDynamic<>& w,  // the w vector
                                       const double c               // a scaling factor
) {
    if (!m_is_model_reduced) {
        ChAssembly::IntLoadResidual_Mv(off, R, w, c);  // parent
        unsigned int displ_v = off - offset_w;

        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntLoadResidual_Mv(displ_v + body->GetOffset_w(), R, w, c);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntLoadResidual_Mv(displ_v + link->GetOffset_w(), R, w, c);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntLoadResidual_Mv(displ_v + mesh->GetOffset_w(), R, w, c);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntLoadResidual_Mv(displ_v + item->GetOffset_w(), R, w, c);
        }
    } else {
        ChVectorDynamic<> w_modal = w.segment(off, m_num_coords_vel_boundary + m_num_coords_modal);
        R.segment(off, m_num_coords_vel_boundary + m_num_coords_modal) += c * (m_modal_M * w_modal);
    }
}

void ChCmsAssembly::IntLoadLumpedMass_Md(const unsigned int off, ChVectorDynamic<>& Md, double& err, const double c) {
    unsigned int displ_v = off - offset_w;

    if (!m_is_model_reduced) {
        ChAssembly::IntLoadLumpedMass_Md(off, Md, err, c);  // parent

        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntLoadLumpedMass_Md(displ_v + body->GetOffset_w(), Md, err, c);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntLoadLumpedMass_Md(displ_v + link->GetOffset_w(), Md, err, c);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntLoadLumpedMass_Md(displ_v + mesh->GetOffset_w(), Md, err, c);
        }
#endif
        for (auto& item : m_internal_other_items) {
            item->IntLoadLumpedMass_Md(displ_v + item->GetOffset_w(), Md, err, c);
        }
    } else {
        Md.segment(off, m_num_coords_vel_boundary + m_num_coords_modal) += c * m_modal_M.diagonal();

        // lumping should not be used when modal reduced assembly has full, off-diagonal modal_M
        err += (Md.sum() - Md.diagonal().sum());
    }
}

void ChCmsAssembly::IntLoadResidual_CqL(const unsigned int off_L,    // offset in L multipliers
                                        ChVectorDynamic<>& R,        // result: the R residual, R += c*Cq'*L
                                        const ChVectorDynamic<>& L,  // the L vector
                                        const double c               // a scaling factor
) {
    ChAssembly::IntLoadResidual_CqL(off_L, R, L, c);  // parent

    unsigned int displ_L = off_L - offset_L;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                body->IntLoadResidual_CqL(displ_L + body->GetOffset_L(), R, L, c);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntLoadResidual_CqL(displ_L + link->GetOffset_L(), R, L, c);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntLoadResidual_CqL(displ_L + mesh->GetOffset_L(), R, L, c);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntLoadResidual_CqL(displ_L + item->GetOffset_L(), R, L, c);
        }
    } else {
        // there is no internal Lagrange multiplier in the reduced state
    }
}

void ChCmsAssembly::IntLoadConstraint_C(const unsigned int off_L,  // offset in Qc residual
                                        ChVectorDynamic<>& Qc,     // result: the Qc residual, Qc += c*C
                                        const double c,            // a scaling factor
                                        const double c_vel,        ///< the scaling factor if the constraint is at speed level
                                        bool do_clamp,             // apply clamping to c*C?
                                        double recovery_clamp      // value for min/max clamping of c*C
) {
    ChAssembly::IntLoadConstraint_C(off_L, Qc, c, c_vel, do_clamp, recovery_clamp);  // parent

    unsigned int displ_L = off_L - offset_L;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                body->IntLoadConstraint_C(displ_L + body->GetOffset_L(), Qc, c, c_vel, do_clamp, recovery_clamp);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntLoadConstraint_C(displ_L + link->GetOffset_L(), Qc, c, c_vel, do_clamp, recovery_clamp);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntLoadConstraint_C(displ_L + mesh->GetOffset_L(), Qc, c, c_vel, do_clamp, recovery_clamp);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntLoadConstraint_C(displ_L + item->GetOffset_L(), Qc, c, c_vel, do_clamp, recovery_clamp);
        }
    } else {
        // todo:
        // there might be constraint C in the reduced modal assembly
    }
}

void ChCmsAssembly::IntLoadConstraint_Ct(const unsigned int off_L,  // offset in Qc residual
                                         ChVectorDynamic<>& Qc,     // result: the Qc residual, Qc += c*Ct
                                         const double c,            // the scaling factor
                                         const double c_vel         // the scaling factor if the constraint is at speed level
) {
    ChAssembly::IntLoadConstraint_Ct(off_L, Qc, c, c_vel);  // parent

    unsigned int displ_L = off_L - offset_L;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                body->IntLoadConstraint_Ct(displ_L + body->GetOffset_L(), Qc, c, c_vel);
        }
        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntLoadConstraint_Ct(displ_L + link->GetOffset_L(), Qc, c, c_vel);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntLoadConstraint_Ct(displ_L + mesh->GetOffset_L(), Qc, c, c_vel);
        }
#endif
        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntLoadConstraint_Ct(displ_L + item->GetOffset_L(), Qc, c, c_vel);
        }
    } else {
        // todo:
        // there might be constraint Ct in the reduced modal assembly
    }
}

void ChCmsAssembly::IntToDescriptor(const unsigned int off_v,
                                    const ChStateDelta& v,
                                    const ChVectorDynamic<>& R,
                                    const unsigned int off_L,
                                    const ChVectorDynamic<>& L,
                                    const ChVectorDynamic<>& Qc) {
    ChAssembly::IntToDescriptor(off_v, v, R, off_L, L, Qc);  // parent

    unsigned int displ_L = off_L - offset_L;
    unsigned int displ_v = off_v - offset_w;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntToDescriptor(displ_v + body->GetOffset_w(), v, R, displ_L + body->GetOffset_L(), L, Qc);
        }

        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntToDescriptor(displ_v + link->GetOffset_w(), v, R, displ_L + link->GetOffset_L(), L, Qc);
        }

#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntToDescriptor(displ_v + mesh->GetOffset_w(), v, R, displ_L + mesh->GetOffset_L(), L, Qc);
        }
#endif

        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntToDescriptor(displ_v + item->GetOffset_w(), v, R, displ_L + item->GetOffset_L(), L, Qc);
        }
    } else {
        m_modal_variables->State() = v.segment(off_v + m_num_coords_vel_boundary, m_num_coords_modal);
        m_modal_variables->Force() = R.segment(off_v + m_num_coords_vel_boundary, m_num_coords_modal);
    }
}

void ChCmsAssembly::IntFromDescriptor(const unsigned int off_v, ChStateDelta& v, const unsigned int off_L, ChVectorDynamic<>& L) {
    ChAssembly::IntFromDescriptor(off_v, v, off_L, L);  // parent

    unsigned int displ_L = off_L - offset_L;
    unsigned int displ_v = off_v - offset_w;

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            if (body->IsActive())
                AsPhysicsItem(body)->IntFromDescriptor(displ_v + body->GetOffset_w(), v, displ_L + body->GetOffset_L(), L);
        }

        for (auto& link : m_internal_links) {
            if (link->IsActive())
                link->IntFromDescriptor(displ_v + link->GetOffset_w(), v, displ_L + link->GetOffset_L(), L);
        }

#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->IntFromDescriptor(displ_v + mesh->GetOffset_w(), v, displ_L + mesh->GetOffset_L(), L);
        }
#endif

        for (auto& item : m_internal_other_items) {
            if (item->IsActive())
                item->IntFromDescriptor(displ_v + item->GetOffset_w(), v, displ_L + item->GetOffset_L(), L);
        }
    } else {
        v.segment(off_v + m_num_coords_vel_boundary, m_num_coords_modal) = m_modal_variables->State();
    }
}

// -----------------------------------------------------------------------------

void ChCmsAssembly::InjectVariables(ChSystemDescriptor& descriptor) {
    ChAssembly::InjectVariables(descriptor);

    if (m_is_model_reduced) {
        descriptor.InsertVariables(m_modal_variables.get());
    } else {
        for (auto& body : m_internal_bodies) {
            AsPhysicsItem(body)->InjectVariables(descriptor);
        }
        for (auto& link : m_internal_links) {
            link->InjectVariables(descriptor);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->InjectVariables(descriptor);
        }
#endif
        for (auto& item : m_internal_other_items) {
            item->InjectVariables(descriptor);
        }
    }
}

void ChCmsAssembly::InjectConstraints(ChSystemDescriptor& descriptor) {
    ChAssembly::InjectConstraints(descriptor);  // parent

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            body->InjectConstraints(descriptor);
        }
        for (auto& link : m_internal_links) {
            link->InjectConstraints(descriptor);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->InjectConstraints(descriptor);
        }
#endif
        for (auto& item : m_internal_other_items) {
            item->InjectConstraints(descriptor);
        }
    } else {
        // there is no internal Lagrange multiplier in the reduced state
    }
}

void ChCmsAssembly::LoadConstraintJacobians() {
    ChAssembly::LoadConstraintJacobians();  // parent

    if (!m_is_model_reduced) {
        for (auto& body : m_internal_bodies) {
            body->LoadConstraintJacobians();
        }
        for (auto& link : m_internal_links) {
            link->LoadConstraintJacobians();
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->LoadConstraintJacobians();
        }
#endif
        for (auto& item : m_internal_other_items) {
            item->LoadConstraintJacobians();
        }
    } else {
        // there is no internal Lagrange multiplier in the reduced state
    }
}

void ChCmsAssembly::InjectKRMMatrices(ChSystemDescriptor& descriptor) {
    if (m_is_model_reduced) {
        descriptor.InsertKRMBlock(&m_modal_H_block);
    } else {
        ChAssembly::InjectKRMMatrices(descriptor);

        for (auto& body : m_internal_bodies) {
            body->InjectKRMMatrices(descriptor);
        }
        for (auto& link : m_internal_links) {
            link->InjectKRMMatrices(descriptor);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->InjectKRMMatrices(descriptor);
        }
#endif
        for (auto& item : m_internal_other_items) {
            item->InjectKRMMatrices(descriptor);
        }
    }
}

void ChCmsAssembly::LoadKRMMatrices(double Kfactor, double Rfactor, double Mfactor) {
    if (m_is_model_reduced) {
        ComputeModalKRMmatricesGlobal(Kfactor, Rfactor, Mfactor);
        m_modal_H_block.GetMatrix() = m_modal_K * Kfactor + m_modal_R * Rfactor + m_modal_M * Mfactor;
    } else {
        ChAssembly::LoadKRMMatrices(Kfactor, Rfactor, Mfactor);  // parent

        for (auto& body : m_internal_bodies) {
            body->LoadKRMMatrices(Kfactor, Rfactor, Mfactor);
        }
        for (auto& link : m_internal_links) {
            link->LoadKRMMatrices(Kfactor, Rfactor, Mfactor);
        }
#ifdef CHRONO_FEA
        for (auto& mesh : m_internal_meshes) {
            mesh->LoadKRMMatrices(Kfactor, Rfactor, Mfactor);
        }
#endif
        for (auto& item : m_internal_other_items) {
            item->LoadKRMMatrices(Kfactor, Rfactor, Mfactor);
        }
    }
}

// -----------------------------------------------------------------------------
//  STREAMING - FILE HANDLING

CH_ENUM_MAPPER_BEGIN(ChCmsAssembly_ReductionType_mapper, ChCmsAssembly::ReductionType)
CH_ENUM_VAL(HERTING)
CH_ENUM_VAL(CRAIG_BAMPTON)
CH_ENUM_MAPPER_END(ChCmsAssembly_ReductionType_mapper)

void ChCmsAssembly::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChCmsAssembly>();

    // serialize parent class
    ChAssembly::ArchiveOut(archive_out);

    // serialize all member data:

    archive_out << CHNVP(ChCmsAssembly_ReductionType_mapper(m_modal_reduction_type), "m_modal_reduction_type");
    archive_out << CHNVP(m_is_model_reduced, "m_is_model_reduced");
    archive_out << CHNVP(m_internal_nodes_update, "m_internal_nodes_update");
    archive_out << CHNVP(m_num_coords_static_correction, "m_num_coords_static_correction");
    archive_out << CHNVP(m_modal_automatic_gravity, "m_modal_automatic_gravity");
    archive_out << CHNVP(m_internal_bodies, "internal_bodies");
    archive_out << CHNVP(m_internal_links, "internal_links");
#ifdef CHRONO_FEA
    archive_out << CHNVP(m_internal_meshes, "internal_meshes");
#endif
    archive_out << CHNVP(m_internal_other_items, "internal_other_physics_items");
    archive_out << CHNVP(m_modal_q, "modal_q");
    archive_out << CHNVP(m_modal_q_dt, "modal_q_dt");
    archive_out << CHNVP(m_modal_q_dtdt, "modal_q_dtdt");
    archive_out << CHNVP(m_full_forces_internal, "m_full_forces_internal");
}

void ChCmsAssembly::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChCmsAssembly>();

    // deserialize parent class
    ChAssembly::ArchiveIn(archive_in);

    // stream in all member data:

    bool is_model_reduced = false;
    archive_in >> CHNVP(ChCmsAssembly_ReductionType_mapper(m_modal_reduction_type), "m_modal_reduction_type");
    archive_in >> CHNVP(is_model_reduced, "m_is_model_reduced");
    archive_in >> CHNVP(m_internal_nodes_update, "m_internal_nodes_update");
    archive_in >> CHNVP(m_num_coords_static_correction, "m_num_coords_static_correction");
    archive_in >> CHNVP(m_modal_automatic_gravity, "m_modal_automatic_gravity");
    if (is_model_reduced)
        throw std::runtime_error(
            "ChCmsAssembly::ArchiveIn: the archived assembly is reduced, and the archive does not hold its reduced model. Use SaveReducedModel and LoadReducedModel.");

    // trick needed because the "AddInternal...()" functions are required
    std::vector<std::shared_ptr<ChBody>> tempbodies;
    archive_in >> CHNVP(tempbodies, "internal_bodies");
    RemoveAllInternalBodies();
    for (auto& body : tempbodies)
        AddInternalBody(body);
    std::vector<std::shared_ptr<ChLinkBase>> templinks;
    archive_in >> CHNVP(templinks, "internal_links");
    RemoveAllInternalLinks();
    for (auto& link : templinks)
        AddInternalLink(link);
#ifdef CHRONO_FEA
    std::vector<std::shared_ptr<ChMesh>> tempmeshes;
    archive_in >> CHNVP(tempmeshes, "internal_meshes");
    RemoveAllInternalMeshes();
    for (auto& mesh : tempmeshes)
        AddInternalMesh(mesh);
    for (const auto& mesh : GetMeshes()) {
        if (mesh->GetNumNodes() == 0)
            throw std::runtime_error("ChCmsAssembly::ArchiveIn: an FEA mesh has no nodes. Archives do not hold the nodes and elements of FEA meshes.");
    }
#endif
    std::vector<std::shared_ptr<ChPhysicsItem>> tempotherphysics;
    archive_in >> CHNVP(tempotherphysics, "internal_other_physics_items");
    RemoveAllInternalOtherPhysicsItems();
    for (auto& mphys : tempotherphysics)
        AddInternalOtherPhysicsItem(mphys);

    archive_in >> CHNVP(m_modal_q, "modal_q");
    archive_in >> CHNVP(m_modal_q_dt, "modal_q_dt");
    archive_in >> CHNVP(m_modal_q_dtdt, "modal_q_dtdt");
    archive_in >> CHNVP(m_full_forces_internal, "m_full_forces_internal");

    // Recompute statistics, offsets, etc.
    Setup();
}

bool ChCmsAssembly::LoadReducedModel(ChArchiveIn& archive_in) {
    archive_in >> CHNVP(m_is_model_reduced);
    archive_in >> CHNVP(m_is_projection_initialized, "is_projection_initialized");

    if (m_is_projection_initialized) {
        archive_in >> CHNVP(m_U_locred_0, "U_locred_0");
        archive_in >> CHNVP(m_Q_0, "Q_0");
        archive_in >> CHNVP(m_P_parallel_0, "P_parallel_0");
        archive_in >> CHNVP(m_P_perp_0, "P_perp_0");
    }

    archive_in >> CHNVP(m_modal_q, "modal_q");
    archive_in >> CHNVP(m_modal_q_dt, "modal_q_dt");
    archive_in >> CHNVP(m_modal_q_dtdt, "modal_q_dtdt");
    archive_in >> CHNVP(m_modal_M, "modal_M");
    archive_in >> CHNVP(m_modal_K, "modal_K");
    archive_in >> CHNVP(m_modal_R, "modal_R");

    archive_in >> CHNVP(m_Psi, "Psi");

    archive_in >> CHNVP(m_Psi_S, "Psi_S");
    archive_in >> CHNVP(m_Psi_D, "Psi_D");
    archive_in >> CHNVP(m_Psi_Cor, "Psi_Cor");
    archive_in >> CHNVP(m_Psi_S_LambdaI, "Psi_S_LambdaI");
    archive_in >> CHNVP(m_Psi_D_LambdaI, "Psi_D_LambdaI");
    archive_in >> CHNVP(m_Psi_Cor_LambdaI, "Psi_Cor_LambdaI");

    archive_in >> CHNVP(m_solver_invKIIc->GetMatrix(), "m_solver_invKIIc_MATRIX");
    m_solver_invKIIc->SetupCurrent();

    archive_in >> CHNVP(m_is_initialized, "is_initialized");
    archive_in >> CHNVP(m_cog_frame, "cog_frame");
    archive_in >> CHNVP(m_floating_frame_F0, "floating_frame_F0");
    archive_in >> CHNVP(m_floating_frame_F, "floating_frame_F");
    archive_in >> CHNVP(m_full_state_x0);
    archive_in >> CHNVP(m_full_state_x);
    archive_in >> CHNVP(m_Uloc_I, "Uloc_I");
    archive_in >> CHNVP(m_full_forces_internal);
    archive_in >> CHNVP(m_full_M_loc, "full_M_loc");
    archive_in >> CHNVP(m_full_K_loc, "full_K_loc");
    archive_in >> CHNVP(m_full_R_loc, "full_R_loc");
    archive_in >> CHNVP(m_full_Cq_loc, "full_Cq_loc");
    archive_in >> CHNVP(m_full_K_loc_ext, "full_K_loc_ext");
    archive_in >> CHNVP(m_full_M_loc_ext, "full_M_loc_ext");

    archive_in >> CHNVP(m_M_red, "M_red");
    archive_in >> CHNVP(m_K_red, "K_red");
    archive_in >> CHNVP(m_R_red, "R_red");
    archive_in >> CHNVP(m_M_BB_loc, "M_BB_loc");
    archive_in >> CHNVP(m_M_BI_loc, "M_BI_loc");
    archive_in >> CHNVP(m_M_IB_loc, "M_IB_loc");
    archive_in >> CHNVP(m_M_II_loc, "M_II_loc");
    archive_in >> CHNVP(m_K_BB_loc, "K_BB_loc");
    archive_in >> CHNVP(m_K_BI_loc, "K_BI_loc");
    archive_in >> CHNVP(m_K_IB_loc, "K_IB_loc");
    archive_in >> CHNVP(m_K_II_loc, "K_II_loc");
    archive_in >> CHNVP(m_Cq_IB_loc, "Cq_IB_loc");
    archive_in >> CHNVP(m_Cq_II_loc, "Cq_II_loc");
    archive_in >> CHNVP(m_Cq_I_loc, "Cq_I_loc");
    archive_in >> CHNVP(m_MBI_PsiST_MII, "MBI_PsiST_MII");
    archive_in >> CHNVP(m_PTKredP, "PTKredP");
    archive_in >> CHNVP(m_PTRredP, "PTRredP");
    archive_in >> CHNVP(m_modal_reduction_type);
    archive_in >> CHNVP(m_verbose);
    archive_in >> CHNVP(m_internal_nodes_update);
    archive_in >> CHNVP(m_modal_automatic_gravity);
    archive_in >> CHNVP(m_scaling_factor_CqI);
    archive_in >> CHNVP(m_num_coords_modal);
    archive_in >> CHNVP(m_num_coords_static_correction);

    // Some bookkeeping methods call m_modal_variables->State() = ____
    // However, the operator= does not allow the resizing, so we need to set them here
    m_modal_variables = chrono_types::make_unique<ChVariablesGenericDiagonalMass>(m_num_coords_modal);
    m_modal_variables->GetMassDiagonal().setZero();

    // See comments in SetupModalData
    std::vector<ChVariables*> mvars;
    ChSystemDescriptor temporary_descriptor;
    for (auto& body : bodylist)
        AsPhysicsItem(body)->InjectVariables(temporary_descriptor);
    for (auto& link : linklist)
        link->InjectVariables(temporary_descriptor);
#ifdef CHRONO_FEA
    for (auto& mesh : meshlist)
        mesh->InjectVariables(temporary_descriptor);
#endif
    for (auto& item : otherphysicslist)
        item->InjectVariables(temporary_descriptor);
    mvars = temporary_descriptor.GetVariables();
    mvars.push_back(m_modal_variables.get());

    std::vector<ChVariables*> mvars_active;
    for (auto mvar : mvars) {
        if (mvar->IsActive())
            mvars_active.push_back(mvar);
    }
    m_modal_H_block.SetVariables(mvars_active);

    if (!m_is_model_reduced) {
        archive_in >> CHNVP(m_modal_eigvect);
        archive_in >> CHNVP(m_modal_eigvals);
        archive_in >> CHNVP(m_modal_freq);
        archive_in >> CHNVP(m_modal_damping_ratios);
    }

    Setup();

    // the inertia invariants are not archived
    if (m_is_model_reduced)
        ComputeInertiaInvariants();

#ifdef CHRONO_FEA
    for (auto& mesh : m_internal_meshes)
        ClearBeamRotation(*mesh);

    if (m_is_model_reduced) {
        // The internal beam elements keep the axes they have in the initial configuration of the reduced model. This
        // assembly may be in another one: move its nodes there to compute the axes, then move the boundary nodes back.
        auto scatter = [this](const std::vector<std::shared_ptr<ChMesh>>& meshes, const ChState& x, const ChStateDelta& v) {
            for (const auto& mesh : meshes)
                mesh->IntStateScatter(mesh->GetOffset_x() - offset_x, x, mesh->GetOffset_w() - offset_w, v, GetChTime(), UpdateFlags::UPDATE_ALL_NO_VISUAL);
        };
        ChState x_current(m_full_state_x0);
        ChStateDelta v_current;
        ChStateDelta v_zero;
        v_current.setZero(m_num_coords_vel_boundary + m_num_coords_vel_internal, nullptr);
        v_zero.setZero(m_num_coords_vel_boundary + m_num_coords_vel_internal, nullptr);
        double time;
        for (const auto& mesh : meshlist)
            mesh->IntStateGather(mesh->GetOffset_x() - offset_x, x_current, mesh->GetOffset_w() - offset_w, v_current, time);

        scatter(meshlist, m_full_state_x0, v_zero);
        scatter(m_internal_meshes, m_full_state_x0, v_zero);
        for (auto& mesh : m_internal_meshes)
            ImposeBeamRotation(*mesh, QUNIT);
        scatter(meshlist, x_current, v_current);
    }
#endif

    return true;
}

bool ChCmsAssembly::SaveReducedModel(ChArchiveOut& archive_out) const {
    archive_out << CHNVP(m_is_model_reduced);
    archive_out << CHNVP(m_is_projection_initialized, "is_projection_initialized");

    if (m_is_projection_initialized) {
        archive_out << CHNVP(m_U_locred_0, "U_locred_0");      // required for reduction
        archive_out << CHNVP(m_Q_0, "Q_0");                    // required for reduction
        archive_out << CHNVP(m_P_parallel_0, "P_parallel_0");  // required for reduction
        archive_out << CHNVP(m_P_perp_0, "P_perp_0");          // required for reduction
    }

    archive_out << CHNVP(m_modal_q, "modal_q");
    archive_out << CHNVP(m_modal_q_dt, "modal_q_dt");
    archive_out << CHNVP(m_modal_q_dtdt, "modal_q_dtdt");
    archive_out << CHNVP(m_modal_M, "modal_M");
    archive_out << CHNVP(m_modal_K, "modal_K");
    archive_out << CHNVP(m_modal_R, "modal_R");

    archive_out << CHNVP(m_Psi, "Psi");

    archive_out << CHNVP(m_Psi_S, "Psi_S");                      // required for reduction
    archive_out << CHNVP(m_Psi_D, "Psi_D");                      // required for reduction
    archive_out << CHNVP(m_Psi_Cor, "Psi_Cor");                  // required for reduction
    archive_out << CHNVP(m_Psi_S_LambdaI, "Psi_S_LambdaI");      // required for reduction
    archive_out << CHNVP(m_Psi_D_LambdaI, "Psi_D_LambdaI");      // required for reduction
    archive_out << CHNVP(m_Psi_Cor_LambdaI, "Psi_Cor_LambdaI");  // required for reduction

    archive_out << CHNVP(m_solver_invKIIc->GetMatrix(), "m_solver_invKIIc_MATRIX");
    archive_out << CHNVP(m_is_initialized, "is_initialized");
    archive_out << CHNVP(m_cog_frame, "cog_frame");
    archive_out << CHNVP(m_floating_frame_F0, "floating_frame_F0");
    archive_out << CHNVP(m_floating_frame_F, "floating_frame_F");
    archive_out << CHNVP(m_full_state_x0);  // required for reduction
    archive_out << CHNVP(m_full_state_x);
    archive_out << CHNVP(m_Uloc_I, "Uloc_I");
    archive_out << CHNVP(m_full_forces_internal);
    archive_out << CHNVP(m_full_M_loc, "full_M_loc");
    archive_out << CHNVP(m_full_K_loc, "full_K_loc");
    archive_out << CHNVP(m_full_R_loc, "full_R_loc");
    archive_out << CHNVP(m_full_Cq_loc, "full_Cq_loc");
    archive_out << CHNVP(m_full_K_loc_ext, "full_K_loc_ext");
    archive_out << CHNVP(m_full_M_loc_ext, "full_M_loc_ext");

    archive_out << CHNVP(m_M_red, "M_red");          // required for reduction
    archive_out << CHNVP(m_K_red, "K_red");          // required for reduction
    archive_out << CHNVP(m_R_red, "R_red");          // required for reduction
    archive_out << CHNVP(m_M_BB_loc, "M_BB_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_M_BI_loc, "M_BI_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_M_IB_loc, "M_IB_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_M_II_loc, "M_II_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_K_BB_loc, "K_BB_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_K_BI_loc, "K_BI_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_K_IB_loc, "K_IB_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_K_II_loc, "K_II_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_Cq_IB_loc, "Cq_IB_loc");  // can be recomputed from full, but expensive
    archive_out << CHNVP(m_Cq_II_loc, "Cq_II_loc");  // can be recomputed from full, but expensive
    archive_out << CHNVP(m_Cq_I_loc, "Cq_I_loc");    // can be recomputed from full, but expensive
    archive_out << CHNVP(m_MBI_PsiST_MII, "MBI_PsiST_MII");
    archive_out << CHNVP(m_PTKredP, "PTKredP");
    archive_out << CHNVP(m_PTRredP, "PTRredP");
    archive_out << CHNVP(m_modal_reduction_type);
    archive_out << CHNVP(m_verbose);
    archive_out << CHNVP(m_internal_nodes_update);
    archive_out << CHNVP(m_modal_automatic_gravity);
    archive_out << CHNVP(m_scaling_factor_CqI);
    archive_out << CHNVP(m_num_coords_modal);
    archive_out << CHNVP(m_num_coords_static_correction);

    if (!m_is_model_reduced) {
        archive_out << CHNVP(m_modal_eigvect);
        archive_out << CHNVP(m_modal_eigvals);
        archive_out << CHNVP(m_modal_freq);
        archive_out << CHNVP(m_modal_damping_ratios);
    }

    return true;
}

}  // end namespace modal

}  // end namespace chrono