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
// Authors: Alessandro Tasora, Radu Serban, Antonio Recuero
// =============================================================================
// ANCF gradient-deficient cable element.
// =============================================================================

#ifndef CH_ELEMENT_CABLE_ANCF_H
#define CH_ELEMENT_CABLE_ANCF_H

#include "chrono/core/ChVector3.h"

#include "chrono/fea/ChBeamSectionCableANCF.h"
#include "chrono/fea/ChElementANCF.h"
#include "chrono/fea/ChElementBeam.h"
#include "chrono/fea/ChNodeFEAxyzD.h"

namespace chrono {
namespace fea {

/// @addtogroup fea_elements
/// @{

/// Simple ANCF beam element with two nodes and gradient-deficient formulation.
/// For this element, constant section and constant material are assumed along the beam coordinate. Torsional stiffness
/// is impossible because of the formulation.  Based on the formulation in: "Analysis of Thin Beams and Cables Using the
/// Absolute Nodal Coordinate Formulation", J. Gerstmayr, A. Shabana, Nonlinear Dynamics (2006) 45: 109-130,
/// DOI: 10.1007/s11071-006-1856-1
class ChApi ChElementCableANCF : public ChElementANCF, public ChElementBeam, public ChLoadableU, public ChLoadableUVW {
  public:
    using ShapeVector = ChMatrixNM<double, 1, 4>;

    ChElementCableANCF();
    ~ChElementCableANCF() {}

    virtual unsigned int GetNumNodes() override { return 2; }

    /// Get the number of coordinates in the field used by the referenced nodes.
    virtual unsigned int GetNumCoordsPosLevel() override { return 2 * 6; }

    /// Get the number of active coordinates in the field used by the referenced nodes.
    virtual unsigned int GetNumCoordsPosLevelActive() override { return m_element_dof; }

    /// Get the number of coordinates from the n-th node used by this element.
    virtual unsigned int GetNodeNumCoordsPosLevel(unsigned int n) override { return m_nodes[n]->GetNumCoordsPosLevel(); }

    /// Get the number of coordinates from the n-th node used by this element.
    virtual unsigned int GetNodeNumCoordsPosLevelActive(unsigned int n) override { return m_nodes[n]->GetNumCoordsPosLevelActive(); }

    virtual std::shared_ptr<ChNodeFEAbase> GetNode(unsigned int n) override { return m_nodes[n]; }

    virtual void SetNodes(std::shared_ptr<ChNodeFEAxyzD> nodeA, std::shared_ptr<ChNodeFEAxyzD> nodeB);

    // FEM functions

    /// Set the section & material of beam element.
    /// It is a shared property, so it can be shared between other beams.
    void SetSection(std::shared_ptr<ChBeamSectionCableANCF> section) { m_section = section; }

    /// Get the section & material of the element.
    std::shared_ptr<ChBeamSectionCableANCF> GetSection() { return m_section; }

    /// Get the first node (beginning).
    std::shared_ptr<ChNodeFEAxyzD> GetNodeA() { return m_nodes[0]; }

    /// Get the second node (ending).
    std::shared_ptr<ChNodeFEAxyzD> GetNodeB() { return m_nodes[1]; }

    /// Get element length.
    double GetCurrLength() { return (m_nodes[1]->GetPos() - m_nodes[0]->GetPos()).Length(); }

    /// Fill the N shape function matrix with the values of shape functions at abscissa 'xi'.
    /// Note, xi=0 at node1, xi=+1 at node2.
    /// N should be a 3x12 parse matrix, N = [s1*eye(3) s2*eye(3) s3*eye(3) s4*eye(3)],
    /// but is stored here in a compressed form: only the s1 s2 s3 s4 values in a 4x1 column vector.
    virtual void ShapeFunctions(ShapeVector& N, double xi);

    /// Fill the N shape function derivative matrix with the values of shape function derivatives at abscissa 'xi'.
    /// Note, xi=0 at node1, xi=+1 at node2.
    /// In a compressed form, only four values are stored in a 4x1 column vector.
    virtual void ShapeFunctionsDerivatives(ShapeVector& Nd, double xi);

    /// Fill the N shape function derivative matrix with the values of shape function 2nd derivatives at abscissa 'xi'.
    /// Note, xi=0 at node1, xi=+1 at node2.
    /// In a compressed form, only four values are stored in a 4x1 column vector.
    virtual void ShapeFunctionsDerivatives2(ShapeVector& Ndd, double xi);

    virtual void Update() override;

    /// Fill the D vector  with the current field values at the nodes of the element, with proper ordering. If the D
    /// vector has not the size of this->GetNumCoordsPosLevel(), it will be resized.
    /// {x_a y_a z_a Dx_a Dx_a Dx_a x_b y_b z_b Dx_b Dy_b Dz_b}
    virtual void GetStateBlock(ChVectorDynamic<>& mD) override;

    /// Compute the stiffness matrix of the element.
    /// K = integral( .... ),
    /// Note: in this 'basic' implementation, constant section and constant material are assumed.
    virtual void ComputeInternalJacobians(double Kfactor, double Rfactor);

    /// Compute the mass matrix of the element.
    /// Note: in this 'basic' implementation, constant section and constant material are assumed.
    virtual void ComputeMassMatrix();

    /// Set M as the global mass matrix.
    virtual void ComputeMmatrixGlobal(ChMatrixRef M) override { M = m_MassMatrix; }

    /// Set H as the global stiffness matrix K, scaled  by Kfactor.
    /// Optionally, also superimposes global damping matrix R, scaled by Rfactor, and global mass matrix M multiplied by Mfactor.
    virtual void ComputeKRMmatricesGlobal(ChMatrixRef H, double Kfactor, double Rfactor = 0, double Mfactor = 0) override;

    /// Add the element damping matrix times w into R, scaled by c: R += c * Re * w.
    /// Nothing is added if the element has no internal damping.
    virtual void EleIntLoadResidual_Rv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) override {
        if (GetAlphaDamp() != 0)
            LoadResidualRvFromKRM(R, w, c);
    }

    /// Compute the internal forces and set values in the Fi vector.
    /// Note that the actual position of nodes is not in relaxed reference position.
    virtual void ComputeInternalForces(ChVectorDynamic<>& Fi) override;

    /// Compute the generalized force vector due to gravity using the efficient ANCF specific method
    virtual void ComputeGravityForces(ChVectorDynamic<>& Fg, const ChVector3d& G_acc) override;

    // Beam-specific functions

    /// Evaluate the xyz displacement of a point on the beam line and the rotation RxRyRz of section plane.
    /// Notes:
    /// - eta=-1 at node1, eta=+1 at node2.
    /// - 'displ' is the displacement state of 2 nodes (for example, obtained via GetStateBlock()).
    /// Results are not corotated.
    virtual void EvaluateSectionDisplacement(const double eta, ChVector3d& displ, ChVector3d& rot) override;

    /// Evaluate the linear and angular velocity of a point on the beam line.
    /// Note that eta=-1 at node1, eta=+1 at node2.
    virtual void EvaluateSectionVelocity(const double eta, ChVector3d& lin_vel, ChVector3d& ang_vel) override;

    /// Evaluate the absolute xyz position of a point on the beam line and the absolute rotation of section plane.
    /// Results are corotated (expressed in world reference).
    /// Notes that eta=-1 at node1, eta=+1 at node2.
    virtual void EvaluateSectionFrame(const double eta, ChVector3d& point, ChQuaternion<>& rot) override;

    /// Evaluate the elastic force and moment at a section along the cable.
    /// The components are the axial force (x) and the shear forces (y and z), and the bending moments about y and z, expressed in
    /// the frame of the section (see EvaluateSectionFrame). The torque about x is always zero, because the element has no torsional
    /// stiffness. The force is the resultant transmitted by the element between its nodes, the same (in the absolute frame) at all
    /// sections of the element. The force and moment do not include structural damping and are zero in the initial configuration.
    /// Note that eta=-1 at node1, eta=+1 at node2.
    virtual void EvaluateSectionForceTorque(const double eta, ChVector3d& force, ChVector3d& torque) override;

    /// Evaluate the axial and bending strain of the ANCF element torque (torsion on x, bending on y, on bending on z) at a section along the beam line.
    /// Results are not corotated, and are expressed in the reference system of beam.
    /// This is not mandatory for the element to work, but it can be useful for plotting, showing results, etc.
    /// Note that eta=-1 at node1, eta=+1 at node2.
    virtual void EvaluateSectionStrain(const double eta, ChVector3d& strain) override;

    /// Set the structural damping coefficient of this element.
    /// This value replaces, for this element only, the Rayleigh damping of the section.
    void SetAlphaDamp(double a);

    /// Get the structural damping coefficient of this element.
    /// This is the value set with SetAlphaDamp or, if that function was not called, the Rayleigh damping of the section.
    double GetAlphaDamp() const { return m_section_damping ? m_section->GetRayleighDamping() : m_alpha; }

    // Functions for interfacing to the solver
    //            (***not needed, thank to bookkeeping in parent class ChElementGeneric)

    // Functions for ChLoadable interface

    /// Get the number of DOFs affected by this element (position part).
    virtual unsigned int GetLoadableNumCoordsPosLevel() override { return 2 * 6; }

    /// Get the number of DOFs affected by this element (speed part).
    virtual unsigned int GetLoadableNumCoordsVelLevel() override { return 2 * 6; }

    /// Get all the DOFs packed in a single vector (position part).
    virtual void LoadableGetStateBlockPosLevel(int block_offset, ChState& mD) override;

    /// Get all the DOFs packed in a single vector (speed part).
    virtual void LoadableGetStateBlockVelLevel(int block_offset, ChStateDelta& mD) override;

    /// Increment all DOFs using a delta.
    virtual void LoadableStateIncrement(const unsigned int off_x, ChState& x_new, const ChState& x, const unsigned int off_v, const ChStateDelta& Dv) override;

    /// Return the number of coordinates in the interpolated field.
    virtual unsigned int GetNumFieldCoords() override { return 6; }

    /// Get the number of DOFs sub-blocks.
    virtual unsigned int GetNumSubBlocks() override { return 2; }

    /// Get the offset of the specified sub-block of DOFs in global vector.
    virtual unsigned int GetSubBlockOffset(unsigned int nblock) override { return m_nodes[nblock]->NodeGetOffsetVelLevel(); }

    /// Get the size of the specified sub-block of DOFs in global vector.
    virtual unsigned int GetSubBlockSize(unsigned int nblock) override { return 6; }

    /// Check if the specified sub-block of DOFs is active.
    virtual bool IsSubBlockActive(unsigned int nblock) const override { return !m_nodes[nblock]->IsFixed(); }

    /// Get the pointers to the contained ChVariables, appending to the vector of variables.
    virtual void LoadableGetVariables(std::vector<ChVariables*>& mvars) override;

    /// Evaluate N'*F , where N is some type of shape function evaluated at U,V coordinates of the surface,
    /// each ranging in -1..+1.  F is a load, N'*F is the resulting generalized load.
    /// Returns also det[J] with J=[dx/du,..], that might be useful in gauss quadrature.
    virtual void ComputeNF(const double U,              ///< parametric coordinate in line
                           ChVectorDynamic<>& Qi,       ///< result of Q = N'*F
                           double& detJ,                ///< Jacobian determinant
                           const ChVectorDynamic<>& F,  ///< input F vector, size equal to number of field coordinates
                           ChVectorDynamic<>* state_x,  ///< if != 0, update state (pos. part) to this, then evaluate Q
                           ChVectorDynamic<>* state_w   ///< if != 0, update state (speed part) to this, then evaluate Q
                           ) override;

    /// Evaluate N'*F , where N is some type of shape function evaluated at U,V,W coordinates of the volume,
    /// each ranging in -1..+1.  F is a load, N'*F is the resulting generalized load.
    /// Returns also det[J] with J=[dx/du,..], that might be useful in gauss quadrature.
    virtual void ComputeNF(const double U,              ///< parametric coordinate in volume
                           const double V,              ///< parametric coordinate in volume
                           const double W,              ///< parametric coordinate in volume
                           ChVectorDynamic<>& Qi,       ///< result of N'*F, maybe with offset block_offset
                           double& detJ,                ///< Jacobian determinant
                           const ChVectorDynamic<>& F,  ///< input F vector, size equal to number of field coordinates
                           ChVectorDynamic<>* state_x,  ///< if != 0, update state (position part) to this, then evaluate Q
                           ChVectorDynamic<>* state_w   ///< if != 0, update state (speed part) to this, then evaluate Q
                           ) override;

    /// Return the material density for this element.
    virtual double GetDensity() override { return m_section->Area * m_section->density; }

  private:
    /// Initial setup: precompute mass and matrices that do not change during the simulation.
    virtual void SetupInitial(ChSystem* system) override;

    /// Add the damping matrix, scaled by the given factor, to the element Jacobian matrix.
    void AddDampingMatrix(double factor);

    /// Return the weight of the curvature vector in the bending damping (1 for a straight cable, 0 for large curvatures).
    double StraightCableWeight(double curvature) const;

    /// Worker function for computing the internal forces.
    /// This function takes the nodal coordinates as arguments and is therefore thread-safe.
    /// (Typically invoked by ComputeInternalForces. Used explicitly in the FD Jacobian approximation).
    void ComputeInternalForces_Impl(const ChVector3d& pA,
                                    const ChVector3d& dA,
                                    const ChVector3d& pB,
                                    const ChVector3d& dB,
                                    const ChVector3d& pA_dt,
                                    const ChVector3d& dA_dt,
                                    const ChVector3d& pB_dt,
                                    const ChVector3d& dB_dt,
                                    ChVectorDynamic<>& Fi);

    std::vector<std::shared_ptr<ChNodeFEAxyzD> > m_nodes;  ///< element nodes
    std::shared_ptr<ChBeamSectionCableANCF> m_section;     ///< section properties
    bool m_section_damping;                                ///< use the Rayleigh damping of the section (otherwise m_alpha)
    double m_alpha;                                        ///< structural damping coefficient set for this element
    ChMatrixNM<double, 4, 3> m_initial_coords;             ///< nodal coordinates at initial configuration
    ChVectorN<double, 12> m_GenForceVec0;                  ///< internal forces at initial configuration
    ChMatrixNM<double, 12, 12> m_JacobianMatrix;           ///< Jacobian matrix (Kfactor*[K] + Rfactor*[R])
    ChMatrixNM<double, 12, 12> m_MassMatrix;               ///< mass matrix
    ChVectorN<double, 4> m_GravForceScale;                 ///< scaling matrix used to get the generalized force due to gravity

  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/// @} fea_elements

}  // end namespace fea
}  // end namespace chrono

#endif
