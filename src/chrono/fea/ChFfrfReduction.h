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

#ifndef CH_FFRF_REDUCTION_H
#define CH_FFRF_REDUCTION_H

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "chrono/core/ChApiCE.h"
#include "chrono/fea/ChBeamSectionShape.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"

namespace chrono {
namespace fea {

/// @addtogroup fea_ffrf
/// @{

/// Constant online data for a floating-frame body with homogeneous xyz or xyzrot boundary nodes.
/// q = [boundary coordinates in supplied node order; retained fixed-interface amplitudes; gravity-shape amplitudes].
/// Each xyz boundary contributes three frame-basis displacements (lengths). Each xyzrot boundary contributes those
/// translations followed by a principal elastic rotation vector (radians), expressed in the reference frame basis:
/// R_boundary = R_frame Exp(theta) R_boundary_reference. Internal modal and gravity columns are mass orthonormal;
/// their amplitudes are scaled so that Psi*q gives FE translations as lengths and rotations in radians.
/// Let nq be q.size(). All matrices are constant reference operators; no source-mesh lifetime is required online.
struct ChApi ChFfrfReducedModel {
    ChMatrixDynamic<> boundary_reference;            ///< one reference position per boundary node, in frame coordinates
    std::vector<ChQuaternion<>> boundary_rotations;  ///< reference orientations for xyzrot boundaries; empty for xyz
    ChMatrixDynamic<> Mbar;                          ///< nq x nq reduced mass Psi^T M Psi in complete elastic coordinates
    ChMatrixDynamic<> Kbar;                          ///< nq x nq reference stiffness Psi^T K Psi; elastic energy is q^T Kbar q / 2
    ChMatrixDynamic<> Rbar;                          ///< nq x nq deformation damping; empty means zero; dissipated power is qd^T Rbar qd
    ChMatrixDynamic<> Gamma;                         ///< nq x 6 unnormalized mean axes: Gamma^T q = 0; body normalizes each residual row
    ChMatrixDynamic<> M0;                            ///< (6+nq) square W0^T M W0, W0 = [U0, Psi]; U0 orders translation then rotation
    ChMatrixDynamic<> C;                             ///< 3nq x (6+nq), stacked D_k^T M W0; D_k = -skew(Psi_k) on translations, zero on rotations
    ChMatrixDynamic<> H;                             ///< 3nq square, 3x3 blocks D_k^T M D_l in elastic-column order
};

struct ChFfrfRecoveredBeam;

/// Reference Euler element data owned by the reduction, independent of the source mesh lifetime.
struct ChApi ChFfrfBeamRecovery {
    unsigned int element_index;                         ///< source element index
    unsigned int node_a;                                ///< source node index of end A
    unsigned int node_b;                                ///< source node index of end B
    ChQuaternion<> reference_rotation;                  ///< element-to-reference-frame orientation
    ChMatrixNM<double, 12, 12> stiffness;               ///< reference element axes, translations and small rotations
    std::shared_ptr<ChBeamSectionShape> section_shape;  ///< draw shape of the source section, element axes; may be null

    /// Recover the end loads and section axes of this element from the frame and the elastic state of its end nodes.
    /// u holds the elastic displacement and rotation vector of node A, then those of node B, in frame axes: the rows of
    /// Psi q of the two nodes. Same results as ChFfrfReductionResult::Recover for this element. Throws if an elastic
    /// rotation reaches the principal chart cut (pi).
    ChFfrfRecoveredBeam Recover(const ChFrame<>& frame, const ChVectorN<double, 12>& u) const;
};

/// Four-node tetrahedron of a model given as matrices, for stress recovery (ChFfrfReduction::BuildFromMatrices).
struct ChApi ChFfrfTetrahedron {
    std::array<unsigned int, 4> nodes;  ///< node-table indices
    double young_modulus;               ///< Young's modulus (a stress)
    double poisson_ratio;               ///< Poisson's ratio, in (-1, 0.5)
};

/// Linear tetrahedron data owned by the reduction: its constant stress is a fixed linear map of the nodal displacements.
struct ChApi ChFfrfSolidRecovery {
    unsigned int element_index;         ///< source element index, or position in the supplied tetrahedron list
    std::array<unsigned int, 4> nodes;  ///< node-table indices
    ChMatrixNM<double, 6, 12> stress;   ///< sigma = stress * u_e, (xx, yy, zz, xy, yz, zx), frame basis
};

/// Recovered end loads of one Euler beam element (ChFfrfReductionResult::Recover).
/// Each end load is the elastic load K_e u_e of the reference element, expressed in that end's current section axes
/// (the element reference axes carried by the elastic rotation of the end node). Its moment is the torque that
/// ChFfrfBody's boundary coupling applies to a rotational node, so two bodies sharing a node report the moments they
/// apply to it in the same axes. The loads come from the body's linear elastic model, so their error is second order
/// in the elastic rotation relative to the body frame. It is largest in the transverse force, which takes up the
/// change of moment that the twisting section axes produce along the body: of order the elastic rotation times the
/// moment, divided by the body length (unit test: up to 0.3 of the transverse load at 0.04 of elastic rotation).
struct ChApi ChFfrfRecoveredBeam {
    ChWrenchd end_a;            ///< elastic load at node A, in the current section axes at A
    ChWrenchd end_b;            ///< elastic load at node B, in the current section axes at B
    ChQuaternion<> rotation_a;  ///< absolute orientation of the current section axes at A
    ChQuaternion<> rotation_b;  ///< absolute orientation of the current section axes at B

    /// Elastic section wrench at eta in [-1, 1], with Chrono's positive-section convention.
    /// Linear between the two ends (eta = -1 and 1 return -end_a and end_b). Rotate it with SectionRotation(eta) for
    /// absolute axes. No distributed-load correction, damping, or inertial traction is included.
    ChWrenchd Section(double eta) const;

    /// Absolute orientation of the section axes at eta: the normalized linear blend of rotation_a and rotation_b.
    ChQuaternion<> SectionRotation(double eta) const;
};

/// Deformed state recovered from a frame and the elastic coordinates (ChFfrfReductionResult::Recover).
struct ChApi ChFfrfRecoveredState {
    std::vector<ChFrame<>> nodes;              ///< source node order; orientation is meaningful only for xyzrot nodes
    std::vector<ChFfrfRecoveredBeam> beams;    ///< same order as ChFfrfReductionResult::beam_recovery
    std::vector<ChVectorN<double, 6>> solids;  ///< stress per ChFfrfReductionResult::solid_recovery entry, frame basis
};

/// Offline reduction and recovery data, not used during residual evaluation.
struct ChApi ChFfrfReductionResult {
    ChFfrfReducedModel model;                         ///< online invariant operators
    ChVector3d reference_center;                      ///< source absolute mass center, defining the reference frame origin
    ChMatrixDynamic<> reference_positions;            ///< N x 3 reference node positions relative to reference_center
    std::vector<ChQuaternion<>> reference_rotations;  ///< source orientations, identity for xyz nodes
    ChSparseMatrix M;                                 ///< full reference mass in common reference axes (sparse; empty after ReadFile)
    ChSparseMatrix K;                                 ///< full reference stiffness in common reference axes (sparse; empty after ReadFile)
    ChMatrixDynamic<> Psi;                            ///< full FE velocity-coordinate rows x nq linear recovery basis
    std::vector<unsigned int> boundary_indices;       ///< source indices in supplied boundary order
    std::vector<unsigned int> node_dof_offsets;       ///< common-basis FE row offsets, including terminal size
    unsigned int num_gravity_shapes = 0;              ///< independent gravity columns appended after dynamic modes
    unsigned int num_requested_modes = 0;             ///< requested fixed-interface count before completing the cutoff group
    unsigned int num_dynamic_modes = 0;               ///< actual retained count, excluding gravity shapes
    ChVectorDynamic<> fixed_interface_eigenvalues;    ///< retained squared angular frequencies
    std::vector<ChFfrfBeamRecovery> beam_recovery;    ///< Euler element reference data in source element order
    std::vector<ChFfrfSolidRecovery> solid_recovery;  ///< linear tetrahedra, in source element order

    /// Triangles of the outer surface of the solid elements, for display.
    /// Node-table indices, counterclockwise seen from outside, in element order. The faces of 4- and 10-node tetrahedra
    /// and 8- and 20-node hexahedra that belong to one element only, on their corner nodes, with quadrilateral faces
    /// split in two triangles.
    std::vector<std::array<unsigned int, 3>> surface;

    /// On-demand linear recovery from the current frame and complete elastic q (ChFfrfBody::Evaluate().q).
    /// Positions use x_F + R_F (X + Psi q); beam orientations use R_F Exp(theta) R_0.
    /// Beam end loads use the reference element stiffness, expressed in each end's current section axes with the same
    /// rotation map as the body coupling (ChFfrfRecoveredBeam); tetrahedron stresses use the reference linear operators.
    /// Throws if an elastic rotation reaches the principal chart cut (pi).
    ChFfrfRecoveredState Recover(const ChFrame<>& frame, const ChVectorDynamic<>& q) const;

    /// Write the recovered state as a legacy VTK unstructured grid (ParaView).
    /// Absolute node positions, Euler beams as lines and tetrahedra as cells; point data: displacement in the frame
    /// basis; cell data: the tetrahedron stress tensor and its von Mises value, and the beam axial force, each zero on
    /// the other cell type.
    void WriteVTK(const std::string& file, const ChFrame<>& frame, const ChVectorDynamic<>& q) const;

    /// Write the component to a versioned JSON file (format chrono-ffrf-component, version 1).
    /// The file holds the reduced model, node table, boundary map, basis Psi, the beam and solid recovery data and the
    /// surface, with every number in round-trip double precision. Section shapes are written as polylines.
    /// The full M and K are not written; a component read back has them empty. Numbers are written as they are, in the
    /// units of the model.
    void WriteFile(const std::string& file) const;
    /// Read a component written by WriteFile.
    /// ChFfrfBody and Recover then work exactly as with the in-memory result; inconsistent dimensions or indices are
    /// rejected. Section shapes are read as ChBeamSectionShapePolyline. The surface and the section shapes are optional
    /// entries: without them, the surface is that of the tetrahedra of the solid recovery data, and the beams have no
    /// section shape.
    static ChFfrfReductionResult ReadFile(const std::string& file);
};

/// Craig-Bampton reduction for an initialized, unstressed displacement-node or Euler beam mesh.
///
/// Units: the module uses the units of the user's model and converts nothing; the source model, any matrices supplied
/// to BuildFromMatrices, and the system the reduced body joins must use one coherent unit system, with angles in
/// radians.
///
/// The source mesh must be at its reference configuration, with no fixed nodes or internal constraints.
/// Internal applied forces and torques, attached loads, and contact are rejected; loads in node accumulators are not
/// part of the reduced model. Retain the loaded interfaces as boundary DOFs and recreate the loads in the live system.
/// Attached loads whose ownership cannot be inspected are rejected. The source mesh must not also be simulated
/// alongside the reduced body (that would count its mass twice). In the reduced system, ChFfrfBody creates and owns
/// new boundary nodes; the source nodes are not reused.
///
/// Full M and K stay sparse. Static shapes use sparse LDLT; fixed-interface modes use Chrono's sparse Lanczos solver,
/// with a complete dense eigensolve for up to 64 internal coordinates. Repeated cutoff groups are completed
/// automatically, using a relative eigenvalue tolerance of 1e-6. Above that size, the sparse solver needs two
/// unretained coordinates and a separated lookahead mode; a request too close to the end of the spectrum to certify
/// the group is rejected.
class ChApi ChFfrfReduction {
  public:
    /// Reduce a mesh with xyz boundary nodes (displacement elements, or Euler beams with translation-only boundaries).
    /// num_modes fixed-interface modes are retained (more if the cutoff falls inside a repeated group). With
    /// gravity_shapes, up to three mass-orthonormal residual gravity shapes are appended; dependent shapes are dropped.
    static ChFfrfReductionResult Build(const fea::ChMesh& mesh,
                                       const std::vector<std::shared_ptr<fea::ChNodeFEAxyz>>& boundary,
                                       unsigned int num_modes,
                                       bool gravity_shapes = true);
    /// Euler beams with all six boundary DOFs retained. Uses the same frozen rotary kinetic model as pinned beams.
    static ChFfrfReductionResult BuildWithRotations(const fea::ChMesh& mesh,
                                                    const std::vector<std::shared_ptr<fea::ChNodeFEAxyzrot>>& boundary,
                                                    unsigned int num_modes,
                                                    bool gravity_shapes = true);
    /// Euler beams: retain only boundary translations; all small rotations are internal, in the reference basis.
    /// Uses frozen frame-basis rotary inertia (qualified for Omega/omega1 <= 0.1). Offset mass centers are not supported.
    static ChFfrfReductionResult Build(const fea::ChMesh& mesh,
                                       const std::vector<std::shared_ptr<fea::ChNodeFEAxyzrot>>& boundary,
                                       unsigned int num_modes,
                                       bool gravity_shapes = true);
    /// Displacement-only FE model assembled by another code, for example a Nastran-family solver.
    /// positions: N x 3 absolute reference node positions. M and K: 3N square reference mass and stiffness of the
    /// unconstrained, unstressed model, row and column 3i + k for node i and axis k in the basis of positions, in the
    /// coherent unit system of the receiving model (positions, M, K and the tetrahedron moduli alike).
    /// Translational mass blocks must be scalar times identity (lumped or consistent solid mass). boundary: node
    /// indices to retain, in boundary order. Same reduction as Build on a mesh with these matrices; loads and
    /// constraints of the source model are not checked. Optional tetrahedra add stress recovery and the surface.
    static ChFfrfReductionResult BuildFromMatrices(const ChMatrixDynamic<>& positions,
                                                   const ChSparseMatrix& M,
                                                   const ChSparseMatrix& K,
                                                   const std::vector<unsigned int>& boundary,
                                                   unsigned int num_modes,
                                                   bool gravity_shapes = true,
                                                   const std::vector<ChFfrfTetrahedron>& tetrahedra = {});
    /// Set constant deformation damping on an offline reduced model, before constructing ChFfrfBody.
    /// Rbar = alpha Mbar + beta Kbar, with alpha an inverse time and beta a time.
    static void SetRayleighDamping(ChFfrfReducedModel& model, double alpha, double beta);
    /// Uniform damping ratio on the free-free, mean-axis-constrained elastic modes, with zero rigid damping.
    static void SetModalDamping(ChFfrfReducedModel& model, double damping_ratio);

  private:
    static ChFfrfReductionResult BuildImpl(const fea::ChMesh& mesh,
                                           const std::vector<std::shared_ptr<fea::ChNodeFEAbase>>& boundary,
                                           unsigned int num_modes,
                                           bool gravity_shapes,
                                           bool boundary_rotations = false);
    /// Shared reduction of assembled operators; result holds M, K, node data and boundary indices on entry.
    static ChFfrfReductionResult Reduce(ChFfrfReductionResult result, unsigned int num_modes, bool gravity_shapes, bool boundary_rotations, double length);
};

/// @} fea_ffrf

}  // namespace fea
}  // namespace chrono

#endif
