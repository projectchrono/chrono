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
// Author: Milad Rakhsha, Arman Pazouki, Wei Hu, Radu Serban
// =============================================================================
//
// Implementation of FSI system that includes all subclasses for proximity and
// force calculation, and time integration.
//
// =============================================================================

#ifndef CH_FSI_DATA_MANAGER_H
#define CH_FSI_DATA_MANAGER_H

#include <utility>
#include <vector>

#include <thrust/device_vector.h>
#include <thrust/host_vector.h>
#include <thrust/iterator/detail/normal_iterator.h>
#include <thrust/iterator/transform_iterator.h>
#include <thrust/iterator/zip_iterator.h>
#include <thrust/tuple.h>

#include "chrono/geometry/ChGeometry.h"

#include "chrono_fsi/sph/ChFsiParamsSPH.h"

#include "chrono_fsi/sph/physics/SphMarkerType.cuh"
#include "chrono_fsi/sph/physics/SphWorldLayout.h"
#include "chrono_fsi/sph/utils/SphUtilsDevice.cuh"

namespace chrono {
namespace fsi {
namespace sph {

/// @addtogroup fsisph_physics
/// @{

/// typedef device iterators for shorthand SPH operation of thrust vectors of Real3
typedef thrust::device_vector<Real3>::iterator r3IterD;

/// typedef device iterators for shorthand SPH operation of thrust vectors of Real4
typedef thrust::device_vector<Real4>::iterator r4IterD;

/// typedef device tuple for holding SPH data pos,vel,[rho,pressure,mu,type],tauXxYyZz,tauXyXzYz,pc
typedef thrust::tuple<r4IterD, r3IterD, r4IterD, r3IterD, r3IterD, r3IterD> iterTupleSphD;
typedef thrust::zip_iterator<iterTupleSphD> zipIterSphD;

/// typedef host iterators for shorthand SPH operation of thrust vectors of Real3
typedef thrust::host_vector<Real3>::iterator r3IterH;

/// typedef host iterators for shorthand SPH operation of thrust vectors of Real4
typedef thrust::host_vector<Real4>::iterator r4IterH;

/// typedef host tuple for holding SPH data pos,vel,[rho,pressure,mu,type],tauXxYyZz,tauXyXzYz,pc
typedef thrust::tuple<r4IterH, r3IterH, r4IterH, r3IterH, r3IterH, r3IterH> iterTupleH;
typedef thrust::zip_iterator<iterTupleH> zipIterSphH;

/// typedef device iterators for shorthand rigid body states:
/// pos,lin_vel,lin_acc,rot,ang_Vel,ang_acc
typedef thrust::tuple<r3IterD, r3IterD, r3IterD, r4IterD, r3IterD, r3IterD> iterTupleRigidD;
typedef thrust::zip_iterator<iterTupleRigidD> zipIterRigidD;

/// typedef host iterators for shorthand rigid body states:
/// pos,lin_vel,lin_acc,rot,ang_Vel,ang_acc
typedef thrust::tuple<r3IterH, r3IterH, r3IterH, r4IterH, r3IterH, r3IterH> iterTupleRigidH;
typedef thrust::zip_iterator<iterTupleRigidH> zipIterRigidH;

/// typedef device iterators for shorthand chrono bodies operations
typedef thrust::tuple<r3IterH, r3IterH, r3IterH, r4IterH, r3IterH, r3IterH> iterTupleChronoBodiesH;
typedef thrust::zip_iterator<iterTupleChronoBodiesH> zipIterChronoBodiesH;

/// Struct to store the information of SPH particles on the device
struct SphMarkerDataD {
    thrust::device_vector<Real4> posRadD;     ///< Vector of the positions of particles + characteristic radius
    thrust::device_vector<Real3> velMasD;     ///< Vector of the velocities of particles
    thrust::device_vector<Real4> rhoPresMuD;  ///< Vector of the rho+pressure+mu+type of particles
    thrust::device_vector<Real3> tauXxYyZzD;  ///< Vector of the total stress (diagonal) of particles
    thrust::device_vector<Real3> tauXyXzYzD;  ///< Vector of the total stress (off-diagonal) of particles
    thrust::device_vector<Real3> pcEvSvD;     ///< Vector of the compressive pressure, volumetric strain rate, and specific volume of particles

    zipIterSphD iterator(int offset);
    void resize(size_t s);

    size_t size() const { return posRadD.size(); }
};

/// Struct to store the information of SPH particles on the host.
struct SphMarkerDataH {
    thrust::host_vector<Real4> posRadH;     ///< Vector of the positions of particles
    thrust::host_vector<Real3> velMasH;     ///< Vector of the velocities of particles
    thrust::host_vector<Real4> rhoPresMuH;  ///< Vector of the rho+pressure+mu+type of particles
    thrust::host_vector<Real3> tauXxYyZzH;  ///< Vector of the total stress (diagonal) of particles
    thrust::host_vector<Real3> tauXyXzYzH;  ///< Vector of the total stress (off-diagonal) of particles
    thrust::host_vector<Real3> pcEvSvH;     ///< Vector of the compressive pressure, volumetric strain rate, and specific volume of particles
    zipIterSphH iterator(int offset);
    void resize(size_t s);
};

/// Rigid body states on host.
struct FsiBodyStateH {
    thrust::host_vector<Real3> pos;      ///< body positions
    thrust::host_vector<Real3> lin_vel;  ///< body linear velocities
    thrust::host_vector<Real3> lin_acc;  ///< body linear accelerations
    thrust::host_vector<Real4> rot;      ///< body orientations (quaternions)
    thrust::host_vector<Real3> ang_vel;  ///< body angular velocities (local frame)
    thrust::host_vector<Real3> ang_acc;  ///< body angular accelerations (local frame)

    zipIterRigidH iterator(int offset);
    void Resize(size_t s);
};

/// Rigid body states on device.
/// Data are managed in an SOA, with each array containing corresponding data from all bodies in the system.
struct FsiBodyStateD {
    thrust::device_vector<Real3> pos;      ///< body linear positions
    thrust::device_vector<Real3> lin_vel;  ///< body linear velocities
    thrust::device_vector<Real3> lin_acc;  ///< body linear accelerations
    thrust::device_vector<Real4> rot;      ///< body orientations (quaternions)
    thrust::device_vector<Real3> ang_vel;  ///< body angular velocities (local frame)
    thrust::device_vector<Real3> ang_acc;  ///< body angular accelerations (local frame)

    zipIterRigidD iterator(int offset);

    void CopyFromH(const FsiBodyStateH& bodyStateH);
    FsiBodyStateD& operator=(const FsiBodyStateD& other);
    void Resize(size_t s);
};

/// FEA mesh states on host.
/// Data are managed in an SOA, with each array containing corresponding data from all meshes (1D or 2D) in the system.
struct FsiMeshStateH {
    // States
    thrust::host_vector<Real3> pos;  ///< mesh node positions
    thrust::host_vector<Real3> vel;  ///< mesh node velocities
    thrust::host_vector<Real3> acc;  ///< mesh node accelerations
    thrust::host_vector<Real3> dir;  ///< node directions (unit vectors)

    void Resize(size_t s, bool use_node_directions);
    size_t GetSize() const { return pos.size(); }

    bool has_node_directions;
};

/// FEA mesh state on device.
/// Data are managed in an SOA, with each array containing corresponding data from all meshes (1D or 2D) in the system.
struct FsiMeshStateD {
    // States
    thrust::device_vector<Real3> pos;  ///< mesh node positions
    thrust::device_vector<Real3> vel;  ///< mesh node velocities
    thrust::device_vector<Real3> acc;  ///< mesh node accelerations
    thrust::device_vector<Real3> dir;  ///< node directions (unit vectors)

    /// Function to transfer CPU -> GPU.
    /// This function copies only `pos`, `vel`, and `acc`. It does not copy node directions `dir`.
    void CopyFromH(const FsiMeshStateH& meshStateH);

    /// Function to transfer node directions CPU -> GPU.
    /// This function copies only node directions `dir`. It does not copy `pos`, `vel`, and `acc`.
    void CopyDirectionsFromH(const FsiMeshStateH& meshStateH);

    /// Assignment operator. Only copies states.
    FsiMeshStateD& operator=(const FsiMeshStateD& other);

    /// Resize the data vectors to the specified size.
    /// If indicated, also resize the vector of node directions.
    void Resize(size_t s, bool use_node_directions);

    bool has_node_directions;
};

/// Definition of a solid active domain (used with CRM only).
/// The AABBs are expressed relative to the absolute frame.
struct ActiveDomain {
    bool inverted;  ///< inverted (invalid) AABB
    Real3 a_min;    ///< min corner of active AABB
    Real3 a_max;    ///< max corner of active AABB
    Real3 e_min;    ///< min corner of extended active AABB
    Real3 e_max;    ///< max corner of extended active AABB
};

/// Neighbor search information on the device.
struct ProximityDataD {
    thrust::device_vector<uint> gridMarkerHashD;      ///< gridMarkerHash=s(i,j,k)= k*n_x*n_y + j*n_x + i (numAllMarkers);
    thrust::device_vector<uint> gridMarkerIndexD;     ///< Marker's index, can be original or sorted (numAllMarkers);
    thrust::device_vector<uint> cellStartD;           ///< Index of the particle starts a cell in sorted list (m_numGridCells)
    thrust::device_vector<uint> cellEndD;             ///< Index of the particle ends a cell in sorted list (m_numGridCells)
    thrust::device_vector<uint> mapOriginalToSorted;  ///< Index mapping from the original to the sorted (numAllMarkers);

    void resize(size_t s);
};

/// GPU device information.
struct GPUDeviceInfo {
    int deviceID;              ///< GPU device ID
    gpuDeviceProp deviceProp;  ///< GPU device properties
};

// -----------------------------------------------------------------------------

/// Number of rigid and flexible solid bodies, fluid SPH particles, solid SPH particles, boundary SPH particles.
/// This structure holds the number of SPH particles and rigid/flexible bodies.
///  Note that the order of makers in the memory is as follows:
///  -  (1) fluid particles (type = -1)
///  -  (2) particles attached to fixed objects (boundary particles with type = 0)
///  -  (3) particles attached to rigid bodies (type = 1)
///  -  (4) particles attached to flexible bodies (type = 2)
struct Counters {
    SphWorldLayout worlds;    ///< original marker ranges and neighbor grids for independent worlds
    size_t numFsiBodies;      ///< number of rigid bodies
    size_t numFsiMeshes1D;    ///< number of 1-D FEA meshes
    size_t numFsiMeshes2D;    ///< number of 2-D FEA meshes
    size_t numFsiNodes1D;     ///< number of nodes in 1-D FEA mesh segments
    size_t numFsiNodes2D;     ///< number of nodes in 2-D FEA mesh faces
    size_t numFsiElements1D;  ///< number of 1-D FEA mesh segments
    size_t numFsiElements2D;  ///< number of 2-D FEA mesh faces

    size_t numGhostMarkers;     ///< number of Ghost SPH particles for Variable Resolution methods
    size_t numHelperMarkers;    ///< number of helper SPH particles used for merging particles
    size_t numFluidMarkers;     ///< number of fluid SPH particles
    size_t numBoundaryMarkers;  ///< number of BCE markers on boundaries
    size_t numRigidMarkers;     ///< number of BCE markers on rigid bodies
    size_t numMesh1DMarkers;    ///< number of BCE markers on flexible segments
    size_t numMesh2DMarkers;    ///< number of BCE markers on flexible faces
    size_t numBceMarkers;       ///< total number of BCE markers
    size_t numAllMarkers;       ///< total number of particles in the simulation

    size_t startBoundaryMarkers;  ///< index of first BCE marker on boundaries
    size_t startRigidMarkers;     ///< index of first BCE marker on first rigid body
    size_t startMesh1DMarkers;    ///< index of first BCE marker on first flex segment
    size_t startMesh2DMarkers;    ///< index of first BCE marker on first flex face
    size_t numActiveParticles;    ///< number of active particles
    size_t numExtendedParticles;  ///< number of extended particles
};

// -----------------------------------------------------------------------------

/// Data manager for the SPH-based FSI system.
struct FsiDataManager {
  public:
    SphWorldPlan world_plan;
    thrust::device_vector<SphWorldEnd> world_ends_D;  ///< allocated only for heterogeneous batches
    FsiDataManager(std::shared_ptr<ChFsiParamsSPH> params);
    virtual ~FsiDataManager();

    /// Set the growth factor for buffer resizing.
    void SetGrowthFactor(float factor) { GROWTH_FACTOR = factor; }

    /// Add an SPH particle given its position, physical properties, velocity, and stress.
    void AddSphParticle(Real3 pos, Real rho, Real pres, Real mu, Real3 vel = mR3(0.0), Real3 tau_diag = mR3(0.0), Real3 tau_offdiag = mR3(0.0), Real pc = 1e3);

    /// Add a BCE marker of given type at the specified position and with specified velocity.
    void AddBceMarker(MarkerType type, Real3 pos, Real3 vel);

    /// Initialize the underlying FSU system.
    /// Set reference arrays and counters, cache solid active domains, and resize simulation arrays.
    void Initialize(unsigned int num_fsi_bodies,
                    unsigned int num_fsi_meshes1D,
                    unsigned int num_fsi_nodes1D,
                    unsigned int num_fsi_elements1D,
                    unsigned int num_fsi_meshes2D,
                    unsigned int num_fsi_nodes2D,
                    unsigned int num_fsi_elements2D,
                    bool ad_defined,
                    const std::vector<ChAABB>& ad_body,
                    const std::vector<ChAABB>& ad_node1D,
                    const std::vector<ChAABB>& ad_node2D,
                    NodeDirections node_directions_mode);

    /// Return the range [first, last) of indices of the markers in the specified group.
    /// Markers are stored with SPH particles first, then BCE markers on fixed boundaries, then BCE markers on solids.
    std::pair<size_t, size_t> GetMarkerRange(MarkerGroup group) const;

    /// Find indices of the markers in the specified group that are inside the specified OBB.
    std::vector<int> FindParticlesInBox(MarkerGroup group, const Real3& hsize, const Real3& pos, const Real3& ax, const Real3& ay, const Real3& az);

    /// Extract positions of the markers in the specified group.
    std::vector<Real3> GetPositions(MarkerGroup group);

    /// Extract velocities of the markers in the specified group.
    std::vector<Real3> GetVelocities(MarkerGroup group);

    /// Extract accelerations of the SPH particles in the specified group.
    /// Zero is returned for all BCE markers; the accelerations of BCE markers on solids are calculated by SphBceManager.
    std::vector<Real3> GetSphAccelerations(MarkerGroup group);

    /// Extract fluid forces on the markers in the specified group.
    /// Zero is returned for BCE markers on fixed boundaries, where the fluid force is not calculated.
    std::vector<Real3> GetForces(MarkerGroup group);

    /// Extract fluid properties of the markers in the specified group.
    /// For each SPH particle, the 3-dimensional vector contains density, pressure, and viscosity.
    std::vector<Real3> GetProperties(MarkerGroup group);

    /// Extract the diagonal stress components (xx, yy, zz) of the markers in the specified group (CRM only).
    std::vector<Real3> GetStressDiagonal(MarkerGroup group);

    /// Extract the off-diagonal stress components (xy, xz, yz) of the markers in the specified group (CRM only).
    std::vector<Real3> GetStressOffDiagonal(MarkerGroup group);

    /// Extract free-surface identification flags of the markers in the specified group.
    /// A value of 1 marks an SPH particle at or near the free surface. Zero is reported for BCE markers and for SPH
    /// particles that are not active, namely particles in the extended halo of an active domain and particles that
    /// left the computational domain. Such particles have a truncated neighborhood by construction, so their
    /// free-surface test is meaningless and would otherwise report a spurious surface along the active domain
    /// boundary.
    std::vector<int> GetFreeSurfaceFlags(MarkerGroup group);

    /// Extract positions of the markers with the specified indices.
    std::vector<Real3> GetPositions(const std::vector<int>& indices);

    /// Extract velocities of the markers with the specified indices.
    std::vector<Real3> GetVelocities(const std::vector<int>& indices);

    /// Extract FSI forces on rigid bodies.
    std::vector<Real3> GetRigidForces();

    /// Extract FSI torques on rigid bodies.
    std::vector<Real3> GetRigidTorques();

    /// Extract FSI forces on flex1D nodes.
    std::vector<Real3> GetMesh1DForces();

    /// Extract FSI forces on flex2D nodes.
    std::vector<Real3> GetMesh2DForces();

    void ConstructReferenceArray();
    void SetCounters(unsigned int num_fsi_bodies,
                     unsigned int num_fsi_meshes1D,
                     unsigned int num_fsi_nodes1D,
                     unsigned int num_fsi_elements1D,
                     unsigned int num_fsi_meshes2D,
                     unsigned int num_fsi_nodes2D,
                     unsigned int num_fsi_elements2D);

    /// Reset device data at beginning of a step.
    /// Initializes device vectors to zero.
    void ResetData();

    /// Resize data arrays based on particle activity.
    void ResizeArrays(uint numExtended);

    /// Update solid active domains (used for CRM only).
    /// Update device active domains expressed in the absolute frame.
    void UpdateActiveDomains();

    /// Return device memory usage.
    size_t GetCurrentGPUMemoryUsage() const;

    // ------------------------

    std::shared_ptr<GPUDeviceInfo> gpuDeviceInfo;  ///< GPU device information

    std::shared_ptr<ChFsiParamsSPH> paramsH;  ///< simulation parameters (host)
    std::shared_ptr<Counters> countersH;      ///< problem counters (host)

    std::shared_ptr<SphMarkerDataD> sphMarkers_D;         ///< information of SPH particles at state 1 on device
    std::shared_ptr<SphMarkerDataD> sortedSphMarkers1_D;  ///< information of SPH particles at state 2 on device
    std::shared_ptr<SphMarkerDataD> sortedSphMarkers2_D;  ///< sorted information of SPH particles at state 1 on device
    std::shared_ptr<SphMarkerDataH> sphMarkers_H;         ///< information of SPH particles on host

    // ------------------------

    // FSI solid states
    std::shared_ptr<FsiBodyStateH> fsiBodyState_H;  ///< rigid body state (host)
    std::shared_ptr<FsiBodyStateD> fsiBodyState_D;  ///< rigid body state (device)

    std::shared_ptr<FsiMeshStateH> fsiMesh1DState_H;  ///< 1-D FEA mesh state (host)
    std::shared_ptr<FsiMeshStateD> fsiMesh1DState_D;  ///< 1-D FEA mesh state (device)
    std::shared_ptr<FsiMeshStateH> fsiMesh2DState_H;  ///< 2-D FEA mesh state (host)
    std::shared_ptr<FsiMeshStateD> fsiMesh2DState_D;  ///< 2-D FEA mesh state (device)

    // FSI flex solid connectivity
    thrust::host_vector<int2> flex1D_Nodes_H;    ///< node indices for each 1-D flex segment (host)
    thrust::device_vector<int2> flex1D_Nodes_D;  ///< node indices for each 1-D flex segment (device)
    thrust::host_vector<Real3> flex1D_Normals_H;    ///< reference normal for each 1-D flex segment (host)
    thrust::device_vector<Real3> flex1D_Normals_D;  ///< reference normal for each 1-D flex segment (device)
    thrust::host_vector<int3> flex2D_Nodes_H;    ///< node indices for each 2-D flex face (host)
    thrust::device_vector<int3> flex2D_Nodes_D;  ///< node indices for each 2-D flex face (device)

    // FSI solid activity domains
    bool has_ad;                                      ///< use solid active domains
    thrust::host_vector<ActiveDomain> ad_body_H;      ///< body active domains (on host, expressed in body frames)
    thrust::device_vector<ActiveDomain> ad_body_D;    ///< body active domains (on device, expressed in absolute frame)
    thrust::host_vector<ActiveDomain> ad_node1D_H;    ///< 1-D mesh node active domains (on host, expressed in node frames)
    thrust::device_vector<ActiveDomain> ad_node1D_D;  ///< 1-D mesh node active domains (on device, expressed in absolute frame)
    thrust::host_vector<ActiveDomain> ad_node2D_H;    ///< 2-D mesh node active domains (on host, expressed in node frames)
    thrust::device_vector<ActiveDomain> ad_node2D_D;  ///< 2-D mesh node active domains (on device, expressed in absolute frame)

    // FSI solid BCEs
    thrust::host_vector<Real3> rigid_BCEcoords_H;     ///< local coordinates for BCE markers on rigid bodies (host)
    thrust::device_vector<Real3> rigid_BCEcoords_D;   ///< local coordinates for BCE markers on rigid bodies (device)
    thrust::host_vector<Real3> flex1D_BCEcoords_H;    ///< local coords for BCE markers on 1-D flex segments (host)
    thrust::device_vector<Real3> flex1D_BCEcoords_D;  ///< local coords for BCE markers on 1-D flex segments (device)
    thrust::host_vector<Real3> flex2D_BCEcoords_H;    ///< local coords for BCE markers on 2-D flex faces (host)
    thrust::device_vector<Real3> flex2D_BCEcoords_D;  ///< local coords for BCE markers on 2-D flex faces (device)

    thrust::host_vector<uint> rigid_BCEsolids_H;      ///< body ID for BCE markers on rigid bodies (host)
    thrust::device_vector<uint> rigid_BCEsolids_D;    ///< body ID for BCE markers on rigid bodies (device)
    thrust::host_vector<uint3> flex1D_BCEsolids_H;    ///< mesh and segment IDs for BCE markers on 1-D segments (host)
    thrust::device_vector<uint3> flex1D_BCEsolids_D;  ///< mesh and segment IDs for BCE markers on 1-D segments (device)
    thrust::host_vector<uint3> flex2D_BCEsolids_H;    ///< mesh and face IDs for BCE markers on 2-D faces (host)
    thrust::device_vector<uint3> flex2D_BCEsolids_D;  ///< mesh and face IDs for BCE markers on 2-D faces (device)

    // FSI solid forces
    thrust::device_vector<Real3> rigid_FSI_ForcesD;   ///< surface-integrated forces to rigid bodies
    thrust::device_vector<Real3> rigid_FSI_TorquesD;  ///< surface-integrated torques to rigid bodies

    thrust::device_vector<Real3> flex1D_FSIforces_D;  ///< surface-integrated forces on FEA 1-D segment nodes
    thrust::device_vector<Real3> flex2D_FSIforces_D;  ///< surface-integrated forces on FEA 2-D face nodes

    // ------------------------

    std::shared_ptr<ProximityDataD> markersProximity_D;  ///< information of neighbor search on the device

    thrust::host_vector<int4> referenceArray;      ///< phases in the array of SPH particles
    thrust::host_vector<int4> referenceArray_FEA;  ///< phases in the array of SPH particles for flexible elements

    // Fluid data (device)
    thrust::device_vector<Real4> derivVelRhoD;          ///< particle dv/dt and d(rho)/dt for particles
    thrust::device_vector<Real4> derivVelRhoOriginalD;  ///< particle dv/dt and d(rho)/dt - unsorted

    thrust::device_vector<Real3> derivTauXxYyZzD;         ///< d(tau)/dt for particles
    thrust::device_vector<Real3> derivTauXyXzYzD;         ///< d(tau)/dt for particles
    thrust::device_vector<Real3> vel_XSPH_D;              ///< XSPH velocity for particles
    thrust::device_vector<Real3> vis_vel_SPH_D;           ///< ISPH velocity for particles
    thrust::device_vector<Real4> sr_tau_I_mu_i;           ///< ISPH strain-rate, stress, inertia number, friction
    thrust::device_vector<Real4> sr_tau_I_mu_i_Original;  ///< ISPH strain-rate, stress, inertia number, friction
    thrust::device_vector<Real3> bceAcc;                  ///< acceleration for boundary/rigid/flex body particles

    thrust::device_vector<int32_t> activityIdentifierOriginalD;          ///< active particle flags - unsorted
    thrust::device_vector<int32_t> activityIdentifierSortedD;            ///< active particle flags - sorted
    thrust::device_vector<int32_t> extendedActivityIdentifierOriginalD;  ///< active particle flags - unsorted
    thrust::device_vector<uint> prefixSumExtendedActivityIdD;            ///< prefix sum of extended particles
    thrust::device_vector<uint> activeListD;                             ///< active list of particles
    thrust::device_vector<uint> numNeighborsPerPart;                     ///< number of neighbors for each particle

    // List of all neighbors (indexed with information from numNeighborsPerPart)
    thrust::device_vector<uint> neighborList;    ///< neighbor list for all particles
    thrust::device_vector<uint> freeSurfaceIdD;  ///< identifiers for particles close to free surface
    thrust::device_vector<Real> posDivergenceD;  ///< divergence of the position field (basis of the free-surface test)

    thrust::device_vector<Real> courantViscousTimeStepD;  ///< Courant time step for viscosity
    thrust::device_vector<Real> accelerationTimeStepD;    ///< Courant time step for acceleration - unsorted

  private:
    // Memory management parameters
    uint m_max_extended_particles;  ///< Maximum number of extended particles seen so far
    uint m_resize_counter;          ///< Counter for number of resizes since last shrink
    float GROWTH_FACTOR;            ///< Buffer factor for growth (20%)
    float SHRINK_THRESHOLD;         ///< Shrink if using less than 50% of capacity
    uint SHRINK_INTERVAL;           ///< Shrink every N resizes
};

/// @} fsisph_physics

}  // namespace sph
}  // end namespace fsi
}  // end namespace chrono

#endif
