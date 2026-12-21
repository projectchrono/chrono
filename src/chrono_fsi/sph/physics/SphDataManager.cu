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
// Author: Milad Rakhsha, Arman Pazouki, Radu Serban
// =============================================================================
//
// Implementation of FSI system that includes all subclasses for proximity and
// force calculation, and time integration.
//
// =============================================================================

////#define DEBUG_LOG

#include <algorithm>

#include <thrust/execution_policy.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/iterator/constant_iterator.h>
#include <thrust/count.h>
#include <thrust/copy.h>
#include <thrust/fill.h>
#include <thrust/gather.h>
#include <thrust/for_each.h>
#include <thrust/functional.h>
#include <thrust/transform.h>
#include <thrust/partition.h>
#include <thrust/scatter.h>
#include <thrust/zip_function.h>

#include "chrono/utils/ChUtils.h"

#include "chrono_fsi/sph/physics/SphDataManager.cuh"
#include "chrono_fsi/sph/math/SphCustomMath.cuh"
#include "chrono_fsi/sph/utils/SphUtilsTypeConvert.cuh"

namespace chrono {
namespace fsi {
namespace sph {

//---------------------------------------------------------------------------------------

zipIterSphD SphMarkerDataD::iterator(int offset) {
    return thrust::make_zip_iterator(thrust::make_tuple(posRadD.begin() + offset, velMasD.begin() + offset, rhoPresMuD.begin() + offset, tauXxYyZzD.begin() + offset,
                                                        tauXyXzYzD.begin() + offset, pcEvSvD.begin() + offset));
}

void SphMarkerDataD::resize(size_t s) {
    posRadD.resize(s);
    velMasD.resize(s);
    rhoPresMuD.resize(s);
    tauXxYyZzD.resize(s);
    tauXyXzYzD.resize(s);
    pcEvSvD.resize(s);
}

zipIterSphH SphMarkerDataH::iterator(int offset) {
    return thrust::make_zip_iterator(thrust::make_tuple(posRadH.begin() + offset, velMasH.begin() + offset, rhoPresMuH.begin() + offset, tauXxYyZzH.begin() + offset,
                                                        tauXyXzYzH.begin() + offset, pcEvSvH.begin() + offset));
}

void SphMarkerDataH::resize(size_t s) {
    posRadH.resize(s);
    velMasH.resize(s);
    rhoPresMuH.resize(s);
    tauXxYyZzH.resize(s);
    tauXyXzYzH.resize(s);
    pcEvSvH.resize(s);
}

//---------------------------------------------------------------------------------------

zipIterRigidH FsiBodyStateH::iterator(int offset) {
    return thrust::make_zip_iterator(
        thrust::make_tuple(pos.begin() + offset, lin_vel.begin() + offset, lin_acc.begin() + offset, rot.begin() + offset, ang_vel.begin() + offset, ang_acc.begin() + offset));
}

void FsiBodyStateH::Resize(size_t s) {
    pos.resize(s);
    lin_vel.resize(s);
    lin_acc.resize(s);
    rot.resize(s);
    ang_vel.resize(s);
    ang_acc.resize(s);
}

zipIterRigidD FsiBodyStateD::iterator(int offset) {
    return thrust::make_zip_iterator(
        thrust::make_tuple(pos.begin() + offset, lin_vel.begin() + offset, lin_acc.begin() + offset, rot.begin() + offset, ang_vel.begin() + offset, ang_acc.begin() + offset));
}

void FsiBodyStateD::Resize(size_t s) {
    pos.resize(s);
    lin_vel.resize(s);
    lin_acc.resize(s);
    rot.resize(s);
    ang_vel.resize(s);
    ang_acc.resize(s);
}

void FsiBodyStateD::CopyFromH(const FsiBodyStateH& bodyStateH) {
    thrust::copy(bodyStateH.pos.begin(), bodyStateH.pos.end(), pos.begin());
    thrust::copy(bodyStateH.lin_vel.begin(), bodyStateH.lin_vel.end(), lin_vel.begin());
    thrust::copy(bodyStateH.lin_acc.begin(), bodyStateH.lin_acc.end(), lin_acc.begin());
    thrust::copy(bodyStateH.rot.begin(), bodyStateH.rot.end(), rot.begin());
    thrust::copy(bodyStateH.ang_vel.begin(), bodyStateH.ang_vel.end(), ang_vel.begin());
    thrust::copy(bodyStateH.ang_acc.begin(), bodyStateH.ang_acc.end(), ang_acc.begin());
}

FsiBodyStateD& FsiBodyStateD::operator=(const FsiBodyStateD& other) {
    if (this == &other) {
        return *this;
    }
    thrust::copy(other.pos.begin(), other.pos.end(), pos.begin());
    thrust::copy(other.lin_vel.begin(), other.lin_vel.end(), lin_vel.begin());
    thrust::copy(other.lin_acc.begin(), other.lin_acc.end(), lin_acc.begin());
    thrust::copy(other.rot.begin(), other.rot.end(), rot.begin());
    thrust::copy(other.ang_vel.begin(), other.ang_vel.end(), ang_vel.begin());
    thrust::copy(other.ang_acc.begin(), other.ang_acc.end(), ang_acc.begin());
    return *this;
}

//---------------------------------------------------------------------------------------

void FsiMeshStateH::Resize(size_t s, bool use_node_directions) {
    pos.resize(s);
    vel.resize(s);
    acc.resize(s);
    if (use_node_directions)
        dir.resize(s);
    has_node_directions = use_node_directions;
}

void FsiMeshStateD::Resize(size_t s, bool use_node_directions) {
    pos.resize(s);
    vel.resize(s);
    acc.resize(s);
    if (use_node_directions)
        dir.resize(s);
    has_node_directions = use_node_directions;
}

void FsiMeshStateD::CopyFromH(const FsiMeshStateH& meshStateH) {
    thrust::copy(meshStateH.pos.begin(), meshStateH.pos.end(), pos.begin());
    thrust::copy(meshStateH.vel.begin(), meshStateH.vel.end(), vel.begin());
    thrust::copy(meshStateH.acc.begin(), meshStateH.acc.end(), acc.begin());
}

void FsiMeshStateD::CopyDirectionsFromH(const FsiMeshStateH& meshStateH) {
    if (meshStateH.has_node_directions)
        thrust::copy(meshStateH.dir.begin(), meshStateH.dir.end(), dir.begin());
}

FsiMeshStateD& FsiMeshStateD::operator=(const FsiMeshStateD& other) {
    if (this == &other) {
        return *this;
    }
    thrust::copy(other.pos.begin(), other.pos.end(), pos.begin());
    thrust::copy(other.vel.begin(), other.vel.end(), vel.begin());
    thrust::copy(other.acc.begin(), other.acc.end(), acc.begin());
    if (other.has_node_directions)
        thrust::copy(other.dir.begin(), other.dir.end(), dir.begin());
    return *this;
}

//---------------------------------------------------------------------------------------

void ProximityDataD::resize(size_t s) {
    mapOriginalToSorted.resize(s);
}

//---------------------------------------------------------------------------------------

FsiDataManager::FsiDataManager(std::shared_ptr<ChFsiParamsSPH> params) : paramsH(params), has_ad(false) {
    countersH = chrono_types::make_shared<Counters>();

    sphMarkers_D = chrono_types::make_shared<SphMarkerDataD>();
    sortedSphMarkers1_D = chrono_types::make_shared<SphMarkerDataD>();
    sortedSphMarkers2_D = chrono_types::make_shared<SphMarkerDataD>();
    sphMarkers_H = chrono_types::make_shared<SphMarkerDataH>();

    fsiBodyState_D = chrono_types::make_shared<FsiBodyStateD>();
    fsiBodyState_H = chrono_types::make_shared<FsiBodyStateH>();

    fsiMesh1DState_D = chrono_types::make_shared<FsiMeshStateD>();
    fsiMesh1DState_H = chrono_types::make_shared<FsiMeshStateH>();
    fsiMesh2DState_D = chrono_types::make_shared<FsiMeshStateD>();
    fsiMesh2DState_H = chrono_types::make_shared<FsiMeshStateH>();

    markersProximity_D = chrono_types::make_shared<ProximityDataD>();

    gpuDeviceInfo = chrono_types::make_shared<GPUDeviceInfo>();

    // Resizing parameters
    m_max_extended_particles = 0;
    m_resize_counter = 0;
    GROWTH_FACTOR = 1.2f;
    SHRINK_THRESHOLD = 0.75f;
    SHRINK_INTERVAL = 50;
}

FsiDataManager::~FsiDataManager() {}

void FsiDataManager::AddSphParticle(Real3 pos, Real rho, Real pres, Real mu, Real3 vel, Real3 tau_diag, Real3 tau_offdiag, Real pc) {
    sphMarkers_H->posRadH.push_back(mR4(pos, paramsH->h));
    sphMarkers_H->velMasH.push_back(vel);
    sphMarkers_H->rhoPresMuH.push_back(mR4(rho, pres, mu, -1));

    if (paramsH->physics_problem == PhysicsProblem::CRM) {
        sphMarkers_H->tauXyXzYzH.push_back(tau_offdiag);
        sphMarkers_H->tauXxYyZzH.push_back(tau_diag);
        if (paramsH->rheology_model_crm == RheologyCRM::MCC) {
            // Initial condition from https://docs.itascacg.com/flac3d700/common/models/camclay/doc/modelcamclay.html#modelcamclay-ss1
            Real confining_stress = pres;
            Real p1 = 1000;
            Real Sv = paramsH->mcc_v_lambda - paramsH->mcc_lambda * std::log(pc / p1) + paramsH->mcc_kappa * std::log(pc / confining_stress);
            sphMarkers_H->pcEvSvH.push_back(mR3(pc, 0.0, Sv));
        }
    }
}

void FsiDataManager::AddBceMarker(MarkerType type, Real3 pos, Real3 vel) {
    sphMarkers_H->posRadH.push_back(mR4(pos, paramsH->h));
    sphMarkers_H->velMasH.push_back(vel);
    sphMarkers_H->rhoPresMuH.push_back(mR4(paramsH->rho0, paramsH->base_pressure, paramsH->mu0, GetMarkerCode(type)));

    if (paramsH->physics_problem == PhysicsProblem::CRM) {
        sphMarkers_H->tauXyXzYzH.push_back(mR3(0.0));
        sphMarkers_H->tauXxYyZzH.push_back(mR3(0.0));
        if (paramsH->rheology_model_crm == RheologyCRM::MCC) {
            //// TODO: Figure out how to initialize the correct Sv without putting the burden on the user
            sphMarkers_H->pcEvSvH.push_back(mR3(1e3, 0.0, 0.0));
        }
    }
}

void FsiDataManager::SetCounters(unsigned int num_fsi_bodies,
                                 unsigned int num_fsi_meshes1D,
                                 unsigned int num_fsi_nodes1D,
                                 unsigned int num_fsi_elements1D,
                                 unsigned int num_fsi_meshes2D,
                                 unsigned int num_fsi_nodes2D,
                                 unsigned int num_fsi_elements2D) {
    countersH->numFsiBodies = num_fsi_bodies;
    countersH->numExtendedParticles = 0;
    countersH->numFsiMeshes1D = num_fsi_meshes1D;
    countersH->numFsiMeshes2D = num_fsi_meshes2D;
    countersH->numFsiElements1D = num_fsi_elements1D;
    countersH->numFsiElements2D = num_fsi_elements2D;
    countersH->numFsiNodes1D = num_fsi_nodes1D;
    countersH->numFsiNodes2D = num_fsi_nodes2D;

    countersH->numGhostMarkers = 0;       // Number of ghost particles
    countersH->numHelperMarkers = 0;      // Number of helper particles
    countersH->numFluidMarkers = 0;       // Number of fluid SPH particles
    countersH->numBoundaryMarkers = 0;    // Number of boundary BCE markers
    countersH->numRigidMarkers = 0;       // Number of rigid BCE markers
    countersH->numMesh1DMarkers = 0;      // Number of flexible 1-D segment BCE markers
    countersH->numMesh2DMarkers = 0;      // Number of flexible 2-D face BCE markers
    countersH->numBceMarkers = 0;         // Total number of BCE markers
    countersH->numAllMarkers = 0;         // Total number of SPH + BCE particles
    countersH->startBoundaryMarkers = 0;  // Start index of the boundary BCE markers
    countersH->startRigidMarkers = 0;     // Start index of the rigid BCE markers
    countersH->startMesh1DMarkers = 0;    // Start index of the 1-D flexible BCE markers
    countersH->startMesh2DMarkers = 0;    // Start index of the 2-D flexible BCE markers

    size_t rSize = referenceArray.size();

    for (size_t i = 0; i < rSize; i++) {
        int4 rComp4 = referenceArray[i];
        int numMarkers = rComp4.y - rComp4.x;

        switch (rComp4.z) {
            case -3:
                countersH->numHelperMarkers += numMarkers;
                break;
            case -2:
                countersH->numGhostMarkers += numMarkers;
                break;
            case -1:
                countersH->numFluidMarkers += numMarkers;
                break;
            case 0:
                countersH->numBoundaryMarkers += numMarkers;
                break;
            case 1:
                countersH->numRigidMarkers += numMarkers;
                break;
            case 2:
                countersH->numMesh1DMarkers += numMarkers;
                break;
            case 3:
                countersH->numMesh2DMarkers += numMarkers;
                break;
            default:
                std::cerr << "ERROR SetCounters: particle type not defined." << std::endl;
                throw std::runtime_error("SetCounters: Particle type not defined.");
                break;
        }
    }

    countersH->numFluidMarkers += countersH->numGhostMarkers + countersH->numHelperMarkers;
    countersH->numBceMarkers = countersH->numBoundaryMarkers + countersH->numRigidMarkers +  //
                               countersH->numMesh1DMarkers + countersH->numMesh2DMarkers;
    countersH->numAllMarkers = countersH->numFluidMarkers + countersH->numBceMarkers;

    countersH->startBoundaryMarkers = countersH->numFluidMarkers;
    countersH->startRigidMarkers = countersH->startBoundaryMarkers + countersH->numBoundaryMarkers;
    countersH->startMesh1DMarkers = countersH->startRigidMarkers + countersH->numRigidMarkers;
    countersH->startMesh2DMarkers = countersH->startMesh1DMarkers + countersH->numMesh1DMarkers;
}

struct sphTypeCompEqual {
    __host__ bool operator()(const Real4& o1, const Real4& o2) const { return o1.w == o2.w; }
};

void FsiDataManager::ConstructReferenceArray() {
    auto numAllMarkers = sphMarkers_H->rhoPresMuH.size();

    thrust::host_vector<int> numComponentMarkers(numAllMarkers);
    thrust::fill(numComponentMarkers.begin(), numComponentMarkers.end(), 1);
    thrust::host_vector<Real4> dummyRhoPresMuH = sphMarkers_H->rhoPresMuH;

    auto new_end = thrust::reduce_by_key(thrust::host,                                    // execution policy
                                         dummyRhoPresMuH.begin(), dummyRhoPresMuH.end(),  // keys first, last
                                         numComponentMarkers.begin(),                     // values first
                                         dummyRhoPresMuH.begin(),                         // keys out
                                         numComponentMarkers.begin(),                     // values out
                                         sphTypeCompEqual());

    size_t numberOfComponents = new_end.first - dummyRhoPresMuH.begin();

    dummyRhoPresMuH.resize(numberOfComponents);
    numComponentMarkers.resize(numberOfComponents);

    referenceArray.clear();
    referenceArray_FEA.clear();

    // Loop through all components loading referenceArray and referenceArray_FEA
    int start_index = 0;
    for (size_t i = 0; i < numberOfComponents; i++) {
        int compType = (int)std::floor(dummyRhoPresMuH[i].w + .1);
        int phaseType = -1;
        if (compType == -3) {
            phaseType = -1;  // For helper
        } else if (compType == -2) {
            phaseType = -1;  // For ghost
        } else if (compType == -1) {
            phaseType = -1;  // For fluid/granular
        } else if (compType == 0) {
            phaseType = 0;  // For boundary
        } else if (compType == 1) {
            phaseType = 1;  // For rigid
        } else if (compType == 2) {
            phaseType = 1;  // For 1D cable elements
        } else if (compType == 3) {
            phaseType = 1;  // For 2D shell elements
        } else {
            phaseType = 1;
        }
        auto new_entry = mI4(start_index, start_index + numComponentMarkers[i], compType, phaseType);
        start_index += numComponentMarkers[i];

        referenceArray.push_back(new_entry);
        if (compType == 2 || compType == 3)
            referenceArray_FEA.push_back(new_entry);
    }

    dummyRhoPresMuH.clear();
    numComponentMarkers.clear();
}

void FsiDataManager::ResetData() {
    auto zero4 = mR4(0);
    auto zero3 = mR3(0);

    thrust::fill(derivVelRhoD.begin(), derivVelRhoD.end(), zero4);
    thrust::fill(derivVelRhoOriginalD.begin(), derivVelRhoOriginalD.end(), zero4);
    thrust::fill(freeSurfaceIdD.begin(), freeSurfaceIdD.end(), 0);
    thrust::fill(posDivergenceD.begin(), posDivergenceD.end(), Real(0));

    thrust::fill(vel_XSPH_D.begin(), vel_XSPH_D.end(), zero3);

    if (paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH)
        thrust::fill(sr_tau_I_mu_i.begin(), sr_tau_I_mu_i.end(), zero4);

    //// TODO: ISPH only
    thrust::fill(bceAcc.begin(), bceAcc.end(), zero3);

    //// TODO: CRM only
    thrust::fill(derivTauXxYyZzD.begin(), derivTauXxYyZzD.end(), zero3);
    thrust::fill(derivTauXyXzYzD.begin(), derivTauXyXzYzD.end(), zero3);

    //// Time step vectors
    thrust::fill(courantViscousTimeStepD.begin(), courantViscousTimeStepD.end(), std::numeric_limits<Real>::max());
    thrust::fill(accelerationTimeStepD.begin(), accelerationTimeStepD.end(), std::numeric_limits<Real>::max());
}

// ------------------------------------------------------------------------------

void FsiDataManager::ResizeArrays(uint numExtended) {
    bool should_shrink = false;
    m_resize_counter++;

    // On first allocation or if we exceed current capacity, grow with buffer
    if (numExtended > m_max_extended_particles) {
        // Add buffer for future growth
        uint new_capacity = static_cast<uint>(numExtended * GROWTH_FACTOR);

        // Reserve space in all arrays
        markersProximity_D->gridMarkerHashD.reserve(new_capacity);
        markersProximity_D->gridMarkerIndexD.reserve(new_capacity);
        sortedSphMarkers2_D->posRadD.reserve(new_capacity);
        sortedSphMarkers2_D->velMasD.reserve(new_capacity);
        sortedSphMarkers2_D->rhoPresMuD.reserve(new_capacity);
        sortedSphMarkers2_D->tauXxYyZzD.reserve(new_capacity);
        sortedSphMarkers2_D->tauXyXzYzD.reserve(new_capacity);
        sortedSphMarkers2_D->pcEvSvD.reserve(new_capacity);
        sortedSphMarkers1_D->posRadD.reserve(new_capacity);
        sortedSphMarkers1_D->velMasD.reserve(new_capacity);
        sortedSphMarkers1_D->rhoPresMuD.reserve(new_capacity);
        sortedSphMarkers1_D->tauXxYyZzD.reserve(new_capacity);
        sortedSphMarkers1_D->tauXyXzYzD.reserve(new_capacity);
        sortedSphMarkers1_D->pcEvSvD.reserve(new_capacity);
        freeSurfaceIdD.reserve(new_capacity);
        posDivergenceD.reserve(new_capacity);
        vel_XSPH_D.reserve(new_capacity);
        courantViscousTimeStepD.reserve(new_capacity);
        accelerationTimeStepD.reserve(new_capacity);

        m_max_extended_particles = new_capacity;
    }

    // Check if we should shrink based on counter and memory usage
    if (m_resize_counter >= SHRINK_INTERVAL) {
        float usage_ratio = float(numExtended) / markersProximity_D->gridMarkerHashD.capacity();
        should_shrink = (usage_ratio < SHRINK_THRESHOLD);
        m_resize_counter = 0;
    }

    // Always resize to actual size needed
    markersProximity_D->gridMarkerHashD.resize(numExtended);
    markersProximity_D->gridMarkerIndexD.resize(numExtended);
    sortedSphMarkers2_D->posRadD.resize(numExtended);
    sortedSphMarkers2_D->velMasD.resize(numExtended);
    sortedSphMarkers2_D->rhoPresMuD.resize(numExtended);
    sortedSphMarkers2_D->tauXxYyZzD.resize(numExtended);
    sortedSphMarkers2_D->tauXyXzYzD.resize(numExtended);
    sortedSphMarkers2_D->pcEvSvD.resize(numExtended);
    sortedSphMarkers1_D->posRadD.resize(numExtended);
    sortedSphMarkers1_D->velMasD.resize(numExtended);
    sortedSphMarkers1_D->rhoPresMuD.resize(numExtended);
    sortedSphMarkers1_D->tauXxYyZzD.resize(numExtended);
    sortedSphMarkers1_D->tauXyXzYzD.resize(numExtended);
    sortedSphMarkers1_D->pcEvSvD.resize(numExtended);
    derivVelRhoD.resize(numExtended);
    derivTauXxYyZzD.resize(numExtended);
    derivTauXyXzYzD.resize(numExtended);
    freeSurfaceIdD.resize(numExtended);
    posDivergenceD.resize(numExtended);
    vel_XSPH_D.resize(numExtended);
    courantViscousTimeStepD.resize(numExtended);
    accelerationTimeStepD.resize(numExtended);
    // Only shrink periodically if needed
    if (should_shrink) {
        markersProximity_D->gridMarkerHashD.shrink_to_fit();
        markersProximity_D->gridMarkerIndexD.shrink_to_fit();
        sortedSphMarkers2_D->posRadD.shrink_to_fit();
        sortedSphMarkers2_D->velMasD.shrink_to_fit();
        sortedSphMarkers2_D->rhoPresMuD.shrink_to_fit();
        sortedSphMarkers2_D->tauXxYyZzD.shrink_to_fit();
        sortedSphMarkers2_D->tauXyXzYzD.shrink_to_fit();
        sortedSphMarkers2_D->pcEvSvD.shrink_to_fit();
        sortedSphMarkers1_D->posRadD.shrink_to_fit();
        sortedSphMarkers1_D->velMasD.shrink_to_fit();
        sortedSphMarkers1_D->rhoPresMuD.shrink_to_fit();
        sortedSphMarkers1_D->tauXxYyZzD.shrink_to_fit();
        sortedSphMarkers1_D->tauXyXzYzD.shrink_to_fit();
        sortedSphMarkers1_D->pcEvSvD.shrink_to_fit();
        derivVelRhoD.shrink_to_fit();
        derivTauXxYyZzD.shrink_to_fit();
        derivTauXyXzYzD.shrink_to_fit();
        freeSurfaceIdD.shrink_to_fit();
        posDivergenceD.shrink_to_fit();
        vel_XSPH_D.shrink_to_fit();
        courantViscousTimeStepD.shrink_to_fit();
        accelerationTimeStepD.shrink_to_fit();
        // Update max particles to match new capacity
        m_max_extended_particles = (uint)markersProximity_D->gridMarkerHashD.capacity();
    }
}

//--------------------------------------------------------------------------------------------------------------------------------

void FsiDataManager::Initialize(unsigned int num_fsi_bodies,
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
                                NodeDirections node_directions_mode) {
    const auto num_worlds = world_plan.ends.empty() ? 1u : static_cast<unsigned int>(world_plan.ends.size());
    if (num_worlds > 1) {
        if (paramsH->physics_problem != PhysicsProblem::CRM || paramsH->use_variable_time_step || paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH)
            throw std::invalid_argument("Batched CRM requires fixed-step explicit integration.");
        if (sphMarkers_H->rhoPresMuH.size() > INT_MAX)
            throw std::overflow_error("CRM batch exceeds the marker index range.");
    }
    ConstructReferenceArray();
    const auto input_size = sphMarkers_H->rhoPresMuH.size();
    auto expected = input_size;
    if (num_worlds > 1) {
        // The host holds only the distinct beds and all the moving markers. Expand the
        // reference ranges to their final device offsets before computing any counters.
        const auto total = world_plan.ends.back();
        const auto fixed = world_plan.input_soil + world_plan.input_walls;
        if (input_size < fixed || total.bodies != num_fsi_bodies || total.nodes1D != num_fsi_nodes1D || total.nodes2D != num_fsi_nodes2D ||
            total.markers1D != flex1D_BCEsolids_H.size() || total.markers2D != flex2D_BCEsolids_H.size())
            throw std::invalid_argument("Invalid CRM batch input sizes");
        expected = input_size - fixed + total.soil + total.walls;
        if (expected > INT_MAX)
            throw std::overflow_error("CRM batch exceeds the marker index range");
        int previous = -2;
        int offset = 0;
        referenceArray_FEA.clear();
        for (auto& group : referenceArray) {
            if (group.z <= previous || group.z > 3)
                throw std::invalid_argument("Expected CRM soil, fixed, rigid, 1D and 2D BCEs in that order.");
            const auto length = static_cast<unsigned int>(group.y - group.x);
            if ((group.z == -1 && length != world_plan.input_soil) || (group.z == 0 && length != world_plan.input_walls))
                throw std::invalid_argument("Incorrect CRM terrain template dimensions");
            group.x = offset;
            offset += group.z == -1 ? total.soil : (group.z == 0 ? total.walls : length);
            group.y = offset;
            if (group.z >= 2)
                referenceArray_FEA.push_back(group);
            previous = group.z;
        }
        if (!world_plan.uniform)
            world_ends_D.assign(world_plan.ends.begin(), world_plan.ends.end());
    }
    SetCounters(num_fsi_bodies, num_fsi_meshes1D, num_fsi_nodes1D, num_fsi_elements1D, num_fsi_meshes2D, num_fsi_nodes2D, num_fsi_elements2D);
    countersH->worlds =
        SphWorldLayout::Create(num_worlds, countersH->numFluidMarkers, countersH->numBoundaryMarkers, num_fsi_bodies, paramsH->gridSize,
                               world_ends_D.empty() ? nullptr : thrust::raw_pointer_cast(world_ends_D.data()), countersH->startMesh1DMarkers, countersH->startMesh2DMarkers);
    const auto& num_all_markers = countersH->numAllMarkers;

    if (num_all_markers != expected) {
        std::cerr << "ERROR (Initialize): mismatch in total number of markers." << std::endl;
        throw std::runtime_error("Mismatch in total number of markers.");
    }

    sphMarkers_D->resize(num_all_markers);
    sphMarkers_H->resize(input_size);
    markersProximity_D->resize(num_all_markers);

    derivVelRhoOriginalD.resize(num_all_markers);  // unsorted

    if (paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH) {
        Real tiny = Real(1e-20);
        vis_vel_SPH_D.resize(num_all_markers, mR3(tiny));
        sr_tau_I_mu_i.resize(num_all_markers, mR4(tiny));           // sorted
        sr_tau_I_mu_i_Original.resize(num_all_markers, mR4(tiny));  // unsorted
    }

    //// TODO: why is this sized for both WCSPH and ISPH?!?
    bceAcc.resize(num_all_markers, mR3(0));  // Rigid/flex body accelerations from motion

    activityIdentifierOriginalD.resize(num_all_markers, 1);
    activityIdentifierSortedD.resize(num_all_markers, 1);
    extendedActivityIdentifierOriginalD.resize(num_all_markers, 1);
    prefixSumExtendedActivityIdD.resize(num_all_markers, 1);
    activeListD.resize(num_all_markers, 1);

    // Number of neighbors for the particle of given index
    numNeighborsPerPart.resize(num_all_markers + 1, 0);

    auto copy = [](auto first, auto n, auto dest) { thrust::copy_n(first, n, dest); };
    world_plan.Upload(sphMarkers_H->posRadH, sphMarkers_D->posRadD, copy);
    world_plan.Upload(sphMarkers_H->velMasH, sphMarkers_D->velMasD, copy);
    world_plan.Upload(sphMarkers_H->rhoPresMuH, sphMarkers_D->rhoPresMuD, copy);
    world_plan.Upload(sphMarkers_H->tauXxYyZzH, sphMarkers_D->tauXxYyZzD, copy);
    world_plan.Upload(sphMarkers_H->tauXyXzYzH, sphMarkers_D->tauXyXzYzD, copy);
    world_plan.Upload(sphMarkers_H->pcEvSvH, sphMarkers_D->pcEvSvD, copy);

    fsiBodyState_D->Resize(num_fsi_bodies);
    fsiBodyState_H->Resize(num_fsi_bodies);

    rigid_FSI_ForcesD.resize(num_fsi_bodies);
    rigid_FSI_TorquesD.resize(num_fsi_bodies);

    bool use_node_directions = (node_directions_mode != NodeDirections::NONE);
    fsiMesh1DState_D->Resize(num_fsi_nodes1D, use_node_directions);
    fsiMesh1DState_H->Resize(num_fsi_nodes1D, use_node_directions);
    fsiMesh2DState_D->Resize(num_fsi_nodes2D, use_node_directions);
    fsiMesh2DState_H->Resize(num_fsi_nodes2D, use_node_directions);

    flex1D_FSIforces_D.resize(num_fsi_nodes1D);
    flex2D_FSIforces_D.resize(num_fsi_nodes2D);

    // Load solid active boxes (on host, expressed in local frames).
    // Convert the AABBs in the argument vectors to use thrust host vectors, calculate the extended AABBs
    // (inflated by an envelope based on the SPH kernel length), and set the boolean flag indicating whether
    // an AABB is valid or inverted.

    has_ad = ad_defined;

    if (has_ad) {
        static_assert(std::is_trivially_copyable_v<ActiveDomain>);
        static_assert(std::is_standard_layout_v<ActiveDomain>);
        ChAssertAlways(ad_body.size() == num_fsi_bodies);
        ChAssertAlways(ad_node1D.size() == num_fsi_nodes1D);
        ChAssertAlways(ad_node2D.size() == num_fsi_nodes2D);

        Real3 envelope = mR3(2 * paramsH->h_multiplier * paramsH->h);

        if (num_fsi_bodies > 0) {
            ad_body_H.resize(num_fsi_bodies);
            ad_body_D.resize(num_fsi_bodies);
            for (size_t i = 0; i < num_fsi_bodies; i++) {
                Real3 a_min = ToReal3(ad_body[i].min);
                Real3 a_max = ToReal3(ad_body[i].max);
                Real3 e_min = a_min - envelope;
                Real3 e_max = a_max + envelope;
                ActiveDomain ab({ad_body[i].IsInverted(), a_min, a_max, e_min, e_max});
                ad_body_H[i] = ab;
            }
        }

        if (num_fsi_meshes1D > 0) {
            ad_node1D_H.resize(num_fsi_nodes1D);
            ad_node1D_D.resize(num_fsi_nodes1D);
            for (size_t i = 0; i < num_fsi_nodes1D; i++) {
                Real3 a_min = ToReal3(ad_node1D[i].min);
                Real3 a_max = ToReal3(ad_node1D[i].max);
                Real3 e_min = a_min - envelope;
                Real3 e_max = a_max + envelope;
                ActiveDomain ab({ad_node1D[i].IsInverted(), a_min, a_max, e_min, e_max});
                ad_node1D_H[i] = ab;
            }
        }

        if (num_fsi_meshes2D > 0) {
            ad_node2D_H.resize(num_fsi_nodes2D);
            ad_node2D_D.resize(num_fsi_nodes2D);
            for (size_t i = 0; i < num_fsi_nodes2D; i++) {
                Real3 a_min = ToReal3(ad_node2D[i].min);
                Real3 a_max = ToReal3(ad_node2D[i].max);
                Real3 e_min = a_min - envelope;
                Real3 e_max = a_max + envelope;
                ActiveDomain ab({ad_node2D[i].IsInverted(), a_min, a_max, e_min, e_max});
                ad_node2D_H[i] = ab;
            }
        }
    }
}

// Transform the AABB defined by (min, max) - expressed in a local frame - to the absolute frame defined by (pos, rot),
// using the algorithm of Jim Arvo (Graphics Gems, 1990): for each output axis, accumulate the min/max contribution of
// each input axis after applying the corresponding row of the rotation matrix built from the quaternion rot.
// If the input AABB is inverted (invalid), the output is set to a fresh inverted AABB and the frame transform is not evaluated.
static void TransformAABB(bool inverted, const Real3& min, const Real3& max, const Real3& pos, const Real4& rot, Real3& out_min, Real3& out_max) {
    if (inverted) {
        out_min = mR3(+Real_max);
        out_max = mR3(-Real_max);
        return;
    }

    // Rows of the rotation matrix corresponding to rot (same convention as RotationMatrixFromQuaternion)
    const Real3 R[3] = {2 * mR3(Real(0.5) - rot.z * rot.z - rot.w * rot.w, rot.y * rot.z - rot.x * rot.w, rot.y * rot.w + rot.x * rot.z),
                        2 * mR3(rot.y * rot.z + rot.x * rot.w, Real(0.5) - rot.y * rot.y - rot.w * rot.w, rot.z * rot.w - rot.x * rot.y),
                        2 * mR3(rot.y * rot.w - rot.x * rot.z, rot.z * rot.w + rot.x * rot.y, Real(0.5) - rot.y * rot.y - rot.z * rot.z)};

    out_min = pos;
    out_max = pos;

    for (int irow = 0; irow < 3; irow++) {
        for (int icol = 0; icol < 3; icol++) {
            Real a = Get(R[irow], icol) * Get(min, icol);
            Real b = Get(R[irow], icol) * Get(max, icol);
            Get(out_min, irow) += a < b ? a : b;
            Get(out_max, irow) += a < b ? b : a;
        }
    }
}

void FsiDataManager::UpdateActiveDomains() {
    if (!has_ad)
        return;

    auto num_bodies = countersH->numFsiBodies;
    auto num_meshes1D = countersH->numFsiMeshes1D;
    auto num_meshes2D = countersH->numFsiMeshes2D;
    auto num_nodes1D = countersH->numFsiNodes1D;
    auto num_nodes2D = countersH->numFsiNodes2D;

    // The host arrays (ad_body_H, ad_node1D_H, and ad_node2D_H) contain AABB, expressed in
    // the local frames for bodies and nodes. Re-express these AABBs in the absolute frame
    // (shifting by the current position of the associated object) and copy to device vectors.

    if (num_bodies > 0) {
        thrust::host_vector<ActiveDomain> abs_ad_body_H(ad_body_H.size());
        for (size_t ib = 0; ib < num_bodies; ib++) {
            const Real3& pos = fsiBodyState_H->pos[ib];
            const Real4& rot = fsiBodyState_H->rot[ib];
            abs_ad_body_H[ib].inverted = ad_body_H[ib].inverted;
            TransformAABB(ad_body_H[ib].inverted, ad_body_H[ib].a_min, ad_body_H[ib].a_max, pos, rot, abs_ad_body_H[ib].a_min, abs_ad_body_H[ib].a_max);
            TransformAABB(ad_body_H[ib].inverted, ad_body_H[ib].e_min, ad_body_H[ib].e_max, pos, rot, abs_ad_body_H[ib].e_min, abs_ad_body_H[ib].e_max);
        }
        ad_body_D = abs_ad_body_H;
    }

    if (num_meshes1D > 0) {
        thrust::host_vector<ActiveDomain> abs_ad_node1D_H(ad_node1D_H.size());
        for (size_t in = 0; in < num_nodes1D; in++) {
            const Real3& pos = fsiMesh1DState_H->pos[in];
            abs_ad_node1D_H[in].inverted = ad_node1D_H[in].inverted;
            abs_ad_node1D_H[in].a_min = ad_node1D_H[in].a_min + pos;
            abs_ad_node1D_H[in].a_max = ad_node1D_H[in].a_max + pos;
            abs_ad_node1D_H[in].e_min = ad_node1D_H[in].e_min + pos;
            abs_ad_node1D_H[in].e_max = ad_node1D_H[in].e_max + pos;
        }
        ad_node1D_D = abs_ad_node1D_H;
    }

    if (num_meshes2D > 0) {
        thrust::host_vector<ActiveDomain> abs_ad_node2D_H(ad_node2D_H.size());
        for (size_t in = 0; in < num_nodes2D; in++) {
            const Real3& pos = fsiMesh2DState_H->pos[in];
            abs_ad_node2D_H[in].inverted = ad_node2D_H[in].inverted;
            abs_ad_node2D_H[in].a_min = ad_node2D_H[in].a_min + pos;
            abs_ad_node2D_H[in].a_max = ad_node2D_H[in].a_max + pos;
            abs_ad_node2D_H[in].e_min = ad_node2D_H[in].e_min + pos;
            abs_ad_node2D_H[in].e_max = ad_node2D_H[in].e_max + pos;
        }
        ad_node2D_D = abs_ad_node2D_H;
    }
}

//--------------------------------------------------------------------------------------------------------------------------------

struct extract_functor {
    extract_functor() {}
    __device__ Real3 operator()(const Real4& x) const { return mR3(x); }
};

struct extract_scale_functor {
    extract_scale_functor(Real a) : m_a(a) {}
    __device__ Real3 operator()(const Real4& x) const { return m_a * mR3(x); }
    const Real m_a;
};

std::pair<size_t, size_t> FsiDataManager::GetMarkerRange(MarkerGroup group) const {
    switch (group) {
        case MarkerGroup::FLUID:
            return {0, countersH->numFluidMarkers};
        case MarkerGroup::SOLID:
            return {countersH->startRigidMarkers, countersH->numAllMarkers};
        default:
            return {0, countersH->numAllMarkers};
    }
}

// Copy the specified range of a device array of Real4 to a host array of Real3, scaling each entry.
static std::vector<Real3> CopyRange(const thrust::device_vector<Real4>& data4_D, std::pair<size_t, size_t> range, Real scale = 1) {
    thrust::device_vector<Real3> data_D(range.second - range.first);
    thrust::transform(data4_D.begin() + range.first, data4_D.begin() + range.second, data_D.begin(), extract_scale_functor(scale));
    std::vector<Real3> data_H(data_D.size());
    thrust::copy(data_D.begin(), data_D.end(), data_H.begin());
    return data_H;
}

// Copy the specified range of a device array of Real3 to a host array.
static std::vector<Real3> CopyRange(const thrust::device_vector<Real3>& data_D, std::pair<size_t, size_t> range) {
    std::vector<Real3> data_H(range.second - range.first);
    thrust::copy(data_D.begin() + range.first, data_D.begin() + range.second, data_H.begin());
    return data_H;
}

std::vector<Real3> FsiDataManager::GetPositions(MarkerGroup group) {
    return CopyRange(sphMarkers_D->posRadD, GetMarkerRange(group));
}

std::vector<Real3> FsiDataManager::GetVelocities(MarkerGroup group) {
    auto range = GetMarkerRange(group);
    const auto& vel_D = sphMarkers_D->velMasD;
    std::vector<Real3> vel_H(range.second - range.first);
    thrust::copy(vel_D.begin() + range.first, vel_D.begin() + range.second, vel_H.begin());
    return vel_H;
}

std::vector<Real3> FsiDataManager::GetSphAccelerations(MarkerGroup group) {
    // With implicit SPH, the derivatives hold the force on each marker rather than its acceleration
    Real scale = (paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH) ? 1 / paramsH->markerMass : 1;
    auto range = GetMarkerRange(group);
    auto acc_H = CopyRange(derivVelRhoOriginalD, range, scale);

    // Zero the entries of all BCE markers
    if (range.second > countersH->numFluidMarkers) {
        size_t first_bce = std::max(range.first, countersH->numFluidMarkers);
        std::fill(acc_H.begin() + (first_bce - range.first), acc_H.end(), mR3(0));
    }
    return acc_H;
}

std::vector<Real3> FsiDataManager::GetForces(MarkerGroup group) {
    // With implicit SPH, the derivatives hold the force on each marker; otherwise they hold the force per unit mass
    Real scale = (paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH) ? 1 : paramsH->markerMass;
    auto range = GetMarkerRange(group);
    auto frc_H = CopyRange(derivVelRhoOriginalD, range, scale);

    // Zero the entries of BCE markers on fixed boundaries, where the fluid force is not calculated
    size_t first_wall = std::max(range.first, countersH->startBoundaryMarkers);
    size_t last_wall = std::min(range.second, countersH->startRigidMarkers);
    if (first_wall < last_wall)
        std::fill(frc_H.begin() + (first_wall - range.first), frc_H.begin() + (last_wall - range.first), mR3(0));
    return frc_H;
}

std::vector<Real3> FsiDataManager::GetProperties(MarkerGroup group) {
    return CopyRange(sphMarkers_D->rhoPresMuD, GetMarkerRange(group));
}

std::vector<Real3> FsiDataManager::GetStressDiagonal(MarkerGroup group) {
    return CopyRange(sphMarkers_D->tauXxYyZzD, GetMarkerRange(group));
}

std::vector<Real3> FsiDataManager::GetStressOffDiagonal(MarkerGroup group) {
    return CopyRange(sphMarkers_D->tauXyXzYzD, GetMarkerRange(group));
}

// Predicate selecting the markers whose free-surface flag is meaningful: active fluid particles.
// Marker state is provided as a (activity identifier, rhoPresMu) tuple, both in sorted order.
struct report_free_surface_functor {
    __host__ __device__ bool operator()(const thrust::tuple<int32_t, Real4>& state) const { return thrust::get<0>(state) == 1 && IsFluidParticle(thrust::get<1>(state).w); }
};

std::vector<int> FsiDataManager::GetFreeSurfaceFlags(MarkerGroup group) {
    // The flags are calculated and stored in sorted order; scatter them back to original marker order through the
    // sort map. Markers that are filtered out keep the initial zero: BCE markers, inactive particles, and any
    // marker beyond the extended set.
    thrust::device_vector<int> flags_D(countersH->numAllMarkers, 0);

    auto marker_state = thrust::make_zip_iterator(thrust::make_tuple(activityIdentifierSortedD.begin(), sortedSphMarkers2_D->rhoPresMuD.begin()));

    thrust::scatter_if(freeSurfaceIdD.begin(), freeSurfaceIdD.begin() + countersH->numExtendedParticles,  //
                       markersProximity_D->gridMarkerIndexD.begin(),                                      //
                       thrust::make_transform_iterator(marker_state, report_free_surface_functor()),      //
                       flags_D.begin());                                                                  //

    // Copy the requested range to output
    auto range = GetMarkerRange(group);
    std::vector<int> flags_H(range.second - range.first);
    thrust::copy(flags_D.begin() + range.first, flags_D.begin() + range.second, flags_H.begin());
    return flags_H;
}

//--------------------------------------------------------------------------------------------------------------------------------

std::vector<Real3> FsiDataManager::GetPositions(const std::vector<int>& indices) {
    thrust::device_vector<int> indices_D(indices.begin(), indices.end());

    // Gather the specified positions and drop the radius
    const auto& allpos4_D = sphMarkers_D->posRadD;
    thrust::device_vector<Real4> pos4_D(indices.size());
    thrust::gather(thrust::device, indices_D.begin(), indices_D.end(), allpos4_D.begin(), pos4_D.begin());
    thrust::device_vector<Real3> pos_D(indices.size());
    thrust::transform(pos4_D.begin(), pos4_D.end(), pos_D.begin(), extract_functor());

    std::vector<Real3> pos_H(pos_D.size());
    thrust::copy(pos_D.begin(), pos_D.end(), pos_H.begin());
    return pos_H;
}

std::vector<Real3> FsiDataManager::GetVelocities(const std::vector<int>& indices) {
    thrust::device_vector<int> indices_D(indices.begin(), indices.end());

    // Gather the specified velocities
    const auto& allvel_D = sphMarkers_D->velMasD;
    thrust::device_vector<Real3> vel_D(indices.size());
    thrust::gather(thrust::device, indices_D.begin(), indices_D.end(), allvel_D.begin(), vel_D.begin());

    std::vector<Real3> vel_H(vel_D.size());
    thrust::copy(vel_D.begin(), vel_D.end(), vel_H.begin());
    return vel_H;
}

//--------------------------------------------------------------------------------------------------------------------------------

std::vector<Real3> FsiDataManager::GetRigidForces() {
    std::vector<Real3> out_H(rigid_FSI_ForcesD.size());
    thrust::copy(rigid_FSI_ForcesD.begin(), rigid_FSI_ForcesD.end(), out_H.begin());
    return out_H;
}

std::vector<Real3> FsiDataManager::GetRigidTorques() {
    std::vector<Real3> out_H(rigid_FSI_TorquesD.size());
    thrust::copy(rigid_FSI_TorquesD.begin(), rigid_FSI_TorquesD.end(), out_H.begin());
    return out_H;
}

std::vector<Real3> FsiDataManager::GetMesh1DForces() {
    std::vector<Real3> out_H(flex1D_FSIforces_D.size());
    thrust::copy(flex1D_FSIforces_D.begin(), flex1D_FSIforces_D.end(), out_H.begin());
    return out_H;
}

std::vector<Real3> FsiDataManager::GetMesh2DForces() {
    std::vector<Real3> out_H(flex2D_FSIforces_D.size());
    thrust::copy(flex2D_FSIforces_D.begin(), flex2D_FSIforces_D.end(), out_H.begin());
    return out_H;
}

//--------------------------------------------------------------------------------------------------------------------------------

struct in_box {
    in_box() {}

    __device__ bool operator()(const Real4 v) const {
        // Convert location in box frame
        auto d = mR3(v) - pos;
        auto w = mR3(                              //
            ax.x * d.x + ax.y * d.y + ax.z * d.z,  //
            ay.x * d.x + ay.y * d.y + ay.z * d.z,  //
            az.x * d.x + az.y * d.y + az.z * d.z   //
        );
        // Check w between all box limits
        return (w.x >= -hsize.x && w.x <= +hsize.x) && (w.y >= -hsize.y && w.y <= +hsize.y) && (w.z >= -hsize.z && w.z <= +hsize.z);
    }

    Real3 hsize;
    Real3 pos;
    Real3 ax;
    Real3 ay;
    Real3 az;
};

std::vector<int> FsiDataManager::FindParticlesInBox(MarkerGroup group, const Real3& hsize, const Real3& pos, const Real3& ax, const Real3& ay, const Real3& az) {
    auto range = GetMarkerRange(group);
    const auto& pos_D = sphMarkers_D->posRadD;

    // Extract indices of markers in the specified group that are inside the OBB
    thrust::device_vector<int> indices_D(range.second - range.first);
    in_box predicate;
    predicate.hsize = hsize;
    predicate.pos = pos;
    predicate.ax = ax;
    predicate.ay = ay;
    predicate.az = az;
    auto end = thrust::copy_if(thrust::device,                                                                                       //
                               thrust::counting_iterator<int>((int)range.first), thrust::counting_iterator<int>((int)range.second),  //
                               pos_D.begin() + range.first,                                                                          //
                               indices_D.begin(),                                                                                    //
                               predicate);

    // Copy to output
    std::vector<int> indices_H(end - indices_D.begin());
    thrust::copy(indices_D.begin(), end, indices_H.begin());
    return indices_H;
}

size_t FsiDataManager::GetCurrentGPUMemoryUsage() const {
    size_t total_bytes = world_ends_D.capacity() * sizeof(SphWorldEnd);

    // SPH marker data
    total_bytes += sphMarkers_D->posRadD.capacity() * sizeof(Real4);
    total_bytes += sphMarkers_D->velMasD.capacity() * sizeof(Real3);
    total_bytes += sphMarkers_D->rhoPresMuD.capacity() * sizeof(Real4);
    total_bytes += sphMarkers_D->tauXxYyZzD.capacity() * sizeof(Real3);
    total_bytes += sphMarkers_D->tauXyXzYzD.capacity() * sizeof(Real3);
    total_bytes += sphMarkers_D->pcEvSvD.capacity() * sizeof(Real3);

    // Sorted SPH marker data (state 1)
    total_bytes += sortedSphMarkers1_D->posRadD.capacity() * sizeof(Real4);
    total_bytes += sortedSphMarkers1_D->velMasD.capacity() * sizeof(Real3);
    total_bytes += sortedSphMarkers1_D->rhoPresMuD.capacity() * sizeof(Real4);
    total_bytes += sortedSphMarkers1_D->tauXxYyZzD.capacity() * sizeof(Real3);
    total_bytes += sortedSphMarkers1_D->tauXyXzYzD.capacity() * sizeof(Real3);
    total_bytes += sortedSphMarkers1_D->pcEvSvD.capacity() * sizeof(Real3);

    // Sorted SPH marker data (state 2)
    total_bytes += sortedSphMarkers2_D->posRadD.capacity() * sizeof(Real4);
    total_bytes += sortedSphMarkers2_D->velMasD.capacity() * sizeof(Real3);
    total_bytes += sortedSphMarkers2_D->rhoPresMuD.capacity() * sizeof(Real4);
    total_bytes += sortedSphMarkers2_D->tauXxYyZzD.capacity() * sizeof(Real3);
    total_bytes += sortedSphMarkers2_D->tauXyXzYzD.capacity() * sizeof(Real3);
    total_bytes += sortedSphMarkers2_D->pcEvSvD.capacity() * sizeof(Real3);
    // Proximity data
    total_bytes += markersProximity_D->gridMarkerHashD.capacity() * sizeof(uint);
    total_bytes += markersProximity_D->gridMarkerIndexD.capacity() * sizeof(uint);
    total_bytes += markersProximity_D->cellStartD.capacity() * sizeof(uint);
    total_bytes += markersProximity_D->cellEndD.capacity() * sizeof(uint);
    total_bytes += markersProximity_D->mapOriginalToSorted.capacity() * sizeof(uint);

    // FSI body state data
    total_bytes += fsiBodyState_D->pos.capacity() * sizeof(Real3);
    total_bytes += fsiBodyState_D->lin_vel.capacity() * sizeof(Real3);
    total_bytes += fsiBodyState_D->lin_acc.capacity() * sizeof(Real3);
    total_bytes += fsiBodyState_D->rot.capacity() * sizeof(Real4);
    total_bytes += fsiBodyState_D->ang_vel.capacity() * sizeof(Real3);
    total_bytes += fsiBodyState_D->ang_acc.capacity() * sizeof(Real3);

    // FSI mesh state data (1D)
    total_bytes += fsiMesh1DState_D->pos.capacity() * sizeof(Real3);
    total_bytes += fsiMesh1DState_D->vel.capacity() * sizeof(Real3);
    total_bytes += fsiMesh1DState_D->acc.capacity() * sizeof(Real3);

    // FSI mesh state data (2D)
    total_bytes += fsiMesh2DState_D->pos.capacity() * sizeof(Real3);
    total_bytes += fsiMesh2DState_D->vel.capacity() * sizeof(Real3);
    total_bytes += fsiMesh2DState_D->acc.capacity() * sizeof(Real3);

    // FSI solid activity domains
    total_bytes += ad_body_D.capacity() * sizeof(ActiveDomain);
    total_bytes += ad_node1D_D.capacity() * sizeof(ActiveDomain);
    total_bytes += ad_node2D_D.capacity() * sizeof(ActiveDomain);

    // Fluid data
    total_bytes += derivVelRhoD.capacity() * sizeof(Real4);
    total_bytes += derivVelRhoOriginalD.capacity() * sizeof(Real4);
    total_bytes += derivTauXxYyZzD.capacity() * sizeof(Real3);
    total_bytes += derivTauXyXzYzD.capacity() * sizeof(Real3);
    total_bytes += vel_XSPH_D.capacity() * sizeof(Real3);
    total_bytes += vis_vel_SPH_D.capacity() * sizeof(Real3);
    total_bytes += bceAcc.capacity() * sizeof(Real3);
    if (paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH) {
        total_bytes += sr_tau_I_mu_i.capacity() * sizeof(Real4);
        total_bytes += sr_tau_I_mu_i_Original.capacity() * sizeof(Real4);
    }

    // Activity and neighbor data
    total_bytes += activityIdentifierOriginalD.capacity() * sizeof(int32_t);
    total_bytes += activityIdentifierSortedD.capacity() * sizeof(int32_t);
    total_bytes += extendedActivityIdentifierOriginalD.capacity() * sizeof(int32_t);
    total_bytes += prefixSumExtendedActivityIdD.capacity() * sizeof(uint);
    total_bytes += activeListD.capacity() * sizeof(uint);
    total_bytes += numNeighborsPerPart.capacity() * sizeof(uint);
    total_bytes += neighborList.capacity() * sizeof(uint);
    total_bytes += freeSurfaceIdD.capacity() * sizeof(uint);
    total_bytes += posDivergenceD.capacity() * sizeof(Real);
    total_bytes += courantViscousTimeStepD.capacity() * sizeof(Real);
    total_bytes += accelerationTimeStepD.capacity() * sizeof(Real);

    // BCE data
    total_bytes += rigid_BCEcoords_D.capacity() * sizeof(Real3);
    total_bytes += flex1D_BCEcoords_D.capacity() * sizeof(Real3);
    total_bytes += flex2D_BCEcoords_D.capacity() * sizeof(Real3);
    total_bytes += rigid_BCEsolids_D.capacity() * sizeof(uint);
    total_bytes += flex1D_BCEsolids_D.capacity() * sizeof(uint3);
    total_bytes += flex2D_BCEsolids_D.capacity() * sizeof(uint3);

    // FSI forces
    total_bytes += rigid_FSI_ForcesD.capacity() * sizeof(Real3);
    total_bytes += rigid_FSI_TorquesD.capacity() * sizeof(Real3);
    total_bytes += flex1D_FSIforces_D.capacity() * sizeof(Real3);
    total_bytes += flex2D_FSIforces_D.capacity() * sizeof(Real3);

    // FSI nodes
    total_bytes += flex1D_Nodes_D.capacity() * sizeof(int2);
    total_bytes += flex1D_Normals_D.capacity() * sizeof(Real3);
    total_bytes += flex2D_Nodes_D.capacity() * sizeof(int3);

    return total_bytes;
}

}  // namespace sph
}  // end namespace fsi
}  // end namespace chrono
