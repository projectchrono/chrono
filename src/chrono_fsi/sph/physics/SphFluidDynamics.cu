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
// Class for performing time integration in fluid system.
// =============================================================================

#include <thrust/execution_policy.h>
#include <thrust/scan.h>
#include <thrust/logical.h>

#include "chrono/utils/ChConstants.h"
#include "chrono_fsi/sph/physics/SphFluidDynamics.cuh"
#include "chrono_fsi/sph/physics/SphForceWCSPH.cuh"
#include "chrono_fsi/sph/physics/SphForceISPH.cuh"
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/utils/SphUtilsLogging.cuh"

using std::cout;
using std::endl;

namespace chrono {
namespace fsi {
namespace sph {

// Reduction operators.
// Defined locally rather than using thrust::minimum / thrust::plus /
// thrust::equal_to: those are deprecated in CCCL 3.1 (CUDA 13.x) in favor of
// cuda::minimum / cuda::std::plus / cuda::std::equal_to, which are libcu++ and
// therefore unavailable under rocThrust (the Thrust device system used on AMD).

struct real_min {
    __host__ __device__ Real operator()(const Real& a, const Real& b) const { return a < b ? a : b; }
};

void CopyParametersToDevice_SphFluidDynamics(std::shared_ptr<ChFsiParamsSPH> paramsH, std::shared_ptr<Counters> countersH) {
    gpuMemcpyToSymbolAsync(paramsD, paramsH.get(), sizeof(ChFsiParamsSPH));
    gpuCheckError();
    gpuMemcpyToSymbolAsync(countersD, countersH.get(), sizeof(Counters));
    gpuCheckError();
}

SphFluidDynamics::SphFluidDynamics(FsiDataManager& data_mgr, bool verbose, bool check_errors)
    : m_data_mgr(data_mgr), m_verbose(verbose), m_check_errors(check_errors), m_errflagD(nullptr) {
    collisionSystem = chrono_types::make_shared<SphCollisionSystem>(data_mgr);

    if (m_data_mgr.paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH)
        forceSystem = chrono_types::make_shared<SphForceISPH>(data_mgr, verbose, m_check_errors);
    else
        forceSystem = chrono_types::make_shared<SphForceWCSPH>(data_mgr, verbose, m_check_errors);

    gpuStreamCreate(&m_copy_stream);
    gpuMallocErrorFlag(m_errflagD);
}

SphFluidDynamics::~SphFluidDynamics() {
    gpuStreamDestroy(m_copy_stream);
    gpuFreeErrorFlag(m_errflagD);
}

// -----------------------------------------------------------------------------

void SphFluidDynamics::Initialize() {
    gpuMemcpyToSymbolAsync(paramsD, m_data_mgr.paramsH.get(), sizeof(ChFsiParamsSPH));
    gpuMemcpyToSymbolAsync(countersD, m_data_mgr.countersH.get(), sizeof(Counters));
    gpuMemcpyFromSymbol(m_data_mgr.paramsH.get(), paramsD, sizeof(ChFsiParamsSPH));

    forceSystem->Initialize();
    collisionSystem->Initialize();
}

// -----------------------------------------------------------------------------

void SphFluidDynamics::ProximitySearch() {
    collisionSystem->ArrangeData(m_data_mgr.sphMarkers_D, m_data_mgr.sortedSphMarkers2_D);
    collisionSystem->NeighborSearch(m_data_mgr.sortedSphMarkers2_D);
}

// -----------------------------------------------------------------------------

void SphFluidDynamics::CopySortedMarkers(const std::shared_ptr<SphMarkerDataD>& in, std::shared_ptr<SphMarkerDataD>& out) {
    thrust::copy(in->posRadD.begin(), in->posRadD.begin() + m_data_mgr.countersH->numExtendedParticles, out->posRadD.begin());
    thrust::copy(in->velMasD.begin(), in->velMasD.begin() + m_data_mgr.countersH->numExtendedParticles, out->velMasD.begin());
    thrust::copy(in->rhoPresMuD.begin(), in->rhoPresMuD.begin() + m_data_mgr.countersH->numExtendedParticles, out->rhoPresMuD.begin());
    if (m_data_mgr.paramsH->physics_problem == PhysicsProblem::CRM) {
        thrust::copy(in->tauXxYyZzD.begin(), in->tauXxYyZzD.end(), out->tauXxYyZzD.begin());
        thrust::copy(in->tauXyXzYzD.begin(), in->tauXyXzYzD.end(), out->tauXyXzYzD.begin());
        thrust::copy(in->pcEvSvD.begin(), in->pcEvSvD.end(), out->pcEvSvD.begin());
    }
}

double SphFluidDynamics::computeTimeStep() const {
    size_t valid_entries = m_data_mgr.countersH->numExtendedParticles;
    double min_courant_viscous_time_step =
        static_cast<double>(thrust::reduce(thrust::device, m_data_mgr.courantViscousTimeStepD.begin(), m_data_mgr.courantViscousTimeStepD.begin() + valid_entries,
                                           std::numeric_limits<Real>::max(), real_min()));
    double min_acceleration_time_step =
        static_cast<double>(thrust::reduce(thrust::device, m_data_mgr.accelerationTimeStepD.begin(), m_data_mgr.accelerationTimeStepD.begin() + valid_entries,
                                           std::numeric_limits<Real>::max(), real_min()));

    double adjusted_time_step = 0.3 * std::min(min_courant_viscous_time_step, min_acceleration_time_step);
    // Log the time step values for analysis
#ifdef FSI_COUNT_LOGGING_ENABLED
    QuantityLogger::GetInstance().AddValue("time_step", adjusted_time_step);
    QuantityLogger::GetInstance().AddValue("min_courant_viscous_time_step", min_courant_viscous_time_step);
    QuantityLogger::GetInstance().AddValue("min_acceleration_time_step", min_acceleration_time_step);
#endif
    return adjusted_time_step;
}

//// TODO - revisit application of particle shifting (explicit schemes)
////        currently, a new v_XSPH is calculated at every force evaluation and used in the subsequent position update
////        should this be done only once per step?
void SphFluidDynamics::DoStepDynamics(std::shared_ptr<SphMarkerDataD> y, Real t, Real h, IntegrationScheme scheme) {
    switch (scheme) {
        case IntegrationScheme::EULER: {
            Real dummy = 0;  // force calculation for WCSPH does not need the step size

            forceSystem->ForceSPH(y, t, dummy);  // f(t_n, y_n)
            EulerStep(y, h);                     // y <==  y_{n+1} = y_n + h * f(t_n, y_n)
            ApplyBoundaryConditions(y);

            break;
        }

        case IntegrationScheme::RK2: {
            Real dummy = 0;  // force calculation for WCSPH does not need the step size

            auto& y_tmp = m_data_mgr.sortedSphMarkers1_D;
            CopySortedMarkers(y, y_tmp);  // y_tmp <- y_n

            forceSystem->ForceSPH(y, t, dummy);  // f(t_n, y_n)
            EulerStep(y_tmp, h / 2);             // y_tmp <==  K1 = y_n + (h/2) * f(t_n, y_n)
            ApplyBoundaryConditions(y_tmp);

            forceSystem->ForceSPH(y_tmp, t + h / 2, dummy);  // f(t_n + h/2, K1)
            EulerStep(y, h);                                 // y <== y_{n+1} = y_n + h * f(t_n + h/2, K1)
            ApplyBoundaryConditions(y);

            break;
        }

        case IntegrationScheme::SYMPLECTIC: {
            Real dummy = 0;  // force calculation for WCSPH does not need the step size

            auto& y_tmp = m_data_mgr.sortedSphMarkers1_D;
            CopySortedMarkers(y, y_tmp);  // y_tmp <- y_n

            forceSystem->ForceSPH(y, t, dummy);  // f(t_n, y_n)
            EulerStep(y_tmp, h / 2);             // y_tmp <== y_{n+1/2} = y_n + (h/2) * f(t_n, y_n)
            ApplyBoundaryConditions(y_tmp);

            forceSystem->ForceSPH(y_tmp, t + h / 2, dummy);  // f_{n+1/2} = f(t_n + h/2, y_{n+1/2})
            MidpointStep(y, h);                              // y_{n+1} = y_n + h * f_{n+1/2}

            break;
        }

        case IntegrationScheme::IMPLICIT_SPH: {
            forceSystem->ForceSPH(y, t, h);
            ApplyBoundaryConditions(y);

            break;
        }
    }
}

// -----------------------------------------------------------------------------

// Check if specified point is inside the AABB {min,max}.
__device__ int32_t inAABB(const Real3& pos, const Real3& min, const Real3& max) {
    if ((pos.x >= min.x && pos.x <= max.x) &&  //
        (pos.y >= min.y && pos.y <= max.y) &&  //
        (pos.z >= min.z && pos.z <= max.z))
        return 1;
    return 0;
}

__device__ bool checkBoxesD(const Real3& pos, const ActiveDomain* boxes, uint begin, uint end, bool& has_box, int32_t& active, int32_t& ext_active) {
    for (uint i = begin; i < end; ++i) {
        const auto& box = boxes[i];
        if (box.inverted)
            continue;
        has_box = true;
        // Keep the same nearest periodic image as the neighbor search, including boxes crossing a seam.
        Real3 image = pos;
        if (paramsD.x_periodic || paramsD.y_periodic || paramsD.z_periodic) {
            Real3 center = (box.a_min + box.a_max) * Real(0.5);
            image.x += MinimumImageShift(center.x - pos.x, paramsD.x_periodic ? paramsD.boxDims.x : Real(0));
            image.y += MinimumImageShift(center.y - pos.y, paramsD.y_periodic ? paramsD.boxDims.y : Real(0));
            image.z += MinimumImageShift(center.z - pos.z, paramsD.z_periodic ? paramsD.boxDims.z : Real(0));
        }
        active |= inAABB(image, box.a_min, box.a_max);
        ext_active |= inAABB(image, box.e_min, box.e_max);
        if (active && ext_active)
            return true;
    }
    return false;
}

__device__ void checkActivityD(const Real3& pos,
                               uint world,
                               const ActiveDomain* __restrict__ ad_body_D,
                               const ActiveDomain* __restrict__ ad_node1D_D,
                               const ActiveDomain* __restrict__ ad_node2D_D,
                               int32_t& active,
                               int32_t& ext_active) {
    active = 0;
    ext_active = 0;
    bool has_box = false;
    const auto& layout = countersD.worlds;
    if (checkBoxesD(pos, ad_body_D, layout.FirstBody(world), layout.FirstBody(world + 1), has_box, active, ext_active))
        return;

    if (countersD.numFsiNodes1D || countersD.numFsiNodes2D) {
        const auto* ends = layout.ends;
        const auto begin = ends && world ? ends[world - 1] : SphWorldEnd{};
        const uint end1D = ends ? ends[world].nodes1D : countersD.numFsiNodes1D;
        const uint end2D = ends ? ends[world].nodes2D : countersD.numFsiNodes2D;
        if (checkBoxesD(pos, ad_node1D_D, begin.nodes1D, end1D, has_box, active, ext_active))
            return;
        checkBoxesD(pos, ad_node2D_D, begin.nodes2D, end2D, has_box, active, ext_active);
    }

    // A different world may have enabled active domains for the solver.
    if (layout.count > 1 && !has_box)
        active = ext_active = 1;
}

__global__ void UpdateActivityD(const Real4* posRadD,
                                Real3* velMasD,
                                const uint* rigid_body_ids,
                                bool has_ad,
                                const ActiveDomain* __restrict__ ad_body_D,
                                const ActiveDomain* __restrict__ ad_node1D_D,
                                const ActiveDomain* __restrict__ ad_node2D_D,
                                int32_t* activityIdentifierD,
                                int32_t* extendedActivityIdD,
                                const Real4* rhoPreMuD,
                                double time) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= countersD.numAllMarkers) {
        return;
    }

    // Particle position
    Real3 pos = mR3(posRadD[index]);

    // Set particle activity: a particle is active if it is within the active AABB of a body or mesh node
    // All particles are considered active during a settling phase
    activityIdentifierD[index] = 1;
    extendedActivityIdD[index] = 1;
    if (has_ad && time >= paramsD.free_flow_duration) {
        const uint world = countersD.worlds.WorldOf(index, rigid_body_ids);
        checkActivityD(pos, world, ad_body_D, ad_node1D_D, ad_node2D_D, activityIdentifierD[index], extendedActivityIdD[index]);
        // Rigid and flexible load transfers dereference every moving marker's sorted index.
        if (countersD.worlds.count > 1 && index >= countersD.startRigidMarkers)
            extendedActivityIdD[index] = 1;
        if (activityIdentifierD[index] == 0)
            velMasD[index] = mR3(0.0);
    }

    // Check if the particle is outside the zombie domain
    Real3 domainDims = paramsD.boxDims;
    Real3 domainOrigin = paramsD.worldOrigin;
    bool x_periodic = paramsD.x_periodic;
    bool y_periodic = paramsD.y_periodic;
    bool z_periodic = paramsD.z_periodic;

    if (IsFluidParticle(rhoPreMuD[index].w)) {
        bool outside_domain = false;

        // Check X boundaries - only inactivate if not periodic
        if (!x_periodic && (pos.x < domainOrigin.x || pos.x > domainOrigin.x + domainDims.x)) {
            outside_domain = true;
        }

        // Check Y boundaries - only inactivate if not periodic
        if (!y_periodic && (pos.y < domainOrigin.y || pos.y > domainOrigin.y + domainDims.y)) {
            outside_domain = true;
        }

        // Check Z boundaries - only inactivate if not periodic
        if (!z_periodic && (pos.z < domainOrigin.z || pos.z > domainOrigin.z + domainDims.z)) {
            outside_domain = true;
        }

        if (outside_domain) {
            activityIdentifierD[index] = -1;
            // Ordinary outflow leaves the search. Keep an escaped particle in the list
            // until calcHashD reports it, before any neighbor or force evaluation.
            extendedActivityIdD[index] = OutsideFluidGuard(pos) ? 1 : -1;
            velMasD[index] = mR3(0.0);
        }
    }

    return;
}

void SphFluidDynamics::UpdateActivity(std::shared_ptr<SphMarkerDataD> sphMarkersD, double time) {
    uint numBlocks, numThreads;
    computeGridSize((uint)m_data_mgr.countersH->numAllMarkers, 1024, numBlocks, numThreads);

    UpdateActivityD<<<numBlocks, numThreads>>>(                         //
        mR4CAST(sphMarkersD->posRadD), mR3CAST(sphMarkersD->velMasD),   //
        thrust::raw_pointer_cast(m_data_mgr.rigid_BCEsolids_D.data()),  //
        m_data_mgr.has_ad,
        thrust::raw_pointer_cast(m_data_mgr.ad_body_D.data()),                                                           //
        thrust::raw_pointer_cast(m_data_mgr.ad_node1D_D.data()),                                                         //
        thrust::raw_pointer_cast(m_data_mgr.ad_node2D_D.data()),                                                         //
        INT_32CAST(m_data_mgr.activityIdentifierOriginalD), INT_32CAST(m_data_mgr.extendedActivityIdentifierOriginalD),  //
        mR4CAST(sphMarkersD->rhoPresMuD), time);
}

// -----------------------------------------------------------------------------

// Resize data based on the active particles
// Custom functor for exclusive scan that treats -1 (zombie particles) the same as 0 (sleep particles)
struct ActivityScanOp {
    __host__ __device__ int operator()(const int& a, const int& b) const {
        // Either operand may be an unscanned flag in a parallel reduction.
        return (a > 0 ? a : 0) + (b > 0 ? b : 0);
    }
};

bool SphFluidDynamics::CheckActivityArrayResize() {
    auto& countersH = m_data_mgr.countersH;

    // Exclusive scan for extended activity identifier using custom functor to handle -1 values
    thrust::exclusive_scan(thrust::device,                                          // execution policy
                           m_data_mgr.extendedActivityIdentifierOriginalD.begin(),  // in start
                           m_data_mgr.extendedActivityIdentifierOriginalD.end(),    // in end
                           m_data_mgr.prefixSumExtendedActivityIdD.begin(),         // out start
                           0,                                                       // initial value
                           ActivityScanOp());

    // Copy the last element of prefixSumD to host and since we used exclusive scan, need to add the last flag
    uint lastPrefixVal = m_data_mgr.prefixSumExtendedActivityIdD[countersH->numAllMarkers - 1];
    int32_t lastFlagInt32;
    gpuMemcpy(&lastFlagInt32, thrust::raw_pointer_cast(&m_data_mgr.extendedActivityIdentifierOriginalD[countersH->numAllMarkers - 1]), sizeof(int32_t), gpuMemcpyDeviceToHost);
    uint lastFlag = (lastFlagInt32 > 0) ? 1 : 0;  // Only count positive values

    countersH->numExtendedParticles = lastPrefixVal + lastFlag;

    // A growing domain can reactivate the entire bed after a previously compacted step.
    return countersH->numExtendedParticles < countersH->numAllMarkers || countersH->numExtendedParticles != m_data_mgr.sortedSphMarkers2_D->size();
}

// -----------------------------------------------------------------------------

__device__ void PositionEulerStep(Real dT, const Real3& vel, Real4& pos) {
    Real3 p = mR3(pos);
    p += dT * vel;
    pos = mR4(p, pos.w);
}

__device__ void PositionMidpointStep(Real dT, const Real3& vel, const Real3& acc, Real4& pos) {
    Real3 p = mR3(pos);
    p += dT * vel + 0.5 * dT * dT * acc;
    pos = mR4(p, pos.w);
}

__device__ void VelocityEulerStep(Real dT, const Real3& acc, Real3& vel) {
    vel += dT * acc;
}

__device__ void DensityEulerStep(Real dT, const Real& deriv, EosType eos, Real4& rho_p) {
    rho_p.x += dT * deriv;
    rho_p.y = Eos(rho_p.x, eos);
}

__device__ void TauEulerStep(Real dT,
                             const Real3& deriv_tau_diag,
                             const Real3& deriv_tau_offdiag,
                             const Real& deriv_rho,
                             bool close_to_surface,
                             Real3& tau_diag,
                             Real3& tau_offdiag,
                             Real4& rho_p,
                             Real3& pcEvSv,
                             volatile bool* error_flag) {
    if (paramsD.rheology_model_crm == RheologyCRM::MU_OF_I) {
        Real3 new_tau_diag = tau_diag + dT * deriv_tau_diag;
        Real3 new_tau_offdiag = tau_offdiag + dT * deriv_tau_offdiag;

        // Check for plastic flow
        Real p_n = -CH_1_3 * (tau_diag.x + tau_diag.y + tau_diag.z);
        Real p_tr = -CH_1_3 * (new_tau_diag.x + new_tau_diag.y + new_tau_diag.z);
        // Tau now becomes the deviatoric component
        // reusing the same register so names get confusing
        tau_diag += mR3(p_n);
        new_tau_diag += mR3(p_tr);

        Real tau_n = square(tau_diag.x) + square(tau_diag.y) + square(tau_diag.z) +                             //
                     2 * (square(tau_offdiag.x) + square(tau_offdiag.y) + square(tau_offdiag.z));               //
        Real tau_tr = square(new_tau_diag.x) + square(new_tau_diag.y) + square(new_tau_diag.z) +                //
                      2 * (square(new_tau_offdiag.x) + square(new_tau_offdiag.y) + square(new_tau_offdiag.z));  //
        tau_n = sqrt(0.5 * tau_n);
        tau_tr = sqrt(0.5 * tau_tr);
        Real Chi = abs(tau_tr - tau_n) * paramsD.INV_G_shear / dT;

        // Should use the positive magnitude according to "A constitutive law for dense granular flows" Nature 2006
        Real mu_s = paramsD.mu_fric_s;
        Real mu_2 = paramsD.mu_fric_2;
        // Real s_0 = mu_s * p_tr;
        // Real s_2 = mu_2 * p_tr;
        // Real xi = 1.1;
        Real dia = paramsD.ave_diam;
        Real I0 = paramsD.mu_I0;  // xi*dia*sqrt(rhoPresMu.x);//

        // Zero-tension cutoff (Mohr-Coulomb tension cut-off convention): cohesion
        // contributes shear strength through tau_max = mu * p + c below, but grants
        // no tension capacity. The previous cutoff at p_tr < -c/mu_s let particles
        // sustain negative pressure, which (a) drives the SPH tensile instability
        // (particle clumping that destabilizes geostatic stress states and collapses
        // bearing responses whenever c > 0), and (b) made the inertial number I NaN
        // for p_tr < 0 (sqrt of a negative), silently disabling the yield check for
        // tensile particles. For c = 0 this update is identical to the previous one.
        if (p_tr < Real(0))
            p_tr = Real(0);

        Real I = Chi * dia * sqrt(paramsD.rho0 / (p_tr + 1.0e-9));

        Real coh = paramsD.Coh_coeff;
        // Real Chi_cri = 0.1;
        // if (Chi < Chi_cri){
        //     coh = paramsD.Coh_coeff * (1.0 - sin(-1.57 + 3.14 * (Chi / Chi_cri))) / 2.0;
        //     // coh = paramsD.Coh_coeff * (1.0 - I / I_cri);
        // } else {
        //     coh = 0.0;
        // }

        Real mu = mu_s + (mu_2 - mu_s) * (I + 1.0e-9) / (I0 + I + 1.0e-9);
        // Real G0 = paramsD.G_shear;
        // Real alpha = xi*G0*I0*(dT)*sqrt(p_tr);
        // Real B0 = s_2 + tau_tr + alpha;
        // Real H0 = s_2*tau_tr + s_0*alpha;
        // Real tau_n1 = (B0+sqrt(B0*B0-4*H0))/(2*H0+1e-9);
        // if(tau_tr>s_0){
        //     Real coeff = tau_n1/(tau_tr+1e-9);
        //     updatedTauXxYyZz = updatedTauXxYyZz*coeff;
        //     updatedTauXyXzYz = updatedTauXyXzYz*coeff;
        // }
        Real tau_max = p_tr * mu + coh;  // p_tr*paramsD.Q_FA;
        // should use tau_max instead of s_0 according to
        // "A constitutive law for dense granular flows" Nature 2006
        if (tau_tr > tau_max) {
            Real coeff = tau_max / (tau_tr + 1e-9);
            new_tau_diag *= coeff;
            new_tau_offdiag *= coeff;
        }

        // Set stress to zero if the particle is close to free surface
        if (close_to_surface == 1) {
            new_tau_diag = mR3(0.0);
            new_tau_offdiag = mR3(0.0);
            p_tr = 0.0;
        }
        // Going back to sigma from the deviatoric component
        tau_diag = new_tau_diag - mR3(p_tr);
        tau_offdiag = new_tau_offdiag;

        rho_p.y = p_tr;
        // rho_p.x = rho_p.x + deriv_rho * dT;
        rho_p.x = paramsD.rho0;
    } else {
        // Implementation reference
        // https://docs.itascacg.com/flac3d700/common/models/camclay/doc/modelcamclay.html#equation-modelmcceqvn
        // N is state at next time step
        // n is state at current time step
        // N_tr is trial
        Real mcc_M = paramsD.mcc_M;
        Real mcc_lambda = paramsD.mcc_lambda;
        Real mcc_kappa = paramsD.mcc_kappa;
        Real p_c = pcEvSv.x;
        // Use the previous time steps specific volume
        Real specific_volume_n = pcEvSv.z;

        // Compute local bulk/shear moduli per MCC (Itasca Eq. (15), (46))
        // Use previous-state mean pressure with floors, clamp and under-relax for stability
        // Recomputing for now instead of storing for each particle to avoid memory usage (compute once in crmRHS)
        Real p_n = -CH_1_3 * (tau_diag.x + tau_diag.y + tau_diag.z);
        // Candidate bulk modulus from MCC
        Real K_cand = specific_volume_n * (p_n) / paramsD.mcc_kappa;
        // Clamp K
        Real K_n = fmin(fmax(K_cand, Real(0.1) * paramsD.K_bulk), Real(1.0) * paramsD.K_bulk);
        // Shear
        Real G_cand = (3.0 * K_n * (1.0 - 2.0 * paramsD.Nu_poisson)) / (2.0 * (1.0 + paramsD.Nu_poisson));
        Real G_n = fmin(fmax(G_cand, Real(0.1) * paramsD.G_shear), Real(1.0) * paramsD.G_shear);
        // Trial stress using convention N = n + 1
        Real3 sig_diag_N_tr = tau_diag + dT * deriv_tau_diag;
        Real3 sig_offdiag_N_tr = tau_offdiag + dT * deriv_tau_offdiag;
        Real p_N_tr = -CH_1_3 * (sig_diag_N_tr.x + sig_diag_N_tr.y + sig_diag_N_tr.z);
        // Deviatoric component of the trial stress
        Real3 dev_diag_N_tr = sig_diag_N_tr + mR3(p_N_tr);
        Real3 dev_offdiag_N_tr = sig_offdiag_N_tr;

        // Computing trial von misses stress (q_N_tr)
        Real inner_product = square(dev_diag_N_tr.x) + square(dev_diag_N_tr.y) + square(dev_diag_N_tr.z) +
                             2 * (square(dev_offdiag_N_tr.x) + square(dev_offdiag_N_tr.y) + square(dev_offdiag_N_tr.z));
        Real J_2 = inner_product * 0.5;
        Real q_N_tr = sqrt(3.0 * J_2);

        // Computing yield function (f_N)
        Real f_N = square(q_N_tr) + square(mcc_M) * p_N_tr * (p_N_tr - p_c);
        Real3 s_diag_N = sig_diag_N_tr;
        Real3 s_offdiag_N = sig_offdiag_N_tr;
        Real p_N = p_N_tr;
        Real delta_lambda_N = 0.0;
        Real c_v = 0.0;
        // Scale-aware tolerances
        Real f_scale = square(q_N_tr) + square(mcc_M) * square(p_N_tr);
        Real f_tol = fmax(Real(1e-12), Real(1e-6) * f_scale);
        Real q_eps = fmax(Real(1e-9), Real(1e-6) * (fabs(p_N_tr) + q_N_tr));

        // No tension
        if (p_N_tr < 0) {
            tau_diag = mR3(0.0);
            tau_offdiag = mR3(0.0);
            rho_p.y = 0.0;
        } else if (p_N_tr > 0 && f_N <= f_tol) {
            // Nearly on the yield surface: treat as elastic
            tau_diag = sig_diag_N_tr;
            tau_offdiag = sig_offdiag_N_tr;
            rho_p.y = p_N_tr;
        } else if (p_N_tr > 0 && f_N > 0) {  // If we have yielded, find the new deviatoric stress
            c_v = square(mcc_M) * (2 * p_N_tr - p_c);
            Real c_q = 2 * q_N_tr;
            // Quadratic coefficients for plastic strain increment (delta lambda)
            Real a = square(mcc_M * K_n * c_v) + square(3 * G_n * c_q);
            Real b = -K_n * square(c_v) - 3 * G_n * square(c_q);
            Real c = f_N;
            // q -> 0 guard: pure volumetric correction
            if (q_N_tr < q_eps) {
                c_q = 0.0;
                a = square(mcc_M * K_n * c_v);
                b = -K_n * square(c_v);
            }
            // Solve quadratic robustly, in double precision: in single precision b^2
            // overflows to inf once |b| > 1.84e19, which is reached for q_N_tr ~ 390 kPa
            // at clamped moduli (b ~ -3*G*(2q)^2). The inf then propagates through
            // delta_lambda to the hardening update and permanently poisons p_c.
            if (a <= 0) {
                delta_lambda_N = 0.0;
            } else {
                double ad = (double)a;
                double bd = (double)b;
                double cd = (double)c;
                double disc = fmax(bd * bd - 4.0 * ad * cd, 0.0);
                double sqrt_disc = sqrt(disc);
                double inv_2a = 0.5 / ad;
                double r1 = (-bd + sqrt_disc) * inv_2a;
                double r2 = (-bd - sqrt_disc) * inv_2a;
                // pick the smallest positive root (or 0 if none)
                double dl = 0.0;
                if (r1 > 0 && r2 > 0)
                    dl = (r1 < r2) ? r1 : r2;
                else if (r1 > 0)
                    dl = r1;
                else if (r2 > 0)
                    dl = r2;
                delta_lambda_N = (Real)dl;
            }

            // Get the mapped stress
            p_N = p_N_tr - K_n * delta_lambda_N * c_v;
            Real q_N = (q_N_tr - 3 * G_n * delta_lambda_N * c_q);
            s_diag_N = q_N * dev_diag_N_tr / (q_N_tr + q_eps);
            s_offdiag_N = q_N * dev_offdiag_N_tr / (q_N_tr + q_eps);

            // No tension allowed, else get the new stress from the mapped deviatoric stress and pressure
            if (p_N < 0) {
                tau_diag = mR3(0.0);
                tau_offdiag = mR3(0.0);
                rho_p.y = 0.0;
            } else {
                tau_diag = s_diag_N - mR3(p_N);
                tau_offdiag = s_offdiag_N;
                rho_p.y = p_N;
            }
            // Update the consolidation pressure (only if we are not close to the free surface).
            // Guard against a non-finite plastic strain increment: without this, one bad
            // delta_lambda makes p_c infinite forever (the fmax floor does not catch inf)
            // and the particle never yields again.
            Real plastic_volumentric_strain = delta_lambda_N * c_v;
            if (!close_to_surface && isfinite(plastic_volumentric_strain)) {
                pcEvSv.x *= (1 + plastic_volumentric_strain * (specific_volume_n / (mcc_lambda - mcc_kappa)));
                // pcEvSv.x *= exp(plastic_volumentric_strain * (specific_volume_n / (mcc_lambda - mcc_kappa)));
                pcEvSv.x = fmax(Real(100.0), pcEvSv.x);
            }
        }

        // If we are close to free surface, set stress tensor to zero tensor
        // TODO: Should the consolidation pressure also be zero? This makes the material have zero yield
        if (close_to_surface == 1) {
            tau_diag = mR3(0.0);
            tau_offdiag = mR3(0.0);
            rho_p.y = 0.0;
        }
        // Update density
        rho_p.x = rho_p.x + deriv_rho * dT;
        // Update specific volume based on the volumetric strain rate
        // TODO: How are we guaranteed that the volumetric strain rate and the density are synchronized?
        // One aspect is that they are both numerically integrated from the divergence of the velocity field
        pcEvSv.z *= (1 - pcEvSv.y * dT);
        // Set min to prevent collapse of the specific volume
        pcEvSv.z = fmax(Real(1.0), pcEvSv.z);
    }

    // Flag a rheology failure (non-finite updated stress state) so the host can abort.
    // This complements the host-side position/density NaN scans, which do not cover stress.
    // Nothing is evaluated when error checking is disabled (error_flag is then null).
    // Check only state the active rheology model integrates: mu(I) neither reads nor
    // updates the consolidation state (pcEvSv), which can legitimately be non-finite
    // straight out of default initialization (AddSphParticle derives the specific volume
    // with log(pc / p1), which is not finite for the default zero initial pressure).
    if (error_flag) {
        bool rheology_failed = !IsFinite(tau_diag) || !IsFinite(tau_offdiag) || !IsFinite(rho_p);
        if (paramsD.rheology_model_crm == RheologyCRM::MCC)
            rheology_failed = rheology_failed || !IsFinite(pcEvSv);
        if (rheology_failed)
            *error_flag = true;
    }
}

// Kernel to update the fluid properties of a particle, using an explicit Euler step.
// First, update the particle position and velocity. Next,
// - For a CFD problem, advance the density and calculate pressure from the Equation of State;
// - For a CRM problem, update the stress tensor and the pressure (density is kept constant).
//
// Important note: the derivVelRhoD calculated by ChForceExplicitSPH is the negative of actual time
// derivative. That is important to keep the derivVelRhoD to be the force/mass for fsi forces.
// - calculate the force, that is f=m dv/dt
// - derivVelRhoD[index] *= paramsD.markerMass;
__global__ void EulerStep_D(Real4* posRadD,
                            Real3* velMasD,
                            Real4* rhoPresMuD,
                            Real3* tauXxYyZzD,
                            Real3* tauXyXzYzD,
                            Real3* pcEvSvD,
                            const Real3* vel_XSPH_D,
                            const Real4* derivVelRhoD,
                            const Real3* derivTauXxYyZzD,
                            const Real3* derivTauXyXzYzD,
                            const uint* freeSurfaceIdD,
                            const int32_t* activityIdentifierSortedD,
                            const uint numActive,
                            Real dT,
                            volatile bool* error_flag) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive)
        return;

    // Only update active SPH particles, not extended active particles
    if (IsBceMarker(rhoPresMuD[index].w) || activityIdentifierSortedD[index] <= 0)
        return;

    // Euler step for position
    PositionEulerStep(dT, velMasD[index] + vel_XSPH_D[index], posRadD[index]);

    // Euler step for velocity
    VelocityEulerStep(dT, mR3(derivVelRhoD[index]), velMasD[index]);

    if (paramsD.physics_problem == PhysicsProblem::CRM) {
        // Euler step for tau and pressure update
        TauEulerStep(dT, derivTauXxYyZzD[index], derivTauXyXzYzD[index], derivVelRhoD[index].w, freeSurfaceIdD[index], tauXxYyZzD[index], tauXyXzYzD[index], rhoPresMuD[index],
                     pcEvSvD[index], error_flag);
    } else {
        // Euler step for density and pressure update from EOS
        DensityEulerStep(dT, derivVelRhoD[index].w, paramsD.eos_type, rhoPresMuD[index]);
    }
}

// Kernel to update the fluid properties of a particle, using an mid-point step.
// Note: the derivatives (provided in input vectors) are assumed to have been calculated at the mid-point!
// The mid-point updates for position and velocity are:
//    v_{n+1} = v_n + h * F_{n+1/2}
//    r_{n+1} = r_n + h * (v_{n+1} + v_n) / 2
// These are implemented in reverse order (because the velocity update would overwrite v_n) as:
//    r_{n+1} = r_n + h * v_n + 0.5 * h^2 * F_{n+1/2}
//    v_{n+1} = v_n + h * F_{n+1/2}
// After the position and velocity updates, the mid-point update for density (CFD) or stress (CRM) are equivalent to the
// velocity update above (i.e., an Euler step).
__global__ void MidpointStep_D(Real4* posRadD,
                               Real3* velMasD,
                               Real4* rhoPresMuD,
                               Real3* tauXxYyZzD,
                               Real3* tauXyXzYzD,
                               Real3* pcEvSvD,
                               const Real3* vel_XSPH_D,
                               const Real4* derivVelRhoD,
                               const Real3* derivTauXxYyZzD,
                               const Real3* derivTauXyXzYzD,
                               const uint* freeSurfaceIdD,
                               const int32_t* activityIdentifierSortedD,
                               const uint numActive,
                               Real dT,
                               volatile bool* error_flag) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive)
        return;

    // Only update active SPH particles, not extended active particles
    if (IsBceMarker(rhoPresMuD[index].w) || activityIdentifierSortedD[index] <= 0)
        return;

    // Advance position
    //// TODO: what about XSPH?
    PositionMidpointStep(dT, velMasD[index] + vel_XSPH_D[index], mR3(derivVelRhoD[index]), posRadD[index]);

    // Advance velocity
    VelocityEulerStep(dT, mR3(derivVelRhoD[index]), velMasD[index]);

    if (paramsD.physics_problem == PhysicsProblem::CRM) {
        // Euler step for tau and pressure update
        TauEulerStep(dT, derivTauXxYyZzD[index], derivTauXyXzYzD[index], derivVelRhoD[index].w, freeSurfaceIdD[index], tauXxYyZzD[index], tauXyXzYzD[index], rhoPresMuD[index],
                     pcEvSvD[index], error_flag);
    } else {
        // Euler step for density and pressure update from EOS
        DensityEulerStep(dT, derivVelRhoD[index].w, paramsD.eos_type, rhoPresMuD[index]);
    }
}

template <typename T>
struct check_infinite {
    __host__ __device__ bool operator()(const T& v) const { return !IsFinite(v); }
};

void SphFluidDynamics::EulerStep(std::shared_ptr<SphMarkerDataD> sortedMarkers, Real dT) {
    uint numActive = (uint)m_data_mgr.countersH->numExtendedParticles;
    uint numBlocks, numThreads;
    computeGridSize(numActive, 256, numBlocks, numThreads);

    bool* error_flagD = nullptr;
    if (m_check_errors) {
        gpuResetErrorFlag(m_errflagD);
        error_flagD = m_errflagD;
    }

    EulerStep_D<<<numBlocks, numThreads>>>(mR4CAST(sortedMarkers->posRadD), mR3CAST(sortedMarkers->velMasD), mR4CAST(sortedMarkers->rhoPresMuD), mR3CAST(sortedMarkers->tauXxYyZzD),
                                           mR3CAST(sortedMarkers->tauXyXzYzD), mR3CAST(sortedMarkers->pcEvSvD), mR3CAST(m_data_mgr.vel_XSPH_D), mR4CAST(m_data_mgr.derivVelRhoD),
                                           mR3CAST(m_data_mgr.derivTauXxYyZzD), mR3CAST(m_data_mgr.derivTauXyXzYzD), U1CAST(m_data_mgr.freeSurfaceIdD),
                                           INT_32CAST(m_data_mgr.activityIdentifierSortedD), numActive, dT, error_flagD);

    if (m_check_errors) {
        gpuCheckError();
        if (thrust::any_of(sortedMarkers->posRadD.begin(), sortedMarkers->posRadD.begin() + numActive, check_infinite<Real4>()))
            gpuThrowError("A particle position is NaN");
        if (thrust::any_of(sortedMarkers->rhoPresMuD.begin(), sortedMarkers->rhoPresMuD.begin() + numActive, check_infinite<Real4>()))
            gpuThrowError("A particle density is NaN");
        // Even if one particle has this problem, we can't proceed
        gpuCheckErrorFlag(error_flagD, "TauEulerStep (rheology model failure)");
    }
}

void SphFluidDynamics::MidpointStep(std::shared_ptr<SphMarkerDataD> sortedMarkers, Real dT) {
    uint numActive = (uint)m_data_mgr.countersH->numExtendedParticles;
    uint numBlocks, numThreads;
    computeGridSize(numActive, 256, numBlocks, numThreads);

    bool* error_flagD = nullptr;
    if (m_check_errors) {
        gpuResetErrorFlag(m_errflagD);
        error_flagD = m_errflagD;
    }
    MidpointStep_D<<<numBlocks, numThreads>>>(
        mR4CAST(sortedMarkers->posRadD), mR3CAST(sortedMarkers->velMasD), mR4CAST(sortedMarkers->rhoPresMuD), mR3CAST(sortedMarkers->tauXxYyZzD),
        mR3CAST(sortedMarkers->tauXyXzYzD), mR3CAST(sortedMarkers->pcEvSvD), mR3CAST(m_data_mgr.vel_XSPH_D), mR4CAST(m_data_mgr.derivVelRhoD), mR3CAST(m_data_mgr.derivTauXxYyZzD),
        mR3CAST(m_data_mgr.derivTauXyXzYzD), U1CAST(m_data_mgr.freeSurfaceIdD), INT_32CAST(m_data_mgr.activityIdentifierSortedD), numActive, dT, error_flagD);

    if (m_check_errors) {
        gpuCheckError();
        if (thrust::any_of(sortedMarkers->posRadD.begin(), sortedMarkers->posRadD.begin() + numActive, check_infinite<Real4>()))
            gpuThrowError("A particle position is NaN");
        if (thrust::any_of(sortedMarkers->rhoPresMuD.begin(), sortedMarkers->rhoPresMuD.begin() + numActive, check_infinite<Real4>()))
            gpuThrowError("A particle density is NaN");
        // Even if one particle has this problem, we can't proceed
        gpuCheckErrorFlag(error_flagD, "TauEulerStep (rheology model failure)");
    }
}

// -----------------------------------------------------------------------------

// Kernel to copy sorted data back to original order (ISPH)
__global__ void CopySortedToOriginalISPH_D(MarkerGroupImpl group,
                                           const Real4* sortedPosRad,
                                           const Real3* sortedVelMas,
                                           const Real4* sortedRhoPresMu,
                                           const Real3* sortedTauXxYyZz,
                                           const Real3* sortedTauXyXXzYz,
                                           const Real4* derivVelRho,
                                           const Real4* sr_tau_I_mu_i,
                                           const uint numActive,
                                           Real4* posRadOriginal,
                                           Real3* velMasOriginal,
                                           Real4* rhoPresMuOriginal,
                                           Real3* tauXxYyZzOriginal,
                                           Real3* tauXyXzYzOriginal,
                                           Real4* derivVelRhoOriginal,
                                           Real4* sr_tau_I_mu_i_Original,
                                           uint* gridMarkerIndex) {
    uint id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= numActive)
        return;

    Real type = sortedRhoPresMu[id].w;
    if (!IsInMarkerGroup(group, type))
        return;

    uint index = gridMarkerIndex[id];
    posRadOriginal[index] = sortedPosRad[id];
    velMasOriginal[index] = sortedVelMas[id];
    rhoPresMuOriginal[index] = sortedRhoPresMu[id];
    derivVelRhoOriginal[index] = derivVelRho[id];
    tauXxYyZzOriginal[index] = sortedTauXxYyZz[id];
    tauXyXzYzOriginal[index] = sortedTauXyXXzYz[id];
    sr_tau_I_mu_i_Original[index] = sr_tau_I_mu_i[id];
}

// Kernel to copy sorted data back to original order (WCSPH)
__global__ void CopySortedToOriginalWCSPH_D(MarkerGroupImpl group,
                                            const Real4* sortedPosRad,
                                            const Real3* sortedVelMas,
                                            const Real4* sortedRhoPresMu,
                                            const Real3* sortedTauXxYyZz,
                                            const Real3* sortedTauXyXXzYz,
                                            const Real3* sortedPcEvSv,
                                            const Real4* derivVelRho,
                                            const uint numActive,
                                            Real4* posRadOriginal,
                                            Real3* velMasOriginal,
                                            Real4* rhoPresMuOriginal,
                                            Real3* tauXxYyZzOriginal,
                                            Real3* tauXyXzYzOriginal,
                                            Real3* pcEvSvOriginal,
                                            Real4* derivVelRhoOriginal,
                                            uint* gridMarkerIndex) {
    uint id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= numActive)
        return;

    Real type = sortedRhoPresMu[id].w;
    if (!IsInMarkerGroup(group, type))
        return;

    uint index = gridMarkerIndex[id];
    posRadOriginal[index] = sortedPosRad[id];
    velMasOriginal[index] = sortedVelMas[id];
    rhoPresMuOriginal[index] = sortedRhoPresMu[id];
    derivVelRhoOriginal[index] = derivVelRho[id];
    tauXxYyZzOriginal[index] = sortedTauXxYyZz[id];
    tauXyXzYzOriginal[index] = sortedTauXyXXzYz[id];
    pcEvSvOriginal[index] = sortedPcEvSv[id];
}

void SphFluidDynamics::CopySortedToOriginal(MarkerGroupImpl group, std::shared_ptr<SphMarkerDataD> sortedSphMarkersD, std::shared_ptr<SphMarkerDataD> sphMarkersD) {
    uint numActive = (uint)m_data_mgr.countersH->numExtendedParticles;
    uint numBlocks, numThreads;
    computeGridSize(numActive, 1024, numBlocks, numThreads);
    if (m_data_mgr.paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH) {
        CopySortedToOriginalISPH_D<<<numBlocks, numThreads>>>(
            group, mR4CAST(sortedSphMarkersD->posRadD), mR3CAST(sortedSphMarkersD->velMasD), mR4CAST(sortedSphMarkersD->rhoPresMuD), mR3CAST(sortedSphMarkersD->tauXxYyZzD),
            mR3CAST(sortedSphMarkersD->tauXyXzYzD), mR4CAST(m_data_mgr.derivVelRhoD), mR4CAST(m_data_mgr.sr_tau_I_mu_i), numActive, mR4CAST(sphMarkersD->posRadD),
            mR3CAST(sphMarkersD->velMasD), mR4CAST(sphMarkersD->rhoPresMuD), mR3CAST(sphMarkersD->tauXxYyZzD), mR3CAST(sphMarkersD->tauXyXzYzD),
            mR4CAST(m_data_mgr.derivVelRhoOriginalD), mR4CAST(m_data_mgr.sr_tau_I_mu_i_Original), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD));
    } else {
        CopySortedToOriginalWCSPH_D<<<numBlocks, numThreads, 0, m_copy_stream>>>(
            group, mR4CAST(sortedSphMarkersD->posRadD), mR3CAST(sortedSphMarkersD->velMasD), mR4CAST(sortedSphMarkersD->rhoPresMuD), mR3CAST(sortedSphMarkersD->tauXxYyZzD),
            mR3CAST(sortedSphMarkersD->tauXyXzYzD), mR3CAST(sortedSphMarkersD->pcEvSvD), mR4CAST(m_data_mgr.derivVelRhoD), numActive, mR4CAST(sphMarkersD->posRadD),
            mR3CAST(sphMarkersD->velMasD), mR4CAST(sphMarkersD->rhoPresMuD), mR3CAST(sphMarkersD->tauXxYyZzD), mR3CAST(sphMarkersD->tauXyXzYzD), mR3CAST(sphMarkersD->pcEvSvD),
            mR4CAST(m_data_mgr.derivVelRhoOriginalD), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD));
    }
    if (m_check_errors) {
        gpuCheckError();
    }
}

// -----------------------------------------------------------------------------

// Kernel to apply inlet/outlet BC along x
__global__ void ApplyInletBoundaryX_D(Real4* posRadD, Real3* VelMassD, Real4* rhoPresMuD, const uint numActive) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive)
        return;

    Real4 rhoPresMu = rhoPresMuD[index];
    // no need to do anything if it is a BCE marker
    if (IsBceMarker(rhoPresMu.w))
        return;

    Real3 posRad = mR3(posRadD[index]);
    Real h = posRadD[index].w;

    if (posRad.x > paramsD.cMax.x) {
        posRad.x -= (paramsD.cMax.x - paramsD.cMin.x);
        posRadD[index] = mR4(posRad, h);
        rhoPresMu.y = rhoPresMu.y + paramsD.delta_pressure.x;
        rhoPresMuD[index] = rhoPresMu;
    }
    if (posRad.x < paramsD.cMin.x) {
        posRad.x += (paramsD.cMax.x - paramsD.cMin.x);
        posRadD[index] = mR4(posRad, h);
        VelMassD[index] = mR3(paramsD.V_in.x, 0, 0);
        rhoPresMu.y = rhoPresMu.y - paramsD.delta_pressure.x;
        rhoPresMuD[index] = rhoPresMu;
    }

    if (posRad.x > -paramsD.x_in)
        rhoPresMuD[index].y = 0;

    if (posRad.x < paramsD.x_in)
        VelMassD[index] = mR3(paramsD.V_in.x, 0, 0);
}

// Kernel to apply periodic BC along x
__global__ void ApplyPeriodicBoundaryX_D(Real4* posRadD, Real4* rhoPresMuD, const uint numActive) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive)
        return;

    Real4 rhoPresMu = rhoPresMuD[index];
    // no need to do anything if it is a BCE marker
    if (IsBceMarker(rhoPresMu.w))
        return;

    Real3 posRad = mR3(posRadD[index]);
    Real h = posRadD[index].w;

    if (posRad.x > paramsD.cMax.x) {
        posRad.x -= (paramsD.cMax.x - paramsD.cMin.x);
        posRadD[index] = mR4(posRad, h);
        rhoPresMuD[index].y += paramsD.delta_pressure.x;
        return;
    }
    if (posRad.x < paramsD.cMin.x) {
        posRad.x += (paramsD.cMax.x - paramsD.cMin.x);
        posRadD[index] = mR4(posRad, h);
        rhoPresMuD[index].y -= paramsD.delta_pressure.x;
        return;
    }
}

// Kernel to apply periodic BC along y
__global__ void ApplyPeriodicBoundaryY_D(Real4* posRadD, Real4* rhoPresMuD, const uint numActive) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive)
        return;

    Real4 rhoPresMu = rhoPresMuD[index];
    // no need to do anything if it is a BCE marker
    if (IsBceMarker(rhoPresMu.w))
        return;

    Real3 posRad = mR3(posRadD[index]);
    Real h = posRadD[index].w;

    if (posRad.y > paramsD.cMax.y) {
        posRad.y -= (paramsD.cMax.y - paramsD.cMin.y);
        posRadD[index] = mR4(posRad, h);
        rhoPresMu.y = rhoPresMu.y + paramsD.delta_pressure.y;
        rhoPresMuD[index] = rhoPresMu;
        return;
    }
    if (posRad.y < paramsD.cMin.y) {
        posRad.y += (paramsD.cMax.y - paramsD.cMin.y);
        posRadD[index] = mR4(posRad, h);
        rhoPresMu.y = rhoPresMu.y - paramsD.delta_pressure.y;
        rhoPresMuD[index] = rhoPresMu;
        return;
    }
}

// Kernel to apply periodic BC along z
__global__ void ApplyPeriodicBoundaryZ_D(Real4* posRadD, Real4* rhoPresMuD, const uint numActive) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= numActive)
        return;

    Real4 rhoPresMu = rhoPresMuD[index];
    // no need to do anything if it is a BCE marker
    if (IsBceMarker(rhoPresMu.w))
        return;

    Real3 posRad = mR3(posRadD[index]);
    Real h = posRadD[index].w;

    if (posRad.z > paramsD.cMax.z) {
        posRad.z -= (paramsD.cMax.z - paramsD.cMin.z);
        posRadD[index] = mR4(posRad, h);
        rhoPresMu.y = rhoPresMu.y + paramsD.delta_pressure.z;
        rhoPresMuD[index] = rhoPresMu;
        return;
    }
    if (posRad.z < paramsD.cMin.z) {
        posRad.z += (paramsD.cMax.z - paramsD.cMin.z);
        posRadD[index] = mR4(posRad, h);
        rhoPresMu.y = rhoPresMu.y - paramsD.delta_pressure.z;
        rhoPresMuD[index] = rhoPresMu;
        return;
    }
}

// Apply boundary conditions in x, y, and z directions
void SphFluidDynamics::ApplyBoundaryConditions(std::shared_ptr<SphMarkerDataD> sortedSphMarkersD) {
    uint numActive = (uint)m_data_mgr.countersH->numExtendedParticles;
    uint numBlocks, numThreads;
    computeGridSize(numActive, 1024, numBlocks, numThreads);

    switch (m_data_mgr.paramsH->bc_type.x) {
        case BCType::PERIODIC:
            ApplyPeriodicBoundaryX_D<<<numBlocks, numThreads>>>(mR4CAST(sortedSphMarkersD->posRadD), mR4CAST(sortedSphMarkersD->rhoPresMuD), numActive);
            if (m_check_errors) {
                gpuCheckError();
            }
            break;
        case BCType::INLET_OUTLET:
            //// TODO - check this and modify as appropriate
            // ApplyInletBoundaryX_D<<<numBlocks, numThreads>>>(mR4CAST(sphMarkersD->posRadD),
            //                                                  mR3CAST(sphMarkersD->velMasD),
            //                                                  mR4CAST(sphMarkersD->rhoPresMuD), numActive);
            // gpuCheckError();
            break;
    }

    switch (m_data_mgr.paramsH->bc_type.y) {
        case BCType::PERIODIC:
            ApplyPeriodicBoundaryY_D<<<numBlocks, numThreads>>>(mR4CAST(sortedSphMarkersD->posRadD), mR4CAST(sortedSphMarkersD->rhoPresMuD), numActive);
            if (m_check_errors) {
                gpuCheckError();
            }
            break;
    }

    switch (m_data_mgr.paramsH->bc_type.z) {
        case BCType::PERIODIC:
            ApplyPeriodicBoundaryZ_D<<<numBlocks, numThreads>>>(mR4CAST(sortedSphMarkersD->posRadD), mR4CAST(sortedSphMarkersD->rhoPresMuD), numActive);
            if (m_check_errors) {
                gpuCheckError();
            }
            break;
    }
}

// -----------------------------------------------------------------------------

// Device function to calculate the share of density influence on a given
// particle from all other particle in a given cell
__device__ void collideCellDensityReInit(Real& numerator,
                                         Real& denominator,
                                         int3 gridPos,
                                         uint index,
                                         Real3 posA,
                                         Real4* sortedPosRad,
                                         Real3* sortedVelMas,
                                         Real4* sortedRhoPreMu,
                                         uint* cellStart,
                                         uint* cellEnd) {
    uint gridHash = calcGridHash(gridPos);
    uint startIndex = cellStart[gridHash];
    if (startIndex != 0xffffffff) {  // cell is not empty
        // iterate over particles in this cell
        uint endIndex = cellEnd[gridHash];
        for (uint j = startIndex; j < endIndex; j++) {
            Real3 posB = mR3(sortedPosRad[j]);
            Real rhoB = sortedRhoPreMu[j].x;
            Real3 dist3 = Distance(posA, posB);
            Real d = length(dist3);
            if (d > paramsD.h_multiplier * paramsD.h)
                continue;
            Real w = W3h(paramsD.kernel_type, d, paramsD.ooh);
            numerator += paramsD.markerMass * w;
            denominator += paramsD.markerMass / rhoB * w;
        }
    }
}

// Kernel for updating the density.
// It calculates the density of the particle. It does include the normalization
// close to the boundaries and free surface.
__global__ void
ReCalcDensityD_F1(Real4* dummySortedRhoPreMu, Real4* sortedPosRad, Real3* sortedVelMas, Real4* sortedRhoPreMu, uint* gridMarkerIndex, uint* cellStart, uint* cellEnd) {
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= countersD.numAllMarkers)
        return;

    // read particle data from sorted arrays
    Real3 posA = mR3(sortedPosRad[index]);
    Real4 rhoPreMuA = sortedRhoPreMu[index];

    // get address in grid
    int3 gridPos = calcGridPos(posA);

    Real numerator = 0.0;
    Real denominator = 0.0;
    // examine neighboring cells
    for (int z = -1; z <= 1; z++) {
        for (int y = -1; y <= 1; y++) {
            for (int x = -1; x <= 1; x++) {
                int3 neighbourPos = gridPos + mI3(x, y, z);
                collideCellDensityReInit(numerator, denominator, neighbourPos, index, posA, sortedPosRad, sortedVelMas, sortedRhoPreMu, cellStart, cellEnd);
            }
        }
    }

    rhoPreMuA.x = numerator;  // denominator;
    //    rhoPreMuA.y = Eos(rhoPreMuA.x, rhoPreMuA.w);
    dummySortedRhoPreMu[index] = rhoPreMuA;
}

void SphFluidDynamics::DensityReinitialization() {
    uint numBlocks, numThreads;
    computeGridSize((uint)m_data_mgr.countersH->numAllMarkers, 256, numBlocks, numThreads);

    thrust::device_vector<Real4> dummySortedRhoPreMu(m_data_mgr.countersH->numAllMarkers);
    thrust::fill(dummySortedRhoPreMu.begin(), dummySortedRhoPreMu.end(), mR4(0.0));

    ReCalcDensityD_F1<<<numBlocks, numThreads>>>(mR4CAST(dummySortedRhoPreMu), mR4CAST(m_data_mgr.sortedSphMarkers1_D->posRadD), mR3CAST(m_data_mgr.sortedSphMarkers1_D->velMasD),
                                                 mR4CAST(m_data_mgr.sortedSphMarkers1_D->rhoPresMuD), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD),
                                                 U1CAST(m_data_mgr.markersProximity_D->cellStartD), U1CAST(m_data_mgr.markersProximity_D->cellEndD));
    if (m_check_errors) {
        gpuCheckError();
    }
    SphForce::CopySortedToOriginal_NonInvasive_R4(m_data_mgr.sphMarkers_D->rhoPresMuD, dummySortedRhoPreMu, m_data_mgr.markersProximity_D->gridMarkerIndexD);
    dummySortedRhoPreMu.clear();
}

}  // namespace sph
}  // namespace fsi
}  // end namespace chrono
