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
// Implementation of an FSI-aware SPH fluid solver.
//
// =============================================================================

//// #define DEBUG_LOG

#include <cmath>
#include <algorithm>
#include <sstream>
#include <string>

#include "chrono/core/ChTypes.h"

#include "chrono/utils/ChUtils.h"
#include "chrono/utils/ChUtilsCreators.h"
#include "chrono/utils/ChUtilsGenerators.h"
#include "chrono/utils/ChUtilsSamplers.h"

#include "chrono_fsi/sph/ChFsiFluidSystemSPH.h"

#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/physics/SphDataManager.cuh"
#include "chrono_fsi/sph/physics/SphFluidDynamics.cuh"
#include "chrono_fsi/sph/physics/SphBceManager.cuh"

#include "chrono_fsi/sph/utils/SphUtilsLogging.cuh"

#include "chrono_fsi/sph/math/SphCustomMath.cuh"

#include "chrono_fsi/sph/utils/SphUtilsTypeConvert.cuh"
#include "chrono_fsi/sph/utils/SphUtilsPrint.cuh"
#include "chrono_fsi/sph/utils/SphUtilsDevice.cuh"

using std::cout;
using std::cerr;
using std::endl;

namespace chrono {
namespace fsi {
namespace sph {

ChFsiFluidSystemSPH::ChFsiFluidSystemSPH()
    : ChFsiFluidSystem(),
      m_pattern1D(BcePatternMesh1D::FULL),
      m_pattern2D(BcePatternMesh2D::CENTERED),
      m_remove_center1D(false),
      m_remove_center2D(false),
      m_num_rigid_bodies(0),
      m_num_flex1D_meshes(0),
      m_num_flex2D_meshes(0),
      m_num_flex1D_nodes(0),
      m_num_flex2D_nodes(0),
      m_num_flex1D_elements(0),
      m_num_flex2D_elements(0),
      m_use_ad(false),
      m_use_default_ad(false),
      m_output_level(OutputLevel::STATE_PRESSURE),
      m_force_proximity_search(false),
      m_check_errors(true) {
    m_paramsH = chrono_types::make_shared<ChFsiParamsSPH>();
    InitParams();

    m_data_mgr = chrono_types::make_unique<FsiDataManager>(m_paramsH);
}

ChFsiFluidSystemSPH::~ChFsiFluidSystemSPH() {}

//------------------------------------------------------------------------------

void ChFsiFluidSystemSPH::InitParams() {
    //// RADU TODO
    //// Provide default values for *all* parameters!

    // Fluid properties
    m_paramsH->rho0 = Real(1000.0);
    m_paramsH->invrho0 = 1 / m_paramsH->rho0;
    m_paramsH->mu0 = Real(0.001);
    m_paramsH->bodyForce3 = mR3(0, 0, 0);
    m_paramsH->gravity = mR3(0, 0, 0);
    m_paramsH->L_Characteristic = Real(1.0);

    // SPH parameters
    m_paramsH->integration_scheme = IntegrationScheme::RK2;
    m_paramsH->eos_type = EosType::ISOTHERMAL;
    m_paramsH->viscosity_method = ViscosityMethod::ARTIFICIAL_UNILATERAL;
    m_paramsH->boundary_method = BoundaryMethod::ADAMI;
    m_paramsH->kernel_type = KernelType::CUBIC_SPLINE;
    m_paramsH->shifting_method = ShiftingMethod::XSPH;
    m_paramsH->bc_type = {BCType::NONE, BCType::NONE, BCType::NONE};

    m_paramsH->d0 = Real(0.01);
    m_paramsH->ood0 = 1 / m_paramsH->d0;
    m_paramsH->d0_multiplier = Real(1.2);
    m_paramsH->h = m_paramsH->d0_multiplier * m_paramsH->d0;
    m_paramsH->ooh = 1 / m_paramsH->h;
    m_paramsH->h_multiplier = 2;

    m_paramsH->volume0 = cube(m_paramsH->d0);
    m_paramsH->v_Max = Real(1.0);
    m_paramsH->shifting_xsph_eps = Real(0.5);
    m_paramsH->shifting_ppst_push = Real(3.0);
    m_paramsH->shifting_ppst_pull = Real(1.0);
    m_paramsH->shifting_beta_implicit = Real(1.0);
    m_paramsH->shifting_diffusion_A = Real(1.0);
    m_paramsH->shifting_diffusion_AFSM = Real(2.9);
    m_paramsH->shifting_diffusion_AFST = Real(2);
    m_paramsH->density_reinit_steps = 2147483647;
    m_paramsH->Conservative_Form = true;
    m_paramsH->gradient_type = 0;
    m_paramsH->laplacian_type = 0;
    m_paramsH->use_consistent_laplacian_discretization = false;
    m_paramsH->use_consistent_gradient_discretization = false;

    m_paramsH->density_delta = Real(0.1);
    m_paramsH->use_delta_sph = false;

    m_paramsH->epsMinMarkersDis = Real(0.01);

    m_paramsH->markerMass = m_paramsH->volume0 * m_paramsH->rho0;

    m_paramsH->num_bce_layers = 3;

    m_paramsH->dT = Real(-1);

    // Pressure equation
    m_paramsH->use_density_based_projection = false;
    m_paramsH->Alpha = m_paramsH->h;
    m_paramsH->PPE_relaxation = Real(1.0);
    m_paramsH->LinearSolver = SolverType::JACOBI;
    m_paramsH->LinearSolver_Abs_Tol = Real(0.0);
    m_paramsH->LinearSolver_Rel_Tol = Real(0.0);
    m_paramsH->LinearSolver_Max_Iter = 1000;
    m_paramsH->Verbose_monitoring = false;
    m_paramsH->Pressure_Constraint = false;
    m_paramsH->base_pressure = Real(0.0);
    m_paramsH->ClampPressure = false;

    // CRM SPH
    m_paramsH->free_surface_threshold = Real(2.4);
    m_paramsH->free_flow_duration = Real(0);
    m_paramsH->Max_Pressure = Real(1e20);

    //// RADU TODO
    //// material model

    SoilProperties mat_props;
    SetCrmSPH(mat_props);
    m_paramsH->physics_problem = PhysicsProblem::CRM;
    m_paramsH->artificial_viscosity = Real(0.02);  // Does this mess with one for CRM?

    m_paramsH->Cs = 10 * m_paramsH->v_Max;

    m_paramsH->use_default_limits = true;
    m_paramsH->use_init_pressure = false;

    m_paramsH->num_proximity_search_steps = 1;
    m_paramsH->use_variable_time_step = false;
}

//------------------------------------------------------------------------------

void ChFsiFluidSystemSPH::SetBoundaryType(BoundaryMethod boundary_method) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->boundary_method = boundary_method;
}

void ChFsiFluidSystemSPH::SetViscosityType(ViscosityMethod viscosity_method) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->viscosity_method = viscosity_method;
}

void ChFsiFluidSystemSPH::SetArtificialViscosityCoefficient(double coefficient) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->artificial_viscosity = coefficient;
}

void ChFsiFluidSystemSPH::SetKernelType(KernelType kernel_type) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->kernel_type = kernel_type;
    switch (m_paramsH->kernel_type) {
        case KernelType::QUADRATIC:
            m_paramsH->h_multiplier = 2;
            break;
        case KernelType::CUBIC_SPLINE:
            m_paramsH->h_multiplier = 2;
            break;
        case KernelType::QUINTIC_SPLINE:
            m_paramsH->h_multiplier = 3;
            break;
        case KernelType::WENDLAND:
            m_paramsH->h_multiplier = 2;
            break;
    }
}

void ChFsiFluidSystemSPH::SetShiftingMethod(ShiftingMethod shifting_method) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->shifting_method = shifting_method;
}

void ChFsiFluidSystemSPH::SetSPHLinearSolver(SolverType lin_solver) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->LinearSolver = lin_solver;
}

void ChFsiFluidSystemSPH::SetIntegrationScheme(IntegrationScheme scheme) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->integration_scheme = scheme;
}

void ChFsiFluidSystemSPH::SetContainerDim(const ChVector3d& box_dim) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->boxDimX = box_dim.x();
    m_paramsH->boxDimY = box_dim.y();
    m_paramsH->boxDimZ = box_dim.z();
}

// Note: SetComputationalDomain may be called after Initialize: CRMTerrain::Synchronize
// updates the computational domain mid-simulation (moving patch). A post-initialization
// update is applied to the device parameters; it must be a pure translation of the domain
// (same extents, same boundary condition types), since BCE walls and grid-sized device
// arrays are fixed at Initialize.
void ChFsiFluidSystemSPH::SetComputationalDomain(const ChAABB& computational_AABB, BoundaryConditions bc_type) {
    if (m_is_initialized) {
        ChAssertAlways(bc_type.x == m_paramsH->bc_type.x && bc_type.y == m_paramsH->bc_type.y && bc_type.z == m_paramsH->bc_type.z);
        m_paramsH->use_default_limits = false;
        ApplyComputationalDomain(computational_AABB);
        return;
    }
    m_paramsH->cMin = ToReal3(computational_AABB.min);
    m_paramsH->cMax = ToReal3(computational_AABB.max);
    m_paramsH->use_default_limits = false;
    m_paramsH->bc_type = bc_type;
}

void ChFsiFluidSystemSPH::SetComputationalDomain(const ChAABB& computational_AABB) {
    if (m_is_initialized) {
        m_paramsH->use_default_limits = false;
        ApplyComputationalDomain(computational_AABB);
        return;
    }
    m_paramsH->cMin = ToReal3(computational_AABB.min);
    m_paramsH->cMax = ToReal3(computational_AABB.max);
    m_paramsH->use_default_limits = false;
}

void ChFsiFluidSystemSPH::SetActiveDomainBody(size_t i, const ChAABB& aabb) {
    ChAssertAlways(!m_is_initialized);
    ChAssertAlways(i < m_ad_body.size());
    m_ad_body[i] = aabb;
}

void ChFsiFluidSystemSPH::SetActiveDomainMesh1D(size_t i, const ChAABB& aabb) {
    ChAssertAlways(!m_is_initialized);
    ChAssertAlways(i < m_ad_mesh1D.size());
    m_ad_mesh1D[i] = aabb;
}

void ChFsiFluidSystemSPH::SetActiveDomainMesh2D(size_t i, const ChAABB& aabb) {
    ChAssertAlways(!m_is_initialized);
    ChAssertAlways(i < m_ad_mesh2D.size());
    m_ad_mesh2D[i] = aabb;
}

void ChFsiFluidSystemSPH::SetActiveDomain(const ChVector3d& box_dim) {
    ChAssertAlways(!m_is_initialized);
    m_use_default_ad = true;
    m_ad_default.min = -0.5 * box_dim;
    m_ad_default.max = +0.5 * box_dim;
}

void ChFsiFluidSystemSPH::SetFreeFlowDuration(double duration) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->free_flow_duration = duration;
}

void ChFsiFluidSystemSPH::SetNumBCELayers(int num_layers) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->num_bce_layers = num_layers;
}

void ChFsiFluidSystemSPH::SetInitPressure(const double height) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->pressure_height = height;
    m_paramsH->use_init_pressure = true;
}

void ChFsiFluidSystemSPH::SetGravitationalAcceleration(const ChVector3d& gravity) {
    m_paramsH->gravity.x = gravity.x();
    m_paramsH->gravity.y = gravity.y();
    m_paramsH->gravity.z = gravity.z();

    // On an initialized system, upload the new value to the device
    if (m_is_initialized)
        CopyParametersToDevice(m_paramsH, m_data_mgr->countersH);
}

void ChFsiFluidSystemSPH::SetBodyForce(const ChVector3d& force) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->bodyForce3.x = force.x();
    m_paramsH->bodyForce3.y = force.y();
    m_paramsH->bodyForce3.z = force.z();
}

void ChFsiFluidSystemSPH::SetInitialSpacing(double spacing) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->d0 = (Real)spacing;
    m_paramsH->ood0 = 1 / m_paramsH->d0;
    m_paramsH->volume0 = cube(m_paramsH->d0);
    m_paramsH->markerMass = m_paramsH->volume0 * m_paramsH->rho0;

    m_paramsH->h = m_paramsH->d0_multiplier * m_paramsH->d0;
    m_paramsH->ooh = 1 / m_paramsH->h;
}

void ChFsiFluidSystemSPH::SetKernelMultiplier(double multiplier) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->d0_multiplier = Real(multiplier);

    m_paramsH->h = m_paramsH->d0_multiplier * m_paramsH->d0;
    m_paramsH->ooh = 1 / m_paramsH->h;
}

void ChFsiFluidSystemSPH::SetDensity(double rho0) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->rho0 = rho0;
    m_paramsH->invrho0 = 1 / m_paramsH->rho0;
    m_paramsH->markerMass = m_paramsH->volume0 * m_paramsH->rho0;
}

void ChFsiFluidSystemSPH::SetBasePressure(double base_pressure) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->base_pressure = base_pressure;
}

void ChFsiFluidSystemSPH::SetShiftingPPSTParameters(double push, double pull) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->shifting_ppst_push = push;
    m_paramsH->shifting_ppst_pull = pull;
}

void ChFsiFluidSystemSPH::SetShiftingXSPHParameters(double eps) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->shifting_xsph_eps = eps;
}

void ChFsiFluidSystemSPH::SetShiftingDiffusionParameters(double A, double AFSM, double AFST) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->shifting_diffusion_A = A;
    m_paramsH->shifting_diffusion_AFSM = AFSM;
    m_paramsH->shifting_diffusion_AFST = AFST;
}

void ChFsiFluidSystemSPH::SetConsistentDerivativeDiscretization(bool consistent_gradient, bool consistent_Laplacian) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->use_consistent_gradient_discretization = consistent_gradient;
    m_paramsH->use_consistent_laplacian_discretization = consistent_Laplacian;
}

void ChFsiFluidSystemSPH::SetOutputLevel(OutputLevel output_level) {
    m_output_level = output_level;
}

void ChFsiFluidSystemSPH::SetCohesionForce(double Fc) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->Coh_coeff = Fc;
}

void ChFsiFluidSystemSPH::SetNumProximitySearchSteps(int steps) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->num_proximity_search_steps = steps;
}

void ChFsiFluidSystemSPH::SetUseVariableTimeStep(bool use_variable_time_step) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->use_variable_time_step = use_variable_time_step;
}

void ChFsiFluidSystemSPH::CheckSPHParameters() {
    // Check parameter compatibility with physics problem
    switch (m_paramsH->physics_problem) {
        case PhysicsProblem::CRM: {
            if (m_paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH) {
                cerr << "ERROR: Only WCSPH can be used for granular CRM problems." << endl;
                throw std::runtime_error("ISPH not supported for granular CRM problems.");
            }
            if (m_paramsH->non_newtonian) {
                cerr << "ERROR: Non-Newtonian viscosity model is not supported for granular CRM." << endl;
                throw std::runtime_error("Non-Newtonian viscosity model is not supported for granular CRM.");
            }
            if (m_paramsH->viscosity_method == ViscosityMethod::LAMINAR) {
                cerr << "ERROR: Viscosity type LAMINAR not supported for CRM granular. "
                        " Use ARTIFICIAL_UNILATERAL or ARTIFICIAL_BILATERAL."
                     << endl;
                throw std::runtime_error("Viscosity type LAMINAR not supported for CRM granular.");
            }
            if (m_paramsH->viscosity_method == ViscosityMethod::ARTIFICIAL_UNILATERAL) {
                cerr << "WARNING: Viscosity type ARTIFICIAL_UNILATERAL may be less stable for CRM granular. "
                        "Consider using ARTIFICIAL_BILATERAL or ensure the step size is small enough."
                     << endl;
            }
            if (m_paramsH->mu0 > Real(0.001)) {
                cerr << "WARNING: The Laminar viscosity parameter has been set to " << m_paramsH->mu0
                     << " but the viscosity model is not laminar. This parameter will have no influence on simulation." << endl;
            }

            // Modified Cam-Clay parameter preconditions.
            //
            // Three of these, mcc_kappa > 0, mcc_lambda > mcc_kappa and mcc_M > 0, are the
            // "critical consistency checks" the MCC manual page already published; nothing enforced
            // them. The fourth, mcc_v_lambda > 0, is added here and to the manual at the same time.
            // They are preconditions of the equations, not style:
            // the elastic bulk modulus is K = v p / mcc_kappa, and the hardening update divides by
            // (mcc_lambda - mcc_kappa). A user who transposes the two slopes gets a negative
            // denominator, which inverts the hardening law, and the run then completes with no
            // diagnostic of any kind while producing essentially zero bearing capacity.
            //
            // Gated on the PAIR of flags, not on the rheology alone: SetCfdSPH sets physics_problem to CFD
            // without resetting rheology_model_crm, so a CFD problem can legitimately be left with
            // rheology_model_crm == MCC and must not be rejected here.
            if (m_paramsH->rheology_model_crm == RheologyCRM::MCC) {
                auto mcc_fatal = [](const std::string& msg) {
                    cerr << "ERROR: " << msg << endl;
                    throw std::runtime_error(msg);
                };
                auto mcc_finite = [&](Real value, const char* name) {
                    if (!std::isfinite(double(value)))
                        mcc_fatal(std::string("MCC parameter ") + name + " is not a finite number.");
                };
                // Stream formatting, not to_string: to_string formats a float with %f, so a small
                // but legal value such as 1e-8 would be reported back to the user as "0.000000" by
                // the very message that exists to tell them what they set.
                auto mcc_num = [](Real value) {
                    std::ostringstream os;
                    os << value;
                    return os.str();
                };

                mcc_finite(m_paramsH->mcc_M, "mcc_M");
                mcc_finite(m_paramsH->mcc_kappa, "mcc_kappa");
                mcc_finite(m_paramsH->mcc_lambda, "mcc_lambda");
                mcc_finite(m_paramsH->mcc_v_lambda, "mcc_v_lambda");

                if (m_paramsH->mcc_kappa <= 0) {
                    mcc_fatal("MCC parameter mcc_kappa (swelling index) must be positive, but is " + mcc_num(m_paramsH->mcc_kappa) +
                              ". The elastic bulk modulus is computed as K = v p / mcc_kappa.");
                }
                if (m_paramsH->mcc_lambda <= m_paramsH->mcc_kappa) {
                    mcc_fatal("MCC requires mcc_lambda (compression index) > mcc_kappa (swelling index), but mcc_lambda = " + mcc_num(m_paramsH->mcc_lambda) +
                              " and mcc_kappa = " + mcc_num(m_paramsH->mcc_kappa) + ". The hardening law divides by (mcc_lambda - mcc_kappa). " +
                              "If these two look swapped, they probably are: lambda is the normal-consolidation-line slope and is the larger of the two.");
                }
                if (m_paramsH->mcc_M <= 0) {
                    mcc_fatal("MCC parameter mcc_M (critical state line slope) must be positive, but is " + mcc_num(m_paramsH->mcc_M) + ".");
                }
                if (m_paramsH->mcc_v_lambda <= 0) {
                    mcc_fatal("MCC parameter mcc_v_lambda (specific volume at the reference pressure) must be positive, but is " + mcc_num(m_paramsH->mcc_v_lambda) + ".");
                }

                // Last, and a warning rather than an error: the ordering above can hold by a
                // vanishingly small margin. The hardening update divides by (mcc_lambda - mcc_kappa),
                // so as that gap goes to zero the plastic modulus v / (mcc_lambda - mcc_kappa) grows
                // without bound and the return mapping becomes ill-conditioned. A narrow gap is a
                // legal, if extreme, model, so this reports and continues; only the ordering itself is
                // fatal.
                //
                // Two arms, because these are dimensionless slopes and neither test alone is enough.
                // The absolute floor catches a gap that has lost its significance entirely, which is
                // what single precision does to a difference of nearly equal values. The relative
                // floor catches the same pathology at a larger scale, where the gap is well
                // represented but is still a thousandth of the slopes it came from.
                Real mcc_gap = m_paramsH->mcc_lambda - m_paramsH->mcc_kappa;
                Real mcc_gap_floor = std::max(Real(1e-6), Real(1e-3) * m_paramsH->mcc_lambda);
                if (mcc_gap < mcc_gap_floor) {
                    cerr << "WARNING: MCC parameters mcc_lambda = " << mcc_num(m_paramsH->mcc_lambda) << " and mcc_kappa = " << mcc_num(m_paramsH->mcc_kappa) << " differ by only "
                         << mcc_num(mcc_gap)
                         << ". The hardening law divides by that difference, so the plastic modulus will be very large and the return mapping poorly conditioned."
                            "This is accepted as given, but confirm it is what was intended."
                         << endl;
                }
            }

            break;
        }
        case PhysicsProblem::CFD: {
            if (m_paramsH->viscosity_method == ViscosityMethod::ARTIFICIAL_BILATERAL) {
                cerr << "ERROR: Viscosity type ARTIFICIAL_BILATERAL not supported for CFD. "
                        " Use ARTIFICIAL_UNILATERAL or LAMINAR."
                     << endl;
                throw std::runtime_error("Viscosity type ARTIFICIAL_BILATERAL not supported for CFD.");
            }

            break;
        }
    }

    // ------------------------

    // Calculate default cMin and cMax
    Real3 default_cMin = mR3(-2 * m_paramsH->boxDims.x, -2 * m_paramsH->boxDims.y, -2 * m_paramsH->boxDims.z) - 10 * mR3(m_paramsH->h);
    Real3 default_cMax = mR3(+2 * m_paramsH->boxDims.x, +2 * m_paramsH->boxDims.y, +2 * m_paramsH->boxDims.z) + 10 * mR3(m_paramsH->h);

    // Check if user-defined cMin and cMax are much larger than defaults
    if (m_paramsH->cMin.x < 2 * default_cMin.x || m_paramsH->cMin.y < 2 * default_cMin.y || m_paramsH->cMin.z < 2 * default_cMin.z || m_paramsH->cMax.x > 2 * default_cMax.x ||
        m_paramsH->cMax.y > 2 * default_cMax.y || m_paramsH->cMax.z > 2 * default_cMax.z) {
        cerr << "WARNING: User-defined cMin or cMax is much larger than the default values. " << "This may slow down the simulation." << endl;
    }

    // TODO: Add check for whether computational domain is larger than SPH + BCE layers
    if (m_paramsH->d0_multiplier < 1) {
        cerr << "WARNING: Kernel interaction length multiplier is less than 1. This may lead to numerical "
                "instability due to poor particle approximation."
             << endl;
    }

    if (m_paramsH->kernel_type == KernelType::CUBIC_SPLINE && m_paramsH->d0_multiplier > 1.5) {
        // Check if W3h is defined as W3h_CubicSpline
        cerr << "WARNING: Kernel interaction radius multiplier is greater than 1.5 and the cubic spline kernel is "
                "used. This may lead to pairing instability. See Pg 10. of Ha H.Bui et al. Smoothed particle "
                "hydrodynamics (SPH) and its applications in geomechanics : From solid fracture to granular "
                "behavior and multiphase flows in porous media. You might want to switch to the Wendland kernel."
             << endl;
    }

    if (m_paramsH->num_bce_layers < 3) {
        cerr << "WARNING: Number of BCE layers is less than 3. This may cause insufficient kernel support at the "
                "boundaries and lead to leakage of particles"
             << endl;
    }

    // Check shifting method and whether defaults have changed
    if (m_paramsH->shifting_method == ShiftingMethod::NONE) {
        if (m_paramsH->shifting_xsph_eps != 0.5 || m_paramsH->shifting_ppst_push != 3.0 || m_paramsH->shifting_ppst_pull != 1.0) {
            cerr << "WARNING: Shifting method is NONE, but shifting parameters have been modified. These "
                    "changes will not take effect."
                 << endl;
        }
    } else if (m_paramsH->shifting_method == ShiftingMethod::XSPH) {
        if (m_paramsH->shifting_ppst_pull != 1.0 || m_paramsH->shifting_ppst_push != 3.0) {
            cerr << "WARNING: Shifting method is XSPH, but PPST shifting parameters have been modified. These "
                    "changes will not take effect."
                 << endl;
        }
    } else if (m_paramsH->shifting_method == ShiftingMethod::PPST) {
        if (m_paramsH->shifting_xsph_eps != 0.5) {
            cerr << "WARNING: Shifting method is PPST, but XSPH shifting parameters have been modified. These "
                    "changes will not take effect."
                 << endl;
        }
    }
}

ChFsiFluidSystemSPH::FluidProperties::FluidProperties() : density(1000), viscosity(0.1), char_length(1) {}

void ChFsiFluidSystemSPH::SetCfdSPH(const FluidProperties& fluid_props) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->physics_problem = PhysicsProblem::CFD;

    SetDensity(fluid_props.density);

    m_paramsH->mu0 = Real(fluid_props.viscosity);
    m_paramsH->L_Characteristic = Real(fluid_props.char_length);
}

ChFsiFluidSystemSPH::SoilProperties::SoilProperties()
    : density(1000),
      Young_modulus(1e6),
      Poisson_ratio(0.3),
      mu_I0(0.03),
      mu_fric_s(0.7),
      mu_fric_2(0.7),
      average_diam(0.005),
      cohesion_coeff(0),
      rheology_model(RheologyCRM::MU_OF_I),
      mcc_M(0),
      mcc_kappa(0),
      mcc_lambda(0),
      mcc_v_lambda(2.0) {}

void ChFsiFluidSystemSPH::SetCRMWorlds(const SphWorldPlan& plan) {
    ChAssertAlways(!m_is_initialized);
    if (!m_data_mgr->sphMarkers_H->posRadH.empty())
        throw std::invalid_argument("Set terrain through the CRM batch instead of adding markers to the fluid system");
    m_data_mgr->world_plan = plan;
}

void ChFsiFluidSystemSPH::SetCrmSPH(const SoilProperties& mat_props) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->physics_problem = PhysicsProblem::CRM;

    SetDensity(mat_props.density);
    m_paramsH->rheology_model_crm = mat_props.rheology_model;

    m_paramsH->E_young = Real(mat_props.Young_modulus);
    m_paramsH->Nu_poisson = Real(mat_props.Poisson_ratio);

    m_paramsH->ave_diam = Real(mat_props.average_diam);

    m_paramsH->G_shear = m_paramsH->E_young / (2.0 * (1.0 + m_paramsH->Nu_poisson));
    m_paramsH->INV_G_shear = 1.0 / m_paramsH->G_shear;
    m_paramsH->K_bulk = m_paramsH->E_young / (3.0 * (1.0 - 2.0 * m_paramsH->Nu_poisson));

    switch (m_paramsH->rheology_model_crm) {
        case RheologyCRM::MCC:
            m_paramsH->mcc_M = Real(mat_props.mcc_M);
            m_paramsH->mcc_kappa = Real(mat_props.mcc_kappa);
            m_paramsH->mcc_lambda = Real(mat_props.mcc_lambda);
            m_paramsH->mcc_v_lambda = Real(mat_props.mcc_v_lambda);
            break;
        case RheologyCRM::MU_OF_I:
            if (mat_props.mu_fric_2 < mat_props.mu_fric_s) {
                cerr << "Incorrect static and dynamic friction coefficients for MU(I) rheology (mu2 < muS)." << endl;
                throw std::runtime_error("Incorrect friction coefficients for MU(I) rheology");
            }
            m_paramsH->mu_I0 = Real(mat_props.mu_I0);
            m_paramsH->mu_fric_s = Real(mat_props.mu_fric_s);
            m_paramsH->mu_fric_2 = Real(mat_props.mu_fric_2);
            m_paramsH->Coh_coeff = Real(mat_props.cohesion_coeff);
            break;
        default:
            cerr << "Invalid rheology model." << endl;
            throw std::runtime_error("Invalid rheology model");
    }
}

ChFsiFluidSystemSPH::SPHParameters::SPHParameters()
    : integration_scheme(IntegrationScheme::RK2),
      initial_spacing(0.01),
      d0_multiplier(1.2),
      max_velocity(1.0),
      shifting_method(ShiftingMethod::XSPH),
      shifting_xsph_eps(0.5),
      shifting_ppst_push(3.0),
      shifting_ppst_pull(1.0),
      shifting_beta_implicit(1.0),
      shifting_diffusion_A(1.0),
      shifting_diffusion_AFSM(2.9),
      shifting_diffusion_AFST(2),
      min_distance_coefficient(0.01),
      density_reinit_steps(2e8),
      use_density_based_projection(false),
      num_bce_layers(3),
      use_consistent_gradient_discretization(false),
      use_consistent_laplacian_discretization(false),
      viscosity_method(ViscosityMethod::ARTIFICIAL_UNILATERAL),
      boundary_method(BoundaryMethod::ADAMI),
      kernel_type(KernelType::CUBIC_SPLINE),
      use_delta_sph(true),
      delta_sph_coefficient(0.1),
      artificial_viscosity(0.02),
      free_surface_threshold(2.4),
      num_proximity_search_steps(1),
      eos_type(EosType::ISOTHERMAL),
      use_variable_time_step(false) {}

void ChFsiFluidSystemSPH::SetSPHParameters(const SPHParameters& sph_params) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->integration_scheme = sph_params.integration_scheme;

    m_paramsH->eos_type = sph_params.eos_type;
    m_paramsH->viscosity_method = sph_params.viscosity_method;
    m_paramsH->boundary_method = sph_params.boundary_method;
    m_paramsH->kernel_type = sph_params.kernel_type;
    m_paramsH->shifting_method = sph_params.shifting_method;

    m_paramsH->d0 = sph_params.initial_spacing;
    m_paramsH->volume0 = cube(m_paramsH->d0);
    m_paramsH->markerMass = m_paramsH->volume0 * m_paramsH->rho0;
    m_paramsH->d0_multiplier = sph_params.d0_multiplier;
    m_paramsH->h = m_paramsH->d0_multiplier * m_paramsH->d0;
    m_paramsH->ood0 = 1 / m_paramsH->d0;
    m_paramsH->ooh = 1 / m_paramsH->h;

    m_paramsH->v_Max = sph_params.max_velocity;
    m_paramsH->shifting_xsph_eps = sph_params.shifting_xsph_eps;
    m_paramsH->shifting_ppst_push = sph_params.shifting_ppst_push;
    m_paramsH->shifting_ppst_pull = sph_params.shifting_ppst_pull;
    m_paramsH->shifting_beta_implicit = sph_params.shifting_beta_implicit;
    m_paramsH->shifting_diffusion_A = sph_params.shifting_diffusion_A;
    m_paramsH->shifting_diffusion_AFSM = sph_params.shifting_diffusion_AFSM;
    m_paramsH->shifting_diffusion_AFST = sph_params.shifting_diffusion_AFST;
    m_paramsH->epsMinMarkersDis = sph_params.min_distance_coefficient;

    m_paramsH->density_reinit_steps = sph_params.density_reinit_steps;
    m_paramsH->use_density_based_projection = sph_params.use_density_based_projection;

    m_paramsH->num_bce_layers = sph_params.num_bce_layers;

    m_paramsH->use_consistent_gradient_discretization = sph_params.use_consistent_gradient_discretization;
    m_paramsH->use_consistent_laplacian_discretization = sph_params.use_consistent_laplacian_discretization;
    m_paramsH->artificial_viscosity = sph_params.artificial_viscosity;
    m_paramsH->use_delta_sph = sph_params.use_delta_sph;
    m_paramsH->density_delta = sph_params.delta_sph_coefficient;

    m_paramsH->free_surface_threshold = Real(sph_params.free_surface_threshold);

    m_paramsH->num_proximity_search_steps = sph_params.num_proximity_search_steps;

    m_paramsH->use_variable_time_step = sph_params.use_variable_time_step;
}

ChFsiFluidSystemSPH::LinSolverParameters::LinSolverParameters() : type(SolverType::JACOBI), atol(0.0), rtol(0.0), max_num_iters(1000) {}

void ChFsiFluidSystemSPH::SetLinSolverParameters(const LinSolverParameters& linsolv_params) {
    ChAssertAlways(!m_is_initialized);
    m_paramsH->LinearSolver = linsolv_params.type;
    m_paramsH->LinearSolver_Abs_Tol = linsolv_params.atol;
    m_paramsH->LinearSolver_Rel_Tol = linsolv_params.rtol;
    m_paramsH->LinearSolver_Max_Iter = linsolv_params.max_num_iters;
}

ChFsiFluidSystemSPH::SplashsurfParameters::SplashsurfParameters() : smoothing_length(1.5), cube_size(0.5), surface_threshold(0.6) {}

//------------------------------------------------------------------------------

PhysicsProblem ChFsiFluidSystemSPH::GetPhysicsProblem() const {
    return m_paramsH->physics_problem;
}

std::string ChFsiFluidSystemSPH::GetPhysicsProblemString() const {
    std::string problem = "";
    switch (m_paramsH->physics_problem) {
        case PhysicsProblem::CFD:
            problem = "CFD";
            break;
        case PhysicsProblem::CRM:
            problem = "CRM";
            break;
    }

    return problem;
}

std::string ChFsiFluidSystemSPH::GetSphIntegrationSchemeString() const {
    std::string method = "";
    switch (m_paramsH->integration_scheme) {
        case IntegrationScheme::EULER:
            method = "WCSPH_EULER";
            break;
        case IntegrationScheme::RK2:
            method = "WCSPH_RK2";
            break;
        case IntegrationScheme::VERLET:
            method = "WC_SPH_VERLET";
            break;
        case IntegrationScheme::SYMPLECTIC:
            method = "WCSPH_SYMPLECTIC";
            break;
        case IntegrationScheme::IMPLICIT_SPH:
            method = "ISPH";
            break;
    }

    return method;
}

//------------------------------------------------------------------------------

// Convert host data from the provided SOA to the data manager's AOS and copy to device.
void ChFsiFluidSystemSPH::LoadSolidStates(const std::vector<FsiBodyState>& body_states) {
    size_t num_bodies = body_states.size();
    for (size_t i = 0; i < num_bodies; i++) {
        m_data_mgr->fsiBodyState_H->pos[i] = ToReal3(body_states[i].pos);
        m_data_mgr->fsiBodyState_H->lin_vel[i] = ToReal3(body_states[i].lin_vel);
        m_data_mgr->fsiBodyState_H->lin_acc[i] = ToReal3(body_states[i].lin_acc);
        m_data_mgr->fsiBodyState_H->rot[i] = ToReal4(body_states[i].rot);
        // The angular velocity and acceleration in FsiBodyState are expressed in the global frame, but the SPH solver
        // uses them expressed in the body frame
        m_data_mgr->fsiBodyState_H->ang_vel[i] = ToReal3(body_states[i].rot.RotateBack(body_states[i].ang_vel));
        m_data_mgr->fsiBodyState_H->ang_acc[i] = ToReal3(body_states[i].rot.RotateBack(body_states[i].ang_acc));
    }

    if (num_bodies > 0)
        m_data_mgr->fsiBodyState_D->CopyFromH(*m_data_mgr->fsiBodyState_H);

    // Update solid AABBs (expressed in absolute frame)
    m_data_mgr->UpdateActiveDomains();
}

// Copy from device and convert host data from the data manager's AOS to the output SOA
void ChFsiFluidSystemSPH::StoreSolidForces(std::vector<FsiBodyForce>& body_forces) {
    auto forcesH = m_data_mgr->GetRigidForces();
    auto torquesH = m_data_mgr->GetRigidTorques();

    size_t num_bodies = body_forces.size();
    for (size_t i = 0; i < num_bodies; i++) {
        body_forces[i].force = ToChVector(forcesH[i]);
        body_forces[i].torque = ToChVector(torquesH[i]);
    }
}

#ifdef CHRONO_FEA
// Convert host data from the provided SOA to the data manager's AOS and copy to device.
void ChFsiFluidSystemSPH::LoadSolidStates(const std::vector<FsiBodyState>& body_states,
                                          const std::vector<FsiMeshState>& mesh1D_states,
                                          const std::vector<FsiMeshState>& mesh2D_states) {
    {
        size_t num_bodies = body_states.size();
        for (size_t i = 0; i < num_bodies; i++) {
            m_data_mgr->fsiBodyState_H->pos[i] = ToReal3(body_states[i].pos);
            m_data_mgr->fsiBodyState_H->lin_vel[i] = ToReal3(body_states[i].lin_vel);
            m_data_mgr->fsiBodyState_H->lin_acc[i] = ToReal3(body_states[i].lin_acc);
            m_data_mgr->fsiBodyState_H->rot[i] = ToReal4(body_states[i].rot);
            // The angular velocity and acceleration in FsiBodyState are expressed in the global frame, but the SPH
            // solver uses them expressed in the body frame
            m_data_mgr->fsiBodyState_H->ang_vel[i] = ToReal3(body_states[i].rot.RotateBack(body_states[i].ang_vel));
            m_data_mgr->fsiBodyState_H->ang_acc[i] = ToReal3(body_states[i].rot.RotateBack(body_states[i].ang_acc));
        }

        if (num_bodies > 0)
            m_data_mgr->fsiBodyState_D->CopyFromH(*m_data_mgr->fsiBodyState_H);
    }

    {
        size_t num_meshes = mesh1D_states.size();
        int index = 0;
        for (size_t imesh = 0; imesh < num_meshes; imesh++) {
            size_t num_nodes = mesh1D_states[imesh].pos.size();
            for (size_t inode = 0; inode < num_nodes; inode++) {
                m_data_mgr->fsiMesh1DState_H->pos[index] = ToReal3(mesh1D_states[imesh].pos[inode]);
                m_data_mgr->fsiMesh1DState_H->vel[index] = ToReal3(mesh1D_states[imesh].vel[inode]);
                m_data_mgr->fsiMesh1DState_H->acc[index] = ToReal3(mesh1D_states[imesh].acc[inode]);
                if (mesh1D_states[imesh].has_node_directions)
                    m_data_mgr->fsiMesh1DState_H->dir[index] = ToReal3(mesh1D_states[imesh].dir[inode]);

                index++;
            }
        }

        if (num_meshes > 0) {
            ChDebugLog(" mesh1D | host size: " << m_data_mgr->fsiMesh1DState_H->dir.size() << " device size: " << m_data_mgr->fsiMesh1DState_D->dir.size());
            m_data_mgr->fsiMesh1DState_D->CopyFromH(*m_data_mgr->fsiMesh1DState_H);
            m_data_mgr->fsiMesh1DState_D->CopyDirectionsFromH(*m_data_mgr->fsiMesh1DState_H);
        }
    }

    {
        size_t num_meshes = mesh2D_states.size();
        int index = 0;
        for (size_t imesh = 0; imesh < num_meshes; imesh++) {
            size_t num_nodes = mesh2D_states[imesh].pos.size();
            for (size_t inode = 0; inode < num_nodes; inode++) {
                m_data_mgr->fsiMesh2DState_H->pos[index] = ToReal3(mesh2D_states[imesh].pos[inode]);
                m_data_mgr->fsiMesh2DState_H->vel[index] = ToReal3(mesh2D_states[imesh].vel[inode]);
                m_data_mgr->fsiMesh2DState_H->acc[index] = ToReal3(mesh2D_states[imesh].acc[inode]);
                if (mesh2D_states[imesh].has_node_directions)
                    m_data_mgr->fsiMesh2DState_H->dir[index] = ToReal3(mesh2D_states[imesh].dir[inode]);

                index++;
            }
        }

        if (num_meshes > 0) {
            ChDebugLog(" mesh2D | host size: " << m_data_mgr->fsiMesh2DState_H->dir.size() << " device size: " << m_data_mgr->fsiMesh2DState_D->dir.size());
            m_data_mgr->fsiMesh2DState_D->CopyFromH(*m_data_mgr->fsiMesh2DState_H);
            m_data_mgr->fsiMesh2DState_D->CopyDirectionsFromH(*m_data_mgr->fsiMesh2DState_H);
        }
    }

    // Update solid AABBs (expressed in absolute frame)
    m_data_mgr->UpdateActiveDomains();
}

// Copy from device and convert host data from the data manager's AOS to the output SOA
void ChFsiFluidSystemSPH::StoreSolidForces(std::vector<FsiBodyForce>& body_forces, std::vector<FsiMeshForce>& mesh1D_forces, std::vector<FsiMeshForce>& mesh2D_forces) {
    {
        auto forcesH = m_data_mgr->GetRigidForces();
        auto torquesH = m_data_mgr->GetRigidTorques();

        size_t num_bodies = body_forces.size();
        for (size_t i = 0; i < num_bodies; i++) {
            body_forces[i].force = ToChVector(forcesH[i]);
            body_forces[i].torque = ToChVector(torquesH[i]);
        }
    }

    {
        auto forces_H = m_data_mgr->GetMesh1DForces();

        size_t num_meshes = mesh1D_forces.size();
        int index = 0;
        for (size_t imesh = 0; imesh < num_meshes; imesh++) {
            size_t num_nodes = mesh1D_forces[imesh].force.size();
            for (size_t inode = 0; inode < num_nodes; inode++) {
                mesh1D_forces[imesh].force[inode] = ToChVector(forces_H[index]);
                index++;
            }
        }
    }

    {
        auto forces_H = m_data_mgr->GetMesh2DForces();

        size_t num_meshes = mesh2D_forces.size();
        int index = 0;
        for (size_t imesh = 0; imesh < num_meshes; imesh++) {
            size_t num_nodes = mesh2D_forces[imesh].force.size();
            for (size_t inode = 0; inode < num_nodes; inode++) {
                mesh2D_forces[imesh].force[inode] = ToChVector(forces_H[index]);
                index++;
            }
        }
    }
}

void ChFsiFluidSystemSPH::SetBcePattern1D(BcePatternMesh1D pattern, bool remove_center) {
    m_pattern1D = pattern;
    m_remove_center1D = remove_center;
}

void ChFsiFluidSystemSPH::SetBcePattern2D(BcePatternMesh2D pattern, bool remove_center) {
    m_pattern2D = pattern;
    m_remove_center2D = remove_center;
}
#endif

//------------------------------------------------------------------------------

void PrintDeviceProperties(const gpuDeviceProp& prop) {
    cout << "GPU device: " << prop.name << endl;
    cout << "  Total global memory: " << prop.totalGlobalMem / (1024. * 1024. * 1024.) << " GB" << endl;
    cout << "  Total constant memory: " << prop.totalConstMem / 1024. << " KB" << endl;
    cout << "  Total available static shared memory per block: " << prop.sharedMemPerBlock / 1024. << " KB" << endl;
    cout << "  Number of multiprocessors: " << prop.multiProcessorCount << endl;
#if defined(CHRONO_USE_HIP)
    cout << "  Warp/Wavefront size: " << prop.warpSize << endl;
    cout << "  Max threads per block: " << prop.maxThreadsPerBlock << endl;
#else
    cout << "  Compute capability: " << prop.major << "." << prop.minor << endl;
    cout << "  Max. dynamic shared memory per block: " << prop.sharedMemPerBlockOptin / 1024. << " KB" << endl;
    cout << "  Total shared memory per multiprocessor: " << prop.sharedMemPerMultiprocessor / 1024. << " KB" << endl;
#endif
}

void PrintParams(const ChFsiParamsSPH& params, const Counters& counters) {
    cout << "Simulation parameters" << endl;

    switch (params.viscosity_method) {
        case ViscosityMethod::LAMINAR:
            cout << "  Viscosity treatment: Laminar" << endl;
            break;
        case ViscosityMethod::ARTIFICIAL_UNILATERAL:
            cout << "  Viscosity treatment: Artificial Unilateral";
            cout << "  (coefficient: " << params.artificial_viscosity << ")" << endl;
            break;
        case ViscosityMethod::ARTIFICIAL_BILATERAL:
            cout << "  Viscosity treatment: Artificial Bilateral";
            cout << "  (coefficient: " << params.artificial_viscosity << ")" << endl;
            break;
    }

    switch (params.boundary_method) {
        case BoundaryMethod::ADAMI:
            cout << "  Boundary treatment: Adami" << endl;
            break;
        case BoundaryMethod::HOLMES:
            cout << "  Boundary treatment: Holmes" << endl;
            break;
    }

    switch (params.kernel_type) {
        case KernelType::QUADRATIC:
            cout << "  Kernel type: Quadratic" << endl;
            break;
        case KernelType::CUBIC_SPLINE:
            cout << "  Kernel type: Cubic Spline" << endl;
            break;
        case KernelType::QUINTIC_SPLINE:
            cout << "  Kernel type: Quintic Spline" << endl;
            break;
        case KernelType::WENDLAND:
            cout << "  Kernel type: Wendland Quintic" << endl;
            break;
    }

    switch (params.shifting_method) {
        case ShiftingMethod::XSPH:
            cout << "  Shifting method: XSPH" << endl;
            break;
        case ShiftingMethod::PPST:
            cout << "  Shifting method: PPST" << endl;
            break;
        case ShiftingMethod::PPST_XSPH:
            cout << "  Shifting method: PPST_XSPH" << endl;
            break;
        case ShiftingMethod::DIFFUSION:
            cout << "  Shifting method: Diffusion" << endl;
            break;
        case ShiftingMethod::DIFFUSION_XSPH:
            cout << "  Shifting method: Diffusion_XSPH" << endl;
            break;
        case ShiftingMethod::NONE:
            cout << "  Shifting method: None" << endl;
            break;
    }

    switch (params.integration_scheme) {
        case IntegrationScheme::EULER:
            cout << "  Integration scheme: Explicit Euler" << endl;
            break;
        case IntegrationScheme::RK2:
            cout << "  Integration scheme: Runge-Kutta 2" << endl;
            break;
        case IntegrationScheme::SYMPLECTIC:
            cout << "  Integration scheme: Symplectic Euler" << endl;
            break;
        case IntegrationScheme::IMPLICIT_SPH:
            cout << "  Integration scheme: Implicit SPH" << endl;
            break;
    }

    cout << "  num_neighbors: " << params.num_neighbors << endl;
    cout << "  bodyForce3: " << params.bodyForce3.x << " " << params.bodyForce3.y << " " << params.bodyForce3.z << endl;
    cout << "  gravity: " << params.gravity.x << " " << params.gravity.y << " " << params.gravity.z << endl;

    cout << "  d0: " << params.d0 << endl;
    cout << "  1/d0: " << params.ood0 << endl;
    cout << "  d0_multiplier: " << params.d0_multiplier << endl;
    cout << "  h: " << params.h << endl;
    cout << "  1/h: " << params.ooh << endl;

    cout << "  num_bce_layers: " << params.num_bce_layers << endl;
    cout << "  epsMinMarkersDis: " << params.epsMinMarkersDis << endl;
    cout << "  volume0: " << params.volume0 << endl;
    cout << "  gradient_type: " << params.gradient_type << endl;

    if (params.shifting_method == ShiftingMethod::XSPH) {
        cout << "  shifting_xsph_eps: " << params.shifting_xsph_eps << endl;
    } else if (params.shifting_method == ShiftingMethod::PPST) {
        cout << "  shifting_ppst_push: " << params.shifting_ppst_push << endl;
        cout << "  shifting_ppst_pull: " << params.shifting_ppst_pull << endl;
    } else if (params.shifting_method == ShiftingMethod::PPST_XSPH) {
        cout << "  shifting_xsph_eps: " << params.shifting_xsph_eps << endl;
        cout << "  shifting_ppst_push: " << params.shifting_ppst_push << endl;
        cout << "  shifting_ppst_pull: " << params.shifting_ppst_pull << endl;
    } else if (params.shifting_method == ShiftingMethod::DIFFUSION) {
        cout << "  shifting_diffusion_A: " << params.shifting_diffusion_A << endl;
        cout << "  shifting_diffusion_AFSM: " << params.shifting_diffusion_AFSM << endl;
        cout << "  shifting_diffusion_AFST: " << params.shifting_diffusion_AFST << endl;
    } else if (params.shifting_method == ShiftingMethod::DIFFUSION_XSPH) {
        cout << "  shifting_xsph_eps: " << params.shifting_xsph_eps << endl;
        cout << "  shifting_diffusion_A: " << params.shifting_diffusion_A << endl;
        cout << "  shifting_diffusion_AFSM: " << params.shifting_diffusion_AFSM << endl;
        cout << "  shifting_diffusion_AFST: " << params.shifting_diffusion_AFST << endl;
    }
    cout << "  density_reinit_steps: " << params.density_reinit_steps << endl;

    cout << "  Proximity search performed every " << params.num_proximity_search_steps << " steps" << endl;
    cout << "  use_variable_time_step: " << params.use_variable_time_step << endl;
    cout << "  dT: " << params.dT << endl;

    cout << "  free_surface_threshold: " << params.free_surface_threshold << endl;

    cout << "  PPE_relaxation: " << params.PPE_relaxation << endl;
    cout << "  Conservative_Form: " << params.Conservative_Form << endl;
    cout << "  Pressure_Constraint: " << params.Pressure_Constraint << endl;

    cout << "  binSize0: " << params.binSize0 << endl;
    cout << "  boxDims: " << params.boxDims.x << " " << params.boxDims.y << " " << params.boxDims.z << endl;
    cout << "  gridSize: " << params.gridSize.x << " " << params.gridSize.y << " " << params.gridSize.z << endl;
    cout << "  cMin: " << params.cMin.x << " " << params.cMin.y << " " << params.cMin.z << endl;
    cout << "  cMax: " << params.cMax.x << " " << params.cMax.y << " " << params.cMax.z << endl;

    ////Real dt_CFL = params.Co_number * params.h / 2.0 / MaxVel;
    ////Real dt_nu = 0.2 * params.h * params.h / (params.mu0 / params.rho0);
    ////Real dt_body = 0.1 * sqrt(params.h / length(params.bodyForce3 + params.gravity));
    ////Real dt = std::min(dt_body, std::min(dt_CFL, dt_nu));

    // ------------

    switch (params.physics_problem) {
        case PhysicsProblem::CFD:
            cout << "Fluid material properties" << endl;

            cout << "  rho0: " << params.rho0 << endl;
            cout << "  invrho0: " << params.invrho0 << endl;
            cout << "  markerMass: " << params.markerMass << endl;

            cout << "  mu0: " << params.mu0 << endl;
            cout << "  L_Characteristic: " << params.L_Characteristic << endl;
            cout << "  v_Max: " << params.v_Max << endl;
            cout << "  Cs: " << params.Cs << endl;

            cout << "  rheology_model: " << (int)params.rheology_model << endl;
            cout << "  non_newtonian: " << params.non_newtonian << endl;
            cout << "  mu_max: " << params.mu_max << endl;
            cout << "  HB_k: " << params.HB_k << endl;
            cout << "  HB_n: " << params.HB_n << endl;
            cout << "  HB_tau0: " << params.HB_tau0 << endl;

            break;

        case PhysicsProblem::CRM:
            cout << "Soil material properties" << endl;

            cout << "  rho0: " << params.rho0 << endl;
            cout << "  invrho0: " << params.invrho0 << endl;
            cout << "  markerMass: " << params.markerMass << endl;

            cout << "  E_young: " << params.E_young << endl;
            cout << "  Nu_Poisson: " << params.Nu_poisson << endl;
            cout << "  G_shear: " << params.G_shear << endl;
            cout << "  INV_G_shear: " << params.INV_G_shear << endl;
            cout << "  K_bulk: " << params.K_bulk << endl;
            cout << "  ave_diam: " << params.ave_diam << endl;
            cout << "  Cs: " << params.Cs << endl;

            if (params.rheology_model_crm == RheologyCRM::MU_OF_I) {
                cout << "  CRM rheology model: MU_OF_I" << endl;

                cout << "    mu_fric_s: " << params.mu_fric_s << endl;
                cout << "    mu_fric_2: " << params.mu_fric_2 << endl;
                cout << "    mu_I0: " << params.mu_I0 << endl;
                cout << "    Coh_coeff: " << params.Coh_coeff << endl;
                cout << "    mu_of_I : " << (int)params.mu_of_I << endl;
                cout << "    mu_I_b: " << params.mu_I_b << endl;

            } else {
                cout << "  CRM rheology model: MCC" << endl;

                cout << "    mcc_M: " << params.mcc_M << endl;
                cout << "    mcc_kappa: " << params.mcc_kappa << endl;
                cout << "    mcc_lambda: " << params.mcc_lambda << endl;
                cout << "    mcc_v_lambda: " << params.mcc_v_lambda << endl;
            }

            break;
    }

    // ------------

    cout << "Counters" << endl;
    cout << "  numFsiBodies:       " << counters.numFsiBodies << endl;
    cout << "  numFsiElements1D:   " << counters.numFsiElements1D << endl;
    cout << "  numFsiElements2D:   " << counters.numFsiElements2D << endl;
    cout << "  numFsiNodes1D:      " << counters.numFsiNodes1D << endl;
    cout << "  numFsiNodes2D:      " << counters.numFsiNodes2D << endl;
    cout << "  numGhostMarkers:    " << counters.numGhostMarkers << endl;
    cout << "  numHelperMarkers:   " << counters.numHelperMarkers << endl;
    cout << "  numFluidMarkers:    " << counters.numFluidMarkers << endl;
    cout << "  numBoundaryMarkers: " << counters.numBoundaryMarkers << endl;
    cout << "  numRigidMarkers:    " << counters.numRigidMarkers << endl;
    cout << "  numMesh1DMarkers:   " << counters.numMesh1DMarkers << endl;
    cout << "  numMesh2DMarkers:   " << counters.numMesh2DMarkers << endl;
    cout << "  numAllMarkers:      " << counters.numAllMarkers << endl;
    cout << "  startRigidMarkers:  " << counters.startRigidMarkers << endl;
    cout << "  startMesh1DMarkers: " << counters.startMesh1DMarkers << endl;
    cout << "  startMesh2DMarkers: " << counters.startMesh2DMarkers << endl;
}

void PrintRefArrays(const thrust::host_vector<int4>& referenceArray, const thrust::host_vector<int4>& referenceArray_FEA) {
    cout << "Reference array (size: " << referenceArray.size() << ")" << endl;
    for (size_t i = 0; i < referenceArray.size(); i++) {
        const int4& num = referenceArray[i];
        cout << "  " << i << ": " << num.x << " " << num.y << " " << num.z << " " << num.w << endl;
    }
    cout << "Reference array FEA (size: " << referenceArray_FEA.size() << ")" << endl;
    for (size_t i = 0; i < referenceArray_FEA.size(); i++) {
        const int4& num = referenceArray_FEA[i];
        cout << "  " << i << ": " << num.x << " " << num.y << " " << num.z << " " << num.w << endl;
    }
    cout << endl;
}

//------------------------------------------------------------------------------

//// TODO FSI bodies:
////   - give control over Cartesian / polar BCE distribution (where applicable)
////   - eliminate duplicate BCE markers (from multiple volumes). Easiest if BCE created on a grid!
//// TODO FSI meshes:
////   - consider using monotone cubic Hermite interpolation instead of cubic Bezier

void ChFsiFluidSystemSPH::OnAddRigidBody(std::shared_ptr<FsiBody> fsi_body, bool check_embedded) {
    ChAssertAlways(!m_is_initialized);

    FsiSphBody b;
    b.fsi_body = fsi_body;
    b.check_embedded = check_embedded;

    CreateRigidBodyBce(fsi_body, b.bce_ids, b.bce_coords, b.bce);
    m_num_rigid_bodies++;

    m_bodies.push_back(b);
    m_ad_body.push_back(ChAABB());
}

void ChFsiFluidSystemSPH::CreateRigidBodyBce(std::shared_ptr<FsiBody> fsi_body, std::vector<int>& bce_ids, std::vector<ChVector3d>& bce_coords, std::vector<ChVector3d>& bce) {
    const auto& geometry = fsi_body->geometry;
    if (geometry) {
        for (const auto& sphere : geometry->coll_spheres) {
            auto points = CreatePointsSphereInterior(sphere.radius, true);
            for (auto& p : points)
                p += sphere.pos;
            bce_coords.insert(bce_coords.end(), points.begin(), points.end());
        }
        for (const auto& box : geometry->coll_boxes) {
            auto points = CreatePointsBoxInterior(box.dims);
            for (auto& p : points)
                p = box.pos + box.rot.Rotate(p);
            bce_coords.insert(bce_coords.end(), points.begin(), points.end());
        }
        for (const auto& cyl : geometry->coll_cylinders) {
            auto points = CreatePointsCylinderInterior(cyl.radius, cyl.length, true);
            for (auto& p : points)
                p = cyl.pos + cyl.rot.Rotate(p);
            bce_coords.insert(bce_coords.end(), points.begin(), points.end());
        }
        for (const auto& mesh : geometry->coll_meshes) {
            auto points = CreatePointsMesh(*mesh.trimesh);
            bce_coords.insert(bce_coords.end(), points.begin(), points.end());
        }

        // Get global BCE positions
        const auto& X_G_R = fsi_body->body->GetFrameRefToAbs();
        std::transform(bce_coords.begin(), bce_coords.end(), std::back_inserter(bce), [&X_G_R](ChVector3d& v) { return X_G_R.TransformPointLocalToParent(v); });

        // Get local BCE coordinates relative to centroidal frame
        bce_coords.clear();
        const auto& X_G_COM = fsi_body->body->GetFrameCOMToAbs();
        std::transform(bce.begin(), bce.end(), std::back_inserter(bce_coords), [&X_G_COM](ChVector3d& v) { return X_G_COM.TransformPointParentToLocal(v); });

        // Set BCE body association
        bce_ids.resize(bce_coords.size(), fsi_body->index);
    }
}

#ifdef CHRONO_FEA

void ChFsiFluidSystemSPH::OnAddFeaMesh1D(std::shared_ptr<FsiMesh1D> fsi_mesh, bool check_embedded) {
    ChAssertAlways(!m_is_initialized);

    FsiSphMesh1D m;
    m.fsi_mesh = fsi_mesh;
    m.check_embedded = check_embedded;

    CreateFeaMesh1DBce(fsi_mesh, m_pattern1D, m_remove_center1D, m.bce_ids, m.bce_coords, m.bce);
    m_num_flex1D_meshes++;
    m_num_flex1D_nodes += fsi_mesh->GetNumNodes();
    m_num_flex1D_elements += fsi_mesh->GetNumElements();

    m_meshes1D.push_back(m);
    m_ad_mesh1D.push_back(ChAABB());
}

void ChFsiFluidSystemSPH::OnAddFeaMesh2D(std::shared_ptr<FsiMesh2D> fsi_mesh, bool check_embedded) {
    ChAssertAlways(!m_is_initialized);

    FsiSphMesh2D m;
    m.fsi_mesh = fsi_mesh;
    m.check_embedded = check_embedded;

    CreateFeaMesh2DBce(fsi_mesh, m_pattern2D, m_remove_center2D, m.bce_ids, m.bce_coords, m.bce);
    m_num_flex2D_meshes++;
    m_num_flex2D_nodes += fsi_mesh->GetNumNodes();
    m_num_flex2D_elements += fsi_mesh->GetNumElements();

    m_meshes2D.push_back(m);
    m_ad_mesh2D.push_back(ChAABB());
}

void GetOrthogonalAxes(const ChVector3d& x, ChVector3d& y, ChVector3d& z) {
    ChVector3d y_tmp(0, 1, 0);
    if (x.y() > 0.9 || x.y() < -0.9) {
        y_tmp.x() = 1;
        y_tmp.y() = 0;
    }
    z = Vcross(x, y_tmp).GetNormalized();
    y = Vcross(z, x);
}

// Host counterpart of get_projected_axes (see SphCustomMath.cuh).
void GetProjectedAxes(const ChVector3d& x, const ChVector3d& n, ChVector3d& y, ChVector3d& z) {
    ChVector3d n_perp = n - Vdot(n, x) * x;
    double len = n_perp.Length();
    if (len < 1e-3) {
        GetOrthogonalAxes(x, y, z);
        return;
    }
    y = n_perp / len;
    z = Vcross(x, y);
}

// Initial reference normal for a 1-D segment with given end points.
// The cross-section frames of all BCE markers on the segment are derived from this normal, which is then carried over
// to the current segment configuration at each update of the BCE marker states (see SphBceManager).
ChVector3d GetSegmentNormal(const ChVector3d& P0, const ChVector3d& P1) {
    ChVector3d y;
    ChVector3d z;
    GetOrthogonalAxes((P1 - P0).GetNormalized(), y, z);
    return y;
}

void ChFsiFluidSystemSPH::CreateFeaMesh1DBce(std::shared_ptr<FsiMesh1D> fsi_mesh,
                                             BcePatternMesh1D pattern,
                                             bool remove_center,
                                             std::vector<ChVector3i>& bce_ids,
                                             std::vector<ChVector3d>& bce_coords,
                                             std::vector<ChVector3d>& bce) {
    auto meshID = fsi_mesh->index;
    const auto& surface = fsi_mesh->contact_surface;

    Real spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Load nodal directions if requested (from FSI mesh or calculate)
    bool use_node_directions = (m_node_directions_mode != NodeDirectionsMode::NONE);
    std::vector<ChVector3d> dir;

    if (m_node_directions_mode == NodeDirectionsMode::EXACT) {
        //// TODO - exact node directions
        //// use from FSI mesh or fall back on average
    }

    if (m_node_directions_mode == NodeDirectionsMode::AVERAGE) {
        dir.resize(fsi_mesh->GetNumNodes());
        std::fill(dir.begin(), dir.end(), VNULL);
        for (const auto& seg : surface->GetSegmentsXYZ()) {
            const auto& node0 = seg->GetNode(0);
            const auto& node1 = seg->GetNode(1);
            auto i0 = fsi_mesh->ptr2ind_map.at(node0);
            auto i1 = fsi_mesh->ptr2ind_map.at(node1);
            auto d = (node1->GetPos() - node0->GetPos()).GetNormalized();
            dir[i0] += d;
            dir[i1] += d;
        }
        for (auto& d : dir)
            d.Normalize();
    }

    // Traverse the contact segments:
    // - calculate their discretization number n
    //   (largest number that results in a discretization no coarser than the initial spacing)
    // - generate segment coordinates for a uniform grid over the segment (load `bce_coords`)
    // - generate mesh and segment association (load `bce_ids`)
    // - generate initial global BCE positions (load `bce`)
    unsigned int num_seg = (unsigned int)surface->GetSegmentsXYZ().size();
    for (unsigned int segID = 0; segID < num_seg; segID++) {
        const auto& seg = surface->GetSegmentsXYZ()[segID];

        auto i0 = fsi_mesh->ptr2ind_map.at(seg->GetNode(0));
        auto i1 = fsi_mesh->ptr2ind_map.at(seg->GetNode(1));

        const auto& P0 = seg->GetNode(0)->GetPos();  // vertex 0 position (absolute coordinates)
        const auto& P1 = seg->GetNode(1)->GetPos();  // vertex 1 position (absolute coordinates)

        ////cout << segID << "  " << P0 << "  |  " << P1 << endl;

        auto len = (P1 - P0).Length();          // segment length
        auto normal = GetSegmentNormal(P0, P1);  // segment reference normal
        int n = (int)std::ceil(len / spacing);  // required divisions on segment

        for (int i = 0; i <= n; i++) {
            if (i == 0 && !seg->OwnsNode(0))  // segment does not own vertex 0
                continue;
            if (i == n && !seg->OwnsNode(1))  // segment does not own vertex 1
                continue;

            auto t = double(i) / n;

            ChVector3d P;
            ChVector3d D;
            if (use_node_directions) {
                // Cubic Hermite interpolation; the Hermite tangents are the unit node directions scaled by the segment
                // length (as in the device BCE marker update)
                auto T0 = dir[i0] * len;
                auto T1 = dir[i1] * len;

                auto t2 = t * t;
                auto t3 = t2 * t;

                auto a0 = 2 * t3 - 3 * t2 + 1;
                auto a1 = -2 * t3 + 3 * t2;
                auto b0 = t3 - 2 * t2 + t;
                auto b1 = t3 - t2;
                P = P0 * a0 + P1 * a1 + T0 * b0 + T1 * b1;

                auto a0d = 6 * t2 - 6 * t;
                auto a1d = -6 * t2 + 6 * t;
                auto b0d = 3 * t2 - 4 * t + 1;
                auto b1d = 3 * t2 - 2 * t;
                D = P0 * a0d + P1 * a1d + T0 * b0d + T1 * b1d;
            } else {
                P = P0 * (1 - t) + P1 * t;
                D = P1 - P0;
            }

            // Create local frame (from the segment reference normal, for continuity along the segment)
            ChVector3d x_dir = D.GetNormalized();
            ChVector3d y_dir;
            ChVector3d z_dir;
            GetProjectedAxes(x_dir, normal, y_dir, z_dir);

            for (int j = -num_layers + 1; j <= num_layers - 1; j += 2) {
                for (int k = -num_layers + 1; k <= num_layers - 1; k += 2) {
                    if (remove_center && j == 0 && k == 0)
                        continue;
                    if (pattern == BcePatternMesh1D::STAR && std::abs(j) + std::abs(k) > num_layers)
                        continue;
                    double y_val = j * spacing / 2;
                    double z_val = k * spacing / 2;

                    bce.push_back(P + y_val * y_dir + z_val * z_dir);
                    bce_coords.push_back({t, y_val, z_val});
                    bce_ids.push_back(ChVector3i(meshID, segID, m_num_flex1D_elements + segID));
                }
            }
        }
    }
}

void ChFsiFluidSystemSPH::CreateFeaMesh2DBce(std::shared_ptr<FsiMesh2D> fsi_mesh,
                                             BcePatternMesh2D pattern,
                                             bool remove_center,
                                             std::vector<ChVector3i>& bce_ids,
                                             std::vector<ChVector3d>& bce_coords,
                                             std::vector<ChVector3d>& bce) {
    auto meshID = fsi_mesh->index;
    const auto& surface = fsi_mesh->contact_surface;

    // Load nodal directions if requested (from FSI mesh or calculate)
    bool use_node_directions = (m_node_directions_mode != NodeDirectionsMode::NONE);
    std::vector<ChVector3d> dir;

    if (m_node_directions_mode == NodeDirectionsMode::EXACT) {
        //// TODO - exact node directions
        //// use from FSI mesh or fall back on average
    }

    if (m_node_directions_mode == NodeDirectionsMode::AVERAGE) {
        dir.resize(fsi_mesh->GetNumNodes());
        std::fill(dir.begin(), dir.end(), VNULL);
        for (const auto& tri : surface->GetTrianglesXYZ()) {
            const auto& node0 = tri->GetNode(0);
            const auto& node1 = tri->GetNode(1);
            const auto& node2 = tri->GetNode(2);
            auto i0 = fsi_mesh->ptr2ind_map.at(node0);
            auto i1 = fsi_mesh->ptr2ind_map.at(node1);
            auto i2 = fsi_mesh->ptr2ind_map.at(node2);
            auto d = ChTriangle::CalcNormal(node0->GetPos(), node1->GetPos(), node2->GetPos());
            dir[i0] += d;
            dir[i1] += d;
            dir[i2] += d;
        }
        for (auto& d : dir)
            d.Normalize();
    }

    Real spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Traverse the contact surface faces:
    // - calculate their discretization number n
    //   (largest number that results in a discretization no coarser than the initial spacing on each edge)
    // - generate barycentric coordinates for a uniform grid over the triangular face (load `bce_coords`)
    // - generate mesh and face association (load `bce_ids`)
    // - generate initial global BCE positions (load `bce`)
    unsigned int num_tri = (int)surface->GetTrianglesXYZ().size();
    for (unsigned int triID = 0; triID < num_tri; triID++) {
        const auto& tri = surface->GetTrianglesXYZ()[triID];

        const auto& P0 = tri->GetNode(0)->GetPos();  // vertex 0 position (absolute coordinates)
        const auto& P1 = tri->GetNode(1)->GetPos();  // vertex 1 position (absolute coordinates)
        const auto& P2 = tri->GetNode(2)->GetPos();  // vertex 2 position (absolute coordinates)

        const auto& V0 = tri->GetNode(0)->GetPosDt();  // vertex 0 velocity (absolute coordinates)
        const auto& V1 = tri->GetNode(1)->GetPosDt();  // vertex 1 velocity (absolute coordinates)
        const auto& V2 = tri->GetNode(2)->GetPosDt();  // vertex 2 velocity (absolute coordinates)

        auto normal = Vcross(P1 - P0, P2 - P1);  // triangle normal
        normal.Normalize();

        int n0 = (int)std::ceil((P2 - P1).Length() / spacing);  // required divisions on edge 0
        int n1 = (int)std::ceil((P0 - P2).Length() / spacing);  // required divisions on edge 1
        int n2 = (int)std::ceil((P1 - P0).Length() / spacing);  // required divisions on edge 2

        int n_median = max(min(n0, n1), min(max(n0, n1), n2));  // number of divisions on each edge (median)
        ////int n_max = std::max(n0, std::max(n1, n2));             // number of divisions on each edge (max)

        ////cout << "(" << n0 << " " << n1 << " " << n2 << ")";
        ////cout << "  Median : " << n_median << " Max : " << n_max << endl;

        int n = n_median;

        int m_start = 0;
        int m_end = 0;
        switch (pattern) {
            case BcePatternMesh2D::INWARD:
                m_start = -2 * (num_layers - 1);
                m_end = 0;
                remove_center = false;
                break;
            case BcePatternMesh2D::CENTERED:
                m_start = -(num_layers - 1);
                m_end = +(num_layers - 1);
                break;
            case BcePatternMesh2D::OUTWARD:
                m_start = 0;
                m_end = +2 * (num_layers - 1);
                remove_center = false;
                break;
        }

        for (int i = 0; i <= n; i++) {
            if (i == n && !tri->OwnsNode(0))  // triangle does not own vertex v0
                continue;
            if (i == 0 && !tri->OwnsEdge(1))  // triangle does not own edge v1-v2 = e1
                continue;

            for (int j = 0; j <= n - i; j++) {
                int k = n - i - j;
                auto lambda = ChVector3<>(i, j, k) / n;  // barycentric coordinates of BCE marker

                if (j == n && !tri->OwnsNode(1))  // triangle does not own vertex v1
                    continue;
                if (j == 0 && !tri->OwnsEdge(2))  // triangle does not own edge v2-v0 = e2
                    continue;

                if (k == n && !tri->OwnsNode(2))  // triangle does not own vertex v2
                    continue;
                if (k == 0 && !tri->OwnsEdge(0))  // triangle does not own edge v0-v1 = e0
                    continue;

                //// TODO RADU - add cubic interpolation (position and normal) if using nodal directions
                if (use_node_directions) {
                    //// TODO
                }

                auto P = lambda[0] * P0 + lambda[1] * P1 + lambda[2] * P2;  // absolute coordinates of BCE marker

                // Create layers in normal direction
                for (int m = m_start; m <= m_end; m += 2) {
                    if (remove_center && m == 0)
                        continue;
                    double z_val = m * spacing / 2;

                    bce.push_back(P + z_val * normal);
                    bce_coords.push_back({lambda[0], lambda[1], z_val});
                    bce_ids.push_back(ChVector3i(meshID, triID, m_num_flex2D_elements + triID));
                }
            }
        }
    }
}

#endif

//------------------------------------------------------------------------------

void ChFsiFluidSystemSPH::AddRigidBodyBce(const FsiSphBody& fsisph_body) {
    // Add BCE markers and load their local coordinates and body associations
    auto num_bce = fsisph_body.bce.size();
    for (size_t i = 0; i < num_bce; i++) {
        m_data_mgr->AddBceMarker(MarkerType::BCE_RIGID, ToReal3(fsisph_body.bce[i]), {0, 0, 0});
        m_data_mgr->rigid_BCEcoords_H.push_back(ToReal3(fsisph_body.bce_coords[i]));
        m_data_mgr->rigid_BCEsolids_H.push_back(fsisph_body.bce_ids[i]);
    }

    m_fsi_bodies_bce_num.push_back((int)num_bce);

    if (m_verbose) {
        cout << "Add BCE for rigid body" << endl;
        cout << "  Num. BCE markers: " << num_bce << endl;
    }
}

//// TODO - eliminate code duplication in the two versions of Initialize()

// Derive the domain-dependent grid quantities (periodic flags, cell sizes, grid
// dimensions, world origin, grid bounds) from the current computational domain
// limits in m_paramsH, and check that the domain is long enough for the neighbor
// search. Called during Initialize only: a post-initialization domain update goes
// through ApplyComputationalDomain, which accepts only a translation and keeps the
// grid derived here.
void ChFsiFluidSystemSPH::DeriveDomainGridQuantities() {
    m_paramsH->x_periodic = m_paramsH->bc_type.x == BCType::PERIODIC;
    m_paramsH->y_periodic = m_paramsH->bc_type.y == BCType::PERIODIC;
    m_paramsH->z_periodic = m_paramsH->bc_type.z == BCType::PERIODIC;

    // Reject an axis with too few neighbor-search cells. The neighbor search visits the cells at
    // offsets -1, 0, +1 around a particle's cell and wraps the cell index along a periodic axis, so a
    // periodic axis needs at least 3 cells: with 2, the cells at -1 and +1 are the same cell, with 1,
    // all three are, and the particles in a repeated cell are counted as neighbors more than once.
    // Any axis needs at least 1 cell. A cell is at least as long as the kernel support radius.
    auto check_num_cells = [](const char* axis, Real length, int num_cells, bool periodic, Real cell_size) {
        int min_cells = periodic ? 3 : 1;
        if (num_cells >= min_cells)
            return;
        auto cells = [](int n) { return std::to_string(n) + (n == 1 ? " cell" : " cells"); };
        std::ostringstream msg;
        msg << "The computational domain is too short along the " << (periodic ? "periodic " : "") << axis << " axis: its length " << length << " gives "
            << cells(std::max(num_cells, 0)) << " of the neighbor-search grid, but " << (periodic ? "a periodic axis" : "an axis") << " needs at least " << min_cells
            << ". Use a length of at least " << min_cells * cell_size << " (" << cells(min_cells) << " of size " << cell_size << ").";
        cerr << "ERROR: " << msg.str() << endl;
        throw std::runtime_error(msg.str());
    };

    // Set up subdomains for faster neighbor particle search. Each axis holds floor(L / (h_multiplier * h))
    // cells of its own size, so the cells tile every axis exactly, which a periodic axis requires: a last
    // cell shorter than the others would leave pairs across the periodic boundary outside each other's
    // 3 x 3 x 3 block of cells.
    m_paramsH->Apply_BC_U = false;
    m_paramsH->boxDims = m_paramsH->cMax - m_paramsH->cMin;
    m_paramsH->delta_pressure = mR3(0);
    Real3 length = m_paramsH->boxDims;
    Real support_radius = m_paramsH->h_multiplier * m_paramsH->h;
    int3 num_cells = mI3((int)floor(length.x / support_radius), (int)floor(length.y / support_radius), (int)floor(length.z / support_radius));
    check_num_cells("x", length.x, num_cells.x, m_paramsH->x_periodic, support_radius);
    check_num_cells("y", length.y, num_cells.y, m_paramsH->y_periodic, support_radius);
    check_num_cells("z", length.z, num_cells.z, m_paramsH->z_periodic, support_radius);
    m_paramsH->gridSize = num_cells;
    m_paramsH->worldOrigin = m_paramsH->cMin;
    m_paramsH->cellSize = mR3(length.x / num_cells.x, length.y / num_cells.y, length.z / num_cells.z);
    m_paramsH->binSize0 = m_paramsH->cellSize.x;

    // Precompute grid min and max bounds considering whether we have periodic boundaries or not
    m_paramsH->minBounds = make_int3(m_paramsH->x_periodic ? INT_MIN : 0, m_paramsH->y_periodic ? INT_MIN : 0, m_paramsH->z_periodic ? INT_MIN : 0);

    m_paramsH->maxBounds = make_int3(m_paramsH->x_periodic ? INT_MAX : m_paramsH->gridSize.x - 1, m_paramsH->y_periodic ? INT_MAX : m_paramsH->gridSize.y - 1,
                                     m_paramsH->z_periodic ? INT_MAX : m_paramsH->gridSize.z - 1);
}

// Apply a computational-domain update on an initialized system. Only a pure TRANSLATION
// of the domain is accepted: the per-axis extents must be unchanged (to within a relative
// tolerance that absorbs floating-point drift of translated bounds but is far below any
// real size change), because the neighbor-search grid dimensions, cell size, and BCE
// walls are fixed at Initialize. An accepted update touches only the origin-dependent
// quantities (cMin, cMax, worldOrigin, boxDims) - the size-derived grid quantities are
// deliberately NOT re-derived, so a legitimate translation can never be rejected (or
// altered) by floor()/rounding jitter - and uploads the parameters to all device
// translation units. A rejected update leaves the previous domain fully intact.
void ChFsiFluidSystemSPH::ApplyComputationalDomain(const ChAABB& computational_AABB) {
    Real3 new_cMin = ToReal3(computational_AABB.min);
    Real3 new_cMax = ToReal3(computational_AABB.max);
    Real3 old_ext = m_paramsH->cMax - m_paramsH->cMin;
    Real3 new_ext = new_cMax - new_cMin;

    const Real rtol = Real(1e-5);
    bool same_size = (std::abs(new_ext.x - old_ext.x) <= rtol * old_ext.x) &&  //
                     (std::abs(new_ext.y - old_ext.y) <= rtol * old_ext.y) &&  //
                     (std::abs(new_ext.z - old_ext.z) <= rtol * old_ext.z);
    if (!same_size)
        ChAssertAlways(!"post-initialization SetComputationalDomain supports pure translation only");

    m_paramsH->cMin = new_cMin;
    m_paramsH->cMax = new_cMax;
    m_paramsH->worldOrigin = new_cMin;
    m_paramsH->boxDims = new_cMax - new_cMin;

    CopyParametersToDevice(m_paramsH, m_data_mgr->countersH);
}

void ChFsiFluidSystemSPH::Initialize(const std::vector<FsiBodyState>& body_states) {
    assert(body_states.size() == m_bodies.size());

    // Process FSI solids - load BCE data to data manager
    // Note: counters must be regenerated, as they are used as offsets for global indices
    m_num_rigid_bodies = 0;
    m_num_flex1D_meshes = 0;
    m_num_flex2D_meshes = 0;
    m_num_flex1D_nodes = 0;
    m_num_flex1D_elements = 0;
    m_num_flex2D_nodes = 0;
    m_num_flex2D_elements = 0;

    for (const auto& b : m_bodies) {
        AddRigidBodyBce(b);
        m_num_rigid_bodies++;
    }

    // ----------------

    // Hack to still allow time step size specified through JSON files
    if (m_paramsH->dT < 0) {
        m_paramsH->dT = GetStepSize();
    } else {
        SetStepSize(m_paramsH->dT);
    }

    // Set kernel radius factor (based on kernel type)
    switch (m_paramsH->kernel_type) {
        case KernelType::QUADRATIC:
            m_paramsH->h_multiplier = 2;
            break;
        case KernelType::CUBIC_SPLINE:
            m_paramsH->h_multiplier = 2;
            break;
        case KernelType::QUINTIC_SPLINE:
            m_paramsH->h_multiplier = 3;
            break;
        case KernelType::WENDLAND:
            m_paramsH->h_multiplier = 2;
            break;
    }

    // Initialize SPH particle mass and number of neighbors
    {
        Real sum = 0;
        int count = 0;
        int IDX = 10;
        for (int i = -IDX; i <= IDX; i++) {
            for (int j = -IDX; j <= IDX; j++) {
                for (int k = -IDX; k <= IDX; k++) {
                    Real3 pos = mR3(i, j, k) * m_paramsH->d0;
                    Real W = W3h(m_paramsH->kernel_type, length(pos), m_paramsH->ooh);
                    sum += W;
                    if (W > 0)
                        count++;
                }
            }
        }
        m_paramsH->markerMass = m_paramsH->rho0 / sum;
        m_paramsH->num_neighbors = count;
    }

    if (m_paramsH->use_init_pressure) {
        size_t numParticles = m_data_mgr->sphMarkers_H->rhoPresMuH.size();
        for (int i = 0; i < numParticles; i++) {
            double z = m_data_mgr->sphMarkers_H->posRadH[i].z;
            double p = m_paramsH->rho0 * m_paramsH->gravity.z * (z - m_paramsH->pressure_height);
            m_data_mgr->sphMarkers_H->rhoPresMuH[i].y = p;
            if (m_paramsH->physics_problem == PhysicsProblem::CRM) {
                m_data_mgr->sphMarkers_H->tauXxYyZzH[i].x = -p;
                m_data_mgr->sphMarkers_H->tauXxYyZzH[i].y = -p;
                m_data_mgr->sphMarkers_H->tauXxYyZzH[i].z = -p;
            }
        }
    }

    // ----------------

    // This means boundaries have not been set - just use an approximate domain size with no periodic sides
    if (m_paramsH->use_default_limits) {
        m_paramsH->cMin = mR3(-2 * m_paramsH->boxDimX, -2 * m_paramsH->boxDimY, -2 * m_paramsH->boxDimZ) - 10 * mR3(m_paramsH->h);
        m_paramsH->cMax = mR3(+2 * m_paramsH->boxDimX, +2 * m_paramsH->boxDimY, +2 * m_paramsH->boxDimZ) + 10 * mR3(m_paramsH->h);
        m_paramsH->bc_type = BC_NONE;
    }

    DeriveDomainGridQuantities();

    // Update the speed of sound
    switch (m_paramsH->physics_problem) {
        case PhysicsProblem::CFD:
            m_paramsH->Cs = 10 * m_paramsH->v_Max;
            break;
        case PhysicsProblem::CRM:
            m_paramsH->Cs = sqrt(m_paramsH->K_bulk / m_paramsH->rho0);
            break;
    }

    // ----------------

    // Load solid active domains (AABBs expressed in local frames) and check if using active domains (at least one AABB not inverted).
    // If a solid active domain was not explicitly set use the default domain if it was provided.
    m_use_ad = m_use_default_ad;

    for (auto& aabb : m_ad_body) {
        if (aabb.IsInverted() && m_use_default_ad)
            aabb = m_ad_default;
        if (!aabb.IsInverted())
            m_use_ad = true;
    }

    // Initialize the data manager: set reference arrays and counters, cache solid active domains, and resize simulation arrays.
    // Indicate if the data manager should allocate space for holding FEA mesh direction vectors.
    m_data_mgr->Initialize(m_num_rigid_bodies,                                                 //
                           m_num_flex1D_meshes, m_num_flex1D_nodes, m_num_flex1D_elements,     //
                           m_num_flex2D_meshes, m_num_flex2D_nodes, m_num_flex2D_elements,     //
                           m_use_ad, m_ad_body, std::vector<ChAABB>(), std::vector<ChAABB>(),  //
                           NodeDirections::NONE);

    // Load the initial body and mesh node states
    ChDebugLog("load initial states");
    LoadSolidStates(body_states);

    // Create and initialize the BCE and SPH worker objects
    m_bce_mgr = chrono_types::make_unique<SphBceManager>(*m_data_mgr, NodeDirections::NONE, m_verbose, m_check_errors);
    m_fluid_dynamics = chrono_types::make_unique<SphFluidDynamics>(*m_data_mgr, m_verbose, m_check_errors);
    m_bce_mgr->Initialize(m_fsi_bodies_bce_num);
    m_fluid_dynamics->Initialize();

    // If active domains are not used then don't overly resize the arrays
    if (!m_use_ad) {
        m_data_mgr->SetGrowthFactor(1.0f);
    }

    // ----------------

    // Check if GPU is available and initialize GPU device information
    int device;
    gpuGetDevice(&device);
    gpuCheckError();
    m_data_mgr->gpuDeviceInfo->deviceID = device;
    gpuGetDeviceProperties(&m_data_mgr->gpuDeviceInfo->deviceProp, m_data_mgr->gpuDeviceInfo->deviceID);
    gpuCheckError();

    if (m_verbose) {
        PrintDeviceProperties(m_data_mgr->gpuDeviceInfo->deviceProp);
        PrintParams(*m_paramsH, *m_data_mgr->countersH);
        PrintRefArrays(m_data_mgr->referenceArray, m_data_mgr->referenceArray_FEA);
    }

    CheckSPHParameters();

    // Mark the fluid system as initialized.
    m_is_initialized = true;
}

#ifdef CHRONO_FEA

void ChFsiFluidSystemSPH::Initialize(const std::vector<FsiBodyState>& body_states, const std::vector<FsiMeshState>& mesh1D_states, const std::vector<FsiMeshState>& mesh2D_states) {
    assert(body_states.size() == m_bodies.size());
    assert(mesh1D_states.size() == m_meshes1D.size());
    assert(mesh2D_states.size() == m_meshes2D.size());

    // Process FSI solids - load BCE data to data manager
    // Note: counters must be regenerated, as they are used as offsets for global indices
    m_num_rigid_bodies = 0;
    m_num_flex1D_meshes = 0;
    m_num_flex2D_meshes = 0;
    m_num_flex1D_nodes = 0;
    m_num_flex1D_elements = 0;
    m_num_flex2D_nodes = 0;
    m_num_flex2D_elements = 0;

    for (const auto& b : m_bodies) {
        AddRigidBodyBce(b);
        m_num_rigid_bodies++;
    }

    for (const auto& m : m_meshes1D) {
        AddFeaMesh1DBce(m);
        m_num_flex1D_meshes++;
        m_num_flex1D_nodes += m.fsi_mesh->GetNumNodes();
        m_num_flex1D_elements += m.fsi_mesh->GetNumElements();
    }

    for (const auto& m : m_meshes2D) {
        AddFeaMesh2DBce(m);
        m_num_flex2D_meshes++;
        m_num_flex2D_nodes += m.fsi_mesh->GetNumNodes();
        m_num_flex2D_elements += m.fsi_mesh->GetNumElements();
    }

    // ----------------

    // Hack to still allow time step size specified through JSON files
    if (m_paramsH->dT < 0) {
        m_paramsH->dT = GetStepSize();
    } else {
        SetStepSize(m_paramsH->dT);
    }

    // Set kernel radius factor (based on kernel type)
    switch (m_paramsH->kernel_type) {
        case KernelType::QUADRATIC:
            m_paramsH->h_multiplier = 2;
            break;
        case KernelType::CUBIC_SPLINE:
            m_paramsH->h_multiplier = 2;
            break;
        case KernelType::QUINTIC_SPLINE:
            m_paramsH->h_multiplier = 3;
            break;
        case KernelType::WENDLAND:
            m_paramsH->h_multiplier = 2;
            break;
    }

    // Initialize SPH particle mass and number of neighbors
    {
        Real sum = 0;
        int count = 0;
        int IDX = 10;
        for (int i = -IDX; i <= IDX; i++) {
            for (int j = -IDX; j <= IDX; j++) {
                for (int k = -IDX; k <= IDX; k++) {
                    Real3 pos = mR3(i, j, k) * m_paramsH->d0;
                    Real W = W3h(m_paramsH->kernel_type, length(pos), m_paramsH->ooh);
                    sum += W;
                    if (W > 0)
                        count++;
                }
            }
        }
        m_paramsH->markerMass = m_paramsH->rho0 / sum;
        m_paramsH->num_neighbors = count;
    }

    if (m_paramsH->use_init_pressure) {
        size_t numParticles = m_data_mgr->sphMarkers_H->rhoPresMuH.size();
        for (int i = 0; i < numParticles; i++) {
            double z = m_data_mgr->sphMarkers_H->posRadH[i].z;
            double p = m_paramsH->rho0 * m_paramsH->gravity.z * (z - m_paramsH->pressure_height);
            m_data_mgr->sphMarkers_H->rhoPresMuH[i].y = p;
            if (m_paramsH->physics_problem == PhysicsProblem::CRM) {
                m_data_mgr->sphMarkers_H->tauXxYyZzH[i].x = -p;
                m_data_mgr->sphMarkers_H->tauXxYyZzH[i].y = -p;
                m_data_mgr->sphMarkers_H->tauXxYyZzH[i].z = -p;
            }
        }
    }

    // ----------------

    // This means boundaries have not been set - just use an approximate domain size with no periodic sides
    if (m_paramsH->use_default_limits) {
        m_paramsH->cMin = mR3(-2 * m_paramsH->boxDimX, -2 * m_paramsH->boxDimY, -2 * m_paramsH->boxDimZ) - 10 * mR3(m_paramsH->h);
        m_paramsH->cMax = mR3(+2 * m_paramsH->boxDimX, +2 * m_paramsH->boxDimY, +2 * m_paramsH->boxDimZ) + 10 * mR3(m_paramsH->h);
        m_paramsH->bc_type = BC_NONE;
    }

    DeriveDomainGridQuantities();

    // Update the speed of sound
    switch (m_paramsH->physics_problem) {
        case PhysicsProblem::CFD:
            m_paramsH->Cs = 10 * m_paramsH->v_Max;
            break;
        case PhysicsProblem::CRM:
            m_paramsH->Cs = sqrt(m_paramsH->K_bulk / m_paramsH->rho0);
            break;
    }

    // ----------------

    // Hack to prevent bringing in Chrono core headers in GPU code
    // Copy from one enum class (NodeDirectionsMode) to another (NodeDirections)
    NodeDirections node_directions_mode = NodeDirections::NONE;
    switch (m_node_directions_mode) {
        case NodeDirectionsMode::NONE:
            node_directions_mode = NodeDirections::NONE;
            break;
        case NodeDirectionsMode::AVERAGE:
            node_directions_mode = NodeDirections::AVERAGE;
            break;
        case NodeDirectionsMode::EXACT:
            node_directions_mode = NodeDirections::EXACT;
            break;
    }

    // Load solid active domains (AABBs expressed in local frames) and check if using active domains (at least one AABB not inverted).
    // If a default active domain was specified, use it for any solid that has an inverted active domain AABB.
    m_use_ad = m_use_default_ad;

    for (auto& aabb : m_ad_body) {
        if (aabb.IsInverted() && m_use_default_ad)
            aabb = m_ad_default;
        if (!aabb.IsInverted())
            m_use_ad = true;
    }

    std::vector<ChAABB> ad_node1D(m_num_flex1D_nodes, ChAABB());
    size_t in1 = 0;
    for (size_t i = 0; i < m_num_flex1D_meshes; i++) {
        ChAABB aabb = m_ad_mesh1D[i];
        if (aabb.IsInverted() && m_use_default_ad)
            aabb = m_ad_default;
        if (!aabb.IsInverted())
            m_use_ad = true;
        for (unsigned int j = 0; j < m_meshes1D[i].fsi_mesh->GetNumNodes(); j++)
            ad_node1D[in1++] = aabb;
    }

    std::vector<ChAABB> ad_node2D(m_num_flex2D_nodes, ChAABB());
    size_t in2 = 0;
    for (size_t i = 0; i < m_num_flex2D_meshes; i++) {
        ChAABB aabb = m_ad_mesh2D[i];
        if (aabb.IsInverted() && m_use_default_ad)
            aabb = m_ad_default;
        if (!aabb.IsInverted())
            m_use_ad = true;
        for (unsigned int j = 0; j < m_meshes2D[i].fsi_mesh->GetNumNodes(); j++)
            ad_node2D[in2++] = aabb;
    }

    // If active domains are not used then don't overly resize the arrays
    if (!m_use_ad)
        m_data_mgr->SetGrowthFactor(1.0f);

    // Initialize the data manager: set reference arrays and counters, cache solid active domains, and resize simulation arrays.
    // Indicate if the data manager should allocate space for holding FEA mesh direction vectors.
    m_data_mgr->Initialize(m_num_rigid_bodies,                                              //
                           m_num_flex1D_meshes, m_num_flex1D_nodes, m_num_flex1D_elements,  //
                           m_num_flex2D_meshes, m_num_flex2D_nodes, m_num_flex2D_elements,  //
                           m_use_ad, m_ad_body, ad_node1D, ad_node2D,                       //
                           node_directions_mode);

    // Load the initial body and mesh node states
    ChDebugLog("load initial states");
    LoadSolidStates(body_states, mesh1D_states, mesh2D_states);

    // Create and initialize the BCE and SPH worker objects
    m_bce_mgr = chrono_types::make_unique<SphBceManager>(*m_data_mgr, node_directions_mode, m_verbose, m_check_errors);
    m_fluid_dynamics = chrono_types::make_unique<SphFluidDynamics>(*m_data_mgr, m_verbose, m_check_errors);
    m_bce_mgr->Initialize(m_fsi_bodies_bce_num);
    m_fluid_dynamics->Initialize();

    // ----------------

    // Check if GPU is available and initialize GPU device information
    int device;
    gpuGetDevice(&device);
    gpuCheckError();
    m_data_mgr->gpuDeviceInfo->deviceID = device;
    gpuGetDeviceProperties(&m_data_mgr->gpuDeviceInfo->deviceProp, m_data_mgr->gpuDeviceInfo->deviceID);
    gpuCheckError();

    if (m_verbose) {
        PrintDeviceProperties(m_data_mgr->gpuDeviceInfo->deviceProp);
        PrintParams(*m_paramsH, *m_data_mgr->countersH);
        PrintRefArrays(m_data_mgr->referenceArray, m_data_mgr->referenceArray_FEA);
    }

    CheckSPHParameters();

    // Mark the fluid system as initialized.
    m_is_initialized = true;
}

void ChFsiFluidSystemSPH::AddFeaMesh1DBce(const FsiSphMesh1D& fsisph_mesh) {
    const auto& fsi_mesh = fsisph_mesh.fsi_mesh;

    // Load index-based mesh connectivity (append to global list of 1-D flex segments)
    for (const auto& seg : fsi_mesh->contact_surface->GetSegmentsXYZ()) {
        auto node0_index = m_num_flex1D_nodes + fsi_mesh->ptr2ind_map.at(seg->GetNode(0));
        auto node1_index = m_num_flex1D_nodes + fsi_mesh->ptr2ind_map.at(seg->GetNode(1));
        m_data_mgr->flex1D_Nodes_H.push_back(mI2(node0_index, node1_index));
        m_data_mgr->flex1D_Normals_H.push_back(ToReal3(GetSegmentNormal(seg->GetNode(0)->GetPos(), seg->GetNode(1)->GetPos())));
    }

    // Add BCE markers and load their local coordinates and mesh associations
    auto num_bce = fsisph_mesh.bce.size();
    for (size_t i = 0; i < num_bce; i++) {
        m_data_mgr->AddBceMarker(MarkerType::BCE_FLEX1D, ToReal3(fsisph_mesh.bce[i]), {0, 0, 0});
        m_data_mgr->flex1D_BCEcoords_H.push_back(ToReal3(fsisph_mesh.bce_coords[i]));
        m_data_mgr->flex1D_BCEsolids_H.push_back(ToUint3(fsisph_mesh.bce_ids[i]));
    }

    if (m_verbose) {
        cout << "Add BCE for 1D mesh" << endl;
        cout << "  Num. nodes:       " << fsi_mesh->GetNumNodes() << endl;
        cout << "  Num. segments:    " << fsi_mesh->GetNumElements() << endl;
        cout << "  Num. BCE markers: " << num_bce << endl;
    }
}

void ChFsiFluidSystemSPH::AddFeaMesh2DBce(const FsiSphMesh2D& fsisph_mesh) {
    const auto& fsi_mesh = fsisph_mesh.fsi_mesh;

    // Load index-based mesh connectivity (append to global list of 2-D flex faces)
    for (const auto& tri : fsi_mesh->contact_surface->GetTrianglesXYZ()) {
        auto node0_index = m_num_flex2D_nodes + fsi_mesh->ptr2ind_map.at(tri->GetNode(0));
        auto node1_index = m_num_flex2D_nodes + fsi_mesh->ptr2ind_map.at(tri->GetNode(1));
        auto node2_index = m_num_flex2D_nodes + fsi_mesh->ptr2ind_map.at(tri->GetNode(2));
        m_data_mgr->flex2D_Nodes_H.push_back(mI3(node0_index, node1_index, node2_index));
    }

    // Add BCE markers and load their local coordinates and mesh associations
    auto num_bce = fsisph_mesh.bce.size();
    for (size_t i = 0; i < num_bce; i++) {
        m_data_mgr->AddBceMarker(MarkerType::BCE_FLEX2D, ToReal3(fsisph_mesh.bce[i]), {0, 0, 0});
        m_data_mgr->flex2D_BCEcoords_H.push_back(ToReal3(fsisph_mesh.bce_coords[i]));
        m_data_mgr->flex2D_BCEsolids_H.push_back(ToUint3(fsisph_mesh.bce_ids[i]));
    }

    if (m_verbose) {
        cout << "Add BCE for 2D mesh" << endl;
        cout << "  Num. nodes:       " << fsi_mesh->GetNumNodes() << endl;
        cout << "  Num. faces:       " << fsi_mesh->GetNumElements() << endl;
        cout << "  Num. BCE markers: " << num_bce << endl;
    }
}
#endif

//------------------------------------------------------------------------------
double ChFsiFluidSystemSPH::GetCurrentStepSize() {
    // Variable time step requires the state from the previous time step.
    // Thus, it cannot directly be used in the first time step.
    if (m_paramsH->use_variable_time_step && m_frame != 0) {
        return m_fluid_dynamics->computeTimeStep();
    } else {
        return GetStepSize();
    }
}

void ChFsiFluidSystemSPH::PrintStats() const {
    QuantityLogger::GetInstance().PrintStats();
}

void ChFsiFluidSystemSPH::PrintTimeSteps(const std::string& path) const {
    std::vector<std::string> quantities = {"time_step", "min_courant_viscous_time_step", "min_acceleration_time_step"};
    QuantityLogger::GetInstance().WriteQuantityValuesToFile(path, quantities);
}

void ChFsiFluidSystemSPH::OnDoStepDynamics(double time, double step) {
    SynchronizeCopyStream();
    // Update particle activity
    m_fluid_dynamics->UpdateActivity(m_data_mgr->sphMarkers_D, time);

    // Perform proximity search
    bool proximity_search = m_frame % m_paramsH->num_proximity_search_steps == 0 || m_force_proximity_search;
    if (proximity_search) {
        // Resize arrays
        bool resize_arrays = m_fluid_dynamics->CheckActivityArrayResize();
        if (m_frame == 0 || resize_arrays) {
            m_data_mgr->ResizeArrays(m_data_mgr->countersH->numExtendedParticles);
        }
        m_fluid_dynamics->ProximitySearch();
    } else {
        // On a step without a proximity search the sorted arrays are not rebuilt from the original
        // ones, so the solid BCE markers keep the velocity slot the previous step's boundary-condition
        // kernel overwrote (CrmAdamiBC and CfdAdamiBC read the wall velocity from sortedVelMasD and
        // write the extrapolated ghost velocity back into the same slot). Refresh the solid marker
        // state from the current solid poses so the kernel reads a wall velocity, not its own output.
        // Each update returns at once when there are no solids of its kind.
        m_bce_mgr->UpdateBodyMarkerState();
        m_bce_mgr->UpdateMeshMarker1DState();
        m_bce_mgr->UpdateMeshMarker2DState();
    }

    // Zero-out step data (derivatives and intermediate vectors)
    m_data_mgr->ResetData();

    // Calculate current solid BCE particle accelerations
    m_bce_mgr->updateBCEAcc();

    // Advance fluid particle states from `time` to `time+step`
    m_fluid_dynamics->DoStepDynamics(m_data_mgr->sortedSphMarkers2_D, time, step, m_paramsH->integration_scheme);

    m_fluid_dynamics->CopySortedToOriginal(MarkerGroupImpl::NON_SOLID, m_data_mgr->sortedSphMarkers2_D, m_data_mgr->sphMarkers_D);

    ChDebugLog("GPU Memory usage: " << m_data_mgr->GetCurrentGPUMemoryUsage() / 1024.0 / 1024.0 << " MB");

    // Reset flag for forcing a proximity search
    m_force_proximity_search = false;
}

void ChFsiFluidSystemSPH::OnExchangeSolidForces() {
    m_bce_mgr->CalcRigidBodyForces();
    m_bce_mgr->CalcFeaMesh1DForces();
    m_bce_mgr->CalcFeaMesh2DForces();
}

void ChFsiFluidSystemSPH::OnExchangeSolidStates() {
    if (m_num_rigid_bodies == 0 && m_num_flex1D_meshes == 0 && m_num_flex2D_meshes == 0)
        return;

    m_bce_mgr->UpdateBodyMarkerState();
    m_bce_mgr->UpdateMeshMarker1DState();
    m_bce_mgr->UpdateMeshMarker2DState();

    m_fluid_dynamics->CopySortedToOriginal(MarkerGroupImpl::SOLID, m_data_mgr->sortedSphMarkers2_D, m_data_mgr->sphMarkers_D);
}

void ChFsiFluidSystemSPH::SynchronizeCopyStream() const {
    m_fluid_dynamics->SynchronizeCopyStream();
}

//------------------------------------------------------------------------------

void ChFsiFluidSystemSPH::WriteParticleFile(const std::string& filename) const {
    writeParticleFileCSV(filename, *m_data_mgr);
}

void ChFsiFluidSystemSPH::SaveParticleData(const std::string& dir) const {
    SynchronizeCopyStream();
    switch (m_paramsH->physics_problem) {
        case PhysicsProblem::CFD:
            saveParticleDataCFD(dir, m_output_level, *m_data_mgr);
            break;
        case PhysicsProblem::CRM:
            saveParticleDataCRM(dir, m_output_level, *m_data_mgr);
            break;
    }
}

void ChFsiFluidSystemSPH::SaveSolidData(const std::string& dir, double time) const {
    SynchronizeCopyStream();
    saveSolidData(dir, time, *m_data_mgr);
}

//------------------------------------------------------------------------------

void ChFsiFluidSystemSPH::AddSPHParticle(const ChVector3d& pos, std::shared_ptr<ParticlePropertiesCallback> props_cb) {
    props_cb->set(*this, pos);
    AddSPHParticle(pos, props_cb->rho0, props_cb->p0, props_cb->mu0, props_cb->v0, props_cb->tau_diag, props_cb->tau_offdiag, props_cb->consolidation_pressure);
}

void ChFsiFluidSystemSPH::AddSPHParticle(const ChVector3d& pos,
                                         const ChVector3d& vel,
                                         const ChVector3d& tau_diag,
                                         const ChVector3d& tau_offdiag,
                                         const double consolidation_pressure) {
    AddSPHParticle(pos, m_paramsH->rho0, m_paramsH->base_pressure, m_paramsH->mu0, vel, tau_diag, tau_offdiag, consolidation_pressure);
}

void ChFsiFluidSystemSPH::AddSPHParticle(const ChVector3d& pos,
                                         double density,
                                         double pressure,
                                         double viscosity,
                                         const ChVector3d& vel,
                                         const ChVector3d& tau_diag,
                                         const ChVector3d& tau_offdiag,
                                         const double consolidation_pressure) {
    // Consolidation pressure is only used in the MCC rheology model.
    // At q = 0 the modified Cam-Clay yield ellipse meets the p axis at `consolidation_pressure`,
    // so an admissible initial state needs consolidation_pressure >= pressure.
    if (m_paramsH->physics_problem == PhysicsProblem::CRM && m_paramsH->rheology_model_crm == RheologyCRM::MCC)
        ChAssertAlways(pressure > 0 && consolidation_pressure >= pressure);

    m_data_mgr->AddSphParticle(ToReal3(pos), density, pressure, viscosity, ToReal3(vel), ToReal3(tau_diag), ToReal3(tau_offdiag), consolidation_pressure);
}

void ChFsiFluidSystemSPH::AddBoxSPH(const ChVector3d& boxCenter, const ChVector3d& boxHalfDim, std::shared_ptr<ParticlePropertiesCallback> params_cb) {
    if (!params_cb)
        params_cb = chrono_types::make_shared<ParticlePropertiesCallback>();

    // Use a Chrono sampler to create a set of points and add SPH particles at each one of them
    utils::ChGridSampler<> sampler(m_paramsH->d0);
    std::vector<ChVector3d> points = sampler.SampleBox(boxCenter, boxHalfDim);
    for (const auto& p : points)
        AddSPHParticle(p, params_cb);
}

//------------------------------------------------------------------------------

void ChFsiFluidSystemSPH::AddBCEBoundary(const std::vector<ChVector3d>& points, const ChFramed& frame) {
    for (const auto& p : points)
        m_data_mgr->AddBceMarker(MarkerType::BCE_WALL, ToReal3(frame.TransformPointLocalToParent(p)), {0, 0, 0});
}

//------------------------------------------------------------------------------

const Real pi = Real(CH_PI);

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsPlate(const ChVector2d& size) const {
    std::vector<ChVector3d> bce;

    Real spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Calculate actual spacing in x-y directions
    ChVector2d hsize = size / 2;
    int2 np = {(int)std::round(hsize.x() / spacing), (int)std::round(hsize.y() / spacing)};
    ChVector2d delta = {hsize.x() / np.x, hsize.y() / np.y};

    for (int il = 0; il < num_layers; il++) {
        for (int ix = -np.x; ix <= np.x; ix++) {
            for (int iy = -np.y; iy <= np.y; iy++) {
                bce.push_back({ix * delta.x(), iy * delta.y(), -il * spacing});
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsBoxContainer(const ChVector3d& size, const ChVector3i& faces) const {
    std::vector<ChVector3d> bce;

    Real spacing = m_paramsH->d0;
    Real buffer = 2 * (m_paramsH->num_bce_layers - 1) * spacing;

    ChVector3d hsize = size / 2;

    ChVector3d xn(-hsize.x(), 0, 0);
    ChVector3d xp(+hsize.x(), 0, 0);
    ChVector3d yn(0, -hsize.y(), 0);
    ChVector3d yp(0, +hsize.y(), 0);
    ChVector3d zn(0, 0, -hsize.z());
    ChVector3d zp(0, 0, +hsize.z());

    // Z- wall
    if (faces.z() == -1 || faces.z() == 2) {
        auto bce1 = CreatePointsPlate({size.x(), size.y()});
        ChFramed X(zn, QUNIT);
        std::transform(bce1.begin(), bce1.end(), std::back_inserter(bce), [&X](ChVector3d& v) { return X * v; });
    }

    // Z+ wall
    if (faces.z() == +1 || faces.z() == 2) {
        auto bce1 = CreatePointsPlate({size.x(), size.y()});
        ChFramed X(zp, QuatFromAngleX(CH_PI));
        std::transform(bce1.begin(), bce1.end(), std::back_inserter(bce), [&X](ChVector3d& v) { return X * v; });
    }

    // X- wall
    if (faces.x() == -1 || faces.x() == 2) {
        auto bce1 = CreatePointsPlate({size.z() + buffer, size.y()});
        ChFramed X(xn, QuatFromAngleY(+CH_PI_2));
        std::transform(bce1.begin(), bce1.end(), std::back_inserter(bce), [&X](ChVector3d& v) { return X * v; });
    }

    // X+ wall
    if (faces.x() == +1 || faces.x() == 2) {
        auto bce1 = CreatePointsPlate({size.z() + buffer, size.y()});
        ChFramed X(xp, QuatFromAngleY(-CH_PI_2));
        std::transform(bce1.begin(), bce1.end(), std::back_inserter(bce), [&X](ChVector3d& v) { return X * v; });
    }

    // Y- wall
    if (faces.y() == -1 || faces.y() == 2) {
        auto bce1 = CreatePointsPlate({size.x() + buffer, size.z() + buffer});
        ChFramed X(yn, QuatFromAngleX(-CH_PI_2));
        std::transform(bce1.begin(), bce1.end(), std::back_inserter(bce), [&X](ChVector3d& v) { return X * v; });
    }

    // Y+ wall
    if (faces.y() == +1 || faces.y() == 2) {
        auto bce1 = CreatePointsPlate({size.x() + buffer, size.z() + buffer});
        ChFramed X(yp, QuatFromAngleX(+CH_PI_2));
        std::transform(bce1.begin(), bce1.end(), std::back_inserter(bce), [&X](ChVector3d& v) { return X * v; });
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsBoxInterior(const ChVector3d& size) const {
    std::vector<ChVector3d> bce;

    Real spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Decide if any direction is small enough to be filled
    ChVector3<int> np(1 + (int)std::round(size.x() / spacing),  //
                      1 + (int)std::round(size.y() / spacing),  //
                      1 + (int)std::round(size.z() / spacing));
    bool fill = np[0] <= 2 * num_layers || np[1] <= 2 * num_layers || np[2] <= 2 * num_layers;

    // Adjust spacing in each direction
    ChVector3d delta(np.x() > 1 ? size.x() / (np.x() - 1) : 0,  //
                     np.y() > 1 ? size.y() / (np.y() - 1) : 0,  //
                     np.z() > 1 ? size.z() / (np.z() - 1) : 0   //
    );

    // If any direction must be filled, the box must be filled
    if (fill) {
        for (int ix = 0; ix < np.x(); ix++) {
            double x = -size.x() / 2 + ix * delta.x();
            for (int iy = 0; iy < np.y(); iy++) {
                double y = -size.y() / 2 + iy * delta.y();
                for (int iz = 0; iz < np.z(); iz++) {
                    double z = -size.z() / 2 + iz * delta.z();
                    bce.push_back({x, y, z});
                }
            }
        }
        return bce;
    }

    // Create interior BCE layers
    for (int il = 0; il < num_layers; il++) {
        // x faces
        double xm = -size.x() / 2 + il * delta.x();
        double xp = +size.x() / 2 - il * delta.x();
        for (int iy = 0; iy < np.y(); iy++) {
            double y = -size.y() / 2 + iy * delta.y();
            for (int iz = 0; iz < np.z(); iz++) {
                double z = -size.z() / 2 + iz * delta.z();
                bce.push_back({xm, y, z});
                bce.push_back({xp, y, z});
            }
        }

        // y faces
        double ym = -size.y() / 2 + il * delta.y();
        double yp = +size.y() / 2 - il * delta.y();
        for (int iz = 0; iz < np.z(); iz++) {
            double z = -size.z() / 2 + iz * delta.z();
            for (int ix = 0; ix < np.x(); ix++) {
                double x = -size.x() / 2 + ix * delta.x();
                bce.push_back({x, ym, z});
                bce.push_back({x, yp, z});
            }
        }

        // z faces
        double zm = -size.z() / 2 + il * delta.z();
        double zp = +size.z() / 2 - il * delta.z();
        for (int ix = 0; ix < np.x(); ix++) {
            double x = -size.x() / 2 + ix * delta.x();
            for (int iy = 0; iy < np.y(); iy++) {
                double y = -size.y() / 2 + iy * delta.y();
                bce.push_back({x, y, zm});
                bce.push_back({x, y, zp});
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsBoxExterior(const ChVector3d& size) const {
    std::vector<ChVector3d> bce;

    Real spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Adjust spacing in each direction
    ChVector3i np(1 + (int)std::round(size.x() / spacing),  //
                  1 + (int)std::round(size.y() / spacing),  //
                  1 + (int)std::round(size.z() / spacing));
    ChVector3d delta(size.x() / (np.x() - 1), size.y() / (np.y() - 1), size.z() / (np.z() - 1));

    // Inflate box
    ChVector3i Np = np + ChVector3i(2 * (num_layers - 1));
    ChVector3d Size = size + 2.0 * (num_layers - 1.0) * delta;

    // Create exterior BCE layers
    for (int il = 0; il < num_layers; il++) {
        // x faces
        double xm = -Size.x() / 2 + il * delta.x();
        double xp = +Size.x() / 2 - il * delta.x();
        for (int iy = 0; iy < Np.y(); iy++) {
            double y = -Size.y() / 2 + iy * delta.y();
            for (int iz = 0; iz < Np.z(); iz++) {
                double z = -Size.z() / 2 + iz * delta.z();
                bce.push_back({xm, y, z});
                bce.push_back({xp, y, z});
            }
        }

        // y faces
        double ym = -Size.y() / 2 + il * delta.y();
        double yp = +Size.y() / 2 - il * delta.y();
        for (int iz = 0; iz < Np.z(); iz++) {
            double z = -Size.z() / 2 + iz * delta.z();
            for (int ix = 0; ix < np.x(); ix++) {
                double x = -size.x() / 2 + ix * delta.x();
                bce.push_back({x, ym, z});
                bce.push_back({x, yp, z});
            }
        }

        // z faces
        double zm = -Size.z() / 2 + il * delta.z();
        double zp = +Size.z() / 2 - il * delta.z();
        for (int ix = 0; ix < np.x(); ix++) {
            double x = -size.x() / 2 + ix * delta.x();
            for (int iy = 0; iy < np.y(); iy++) {
                double y = -size.y() / 2 + iy * delta.y();
                bce.push_back({x, y, zm});
                bce.push_back({x, y, zp});
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsSphereInterior(double radius, bool polar) const {
    std::vector<ChVector3d> bce;

    double spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Radial direction (num divisions and adjusted spacing)
    int np_r = (int)std::round(radius / spacing);
    double delta_r = (np_r == 0) ? 0.0 : radius / np_r;

    // If the radius is too small, fill the entire sphere
    bool fill = (np_r <= num_layers - 1);

    // Use polar coordinates
    if (polar) {
        double rad_in = std::max(radius - (num_layers - 1) * spacing, 0.0);
        if (fill)
            rad_in = 0;
        np_r = (int)std::round((radius - rad_in) / spacing);
        delta_r = (np_r == 0) ? 0.0 : (radius - rad_in) / np_r;

        for (int ir = 0; ir <= np_r; ir++) {
            double r = rad_in + ir * delta_r;
            int np_phi = std::max((int)std::round(CH_PI * r / spacing) - 1, 1);
            double delta_phi = CH_PI / np_phi;
            for (int ip = 0; ip < np_phi; ip++) {
                double phi = ip * delta_phi;
                double cphi = std::cos(phi);
                double sphi = std::sin(phi);
                double x = r * sphi;
                double y = r * sphi;
                double z = r * cphi;
                int np_th = std::max((int)std::round(CH_2PI * r * sphi / spacing) - 1, 1);
                double delta_th = (np_th > 0) ? CH_2PI / np_th : 1;
                for (int it = 0; it < np_th; it++) {
                    double theta = it * delta_th;
                    bce.push_back({x * std::cos(theta), y * std::sin(theta), z});
                }
            }
        }

        return bce;
    }

    // Use a Cartesian grid and accept/reject points
    int np = (int)std::round(radius / spacing);
    double delta = radius / np;

    for (int iz = 0; iz <= np; iz++) {
        double z = iz * delta;
        double rz_max = std::sqrt(radius * radius - z * z);
        double rz_min = std::max(rz_max - num_layers * delta, 0.0);
        if (iz >= np - num_layers)
            rz_min = 0;
        double rz_min2 = rz_min * rz_min;
        double rz_max2 = rz_max * rz_max;
        int nq = (int)std::round(rz_max / spacing);
        for (int ix = -nq; ix <= nq; ix++) {
            double x = ix * delta;
            for (int iy = -nq; iy <= nq; iy++) {
                double y = iy * delta;
                double r2 = x * x + y * y;
                if (r2 >= rz_min2 && r2 <= rz_max2) {
                    bce.push_back({x, y, +z});
                    bce.push_back({x, y, -z});
                }
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsSphereExterior(double radius, bool polar) const {
    std::vector<ChVector3d> bce;

    double spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Use polar coordinates
    if (polar) {
        for (int ir = 0; ir < num_layers; ir++) {
            double r = radius + ir * spacing;
            int np_phi = (int)std::round(pi * r / spacing);
            double delta_phi = pi / np_phi;
            for (int ip = 0; ip < np_phi; ip++) {
                double phi = ip * delta_phi;
                double cphi = std::cos(phi);
                double sphi = std::sin(phi);
                double x = r * sphi;
                double y = r * sphi;
                double z = r * cphi;
                int np_th = (int)std::round(2 * pi * r * sphi / spacing);
                double delta_th = (np_th > 0) ? (2 * pi) / np_th : 1;
                for (int it = 0; it < np_th; it++) {
                    double theta = it * delta_th;
                    bce.push_back({x * std::cos(theta), y * std::sin(theta), z});
                }
            }
        }

        return bce;
    }

    // Inflate sphere and accept/reject points on a Cartesian grid
    int np = (int)std::round(radius / spacing);
    double delta = radius / np;
    np += num_layers;
    radius += num_layers * delta;

    for (int iz = 0; iz <= np; iz++) {
        double z = iz * delta;
        double rz_max = std::sqrt(radius * radius - z * z);
        double rz_min = std::max(rz_max - num_layers * delta, 0.0);
        if (iz >= np - num_layers)
            rz_min = 0;
        double rz_min2 = rz_min * rz_min;
        double rz_max2 = radius * radius - z * z;
        for (int ix = -np; ix <= np; ix++) {
            double x = ix * delta;
            for (int iy = -np; iy <= np; iy++) {
                double y = iy * delta;
                double r2 = x * x + y * y;
                if (r2 >= rz_min2 && r2 <= rz_max2) {
                    bce.push_back({x, y, +z});
                    bce.push_back({x, y, -z});
                }
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsCylinderInterior(double rad, double height, bool polar) const {
    std::vector<ChVector3d> bce;

    double spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Radial direction (num divisions and adjusted spacing)
    int np_r = (int)std::round(rad / spacing);
    double delta_r = (np_r == 0) ? 0.0 : rad / np_r;

    // Axial direction (num divisions and adjusted spacing)
    int np_h = (int)std::round(height / spacing);
    double delta_h = height / np_h;

    // If the radius or height are too small, fill the entire cylinder
    bool fill = (np_r <= num_layers - 1) || (np_h <= 2 * num_layers - 1);

    // Use polar coordinates
    if (polar) {
        double rad_min = std::max(rad - (num_layers - 1) * spacing, 0.0);
        if (fill)
            rad_min = 0;
        np_r = (int)std::round((rad - rad_min) / spacing);
        delta_r = (np_r == 0) ? 0.0 : (rad - rad_min) / np_r;

        for (int ir = 0; ir <= np_r; ir++) {
            double r = rad_min + ir * delta_r;
            int np_th = std::max((int)std::round(CH_2PI * r / spacing) - 1, 1);
            double delta_th = CH_2PI / np_th;
            for (int it = 0; it < np_th; it++) {
                double theta = it * delta_th;
                double x = r * cos(theta);
                double y = r * sin(theta);
                for (int iz = 0; iz <= np_h; iz++) {
                    double z = -height / 2 + iz * delta_h;
                    bce.push_back({x, y, z});
                }
            }
        }

        // Add cylinder caps (unless already filled)
        if (!fill) {
            np_r = (int)std::round(rad_min / spacing);
            delta_r = (np_r == 0) ? 0.0 : rad_min / np_r;

            for (int ir = 0; ir < np_r; ir++) {
                double r = ir * delta_r;
                int np_th = std::max((int)std::round(2 * pi * r / spacing) - 1, 1);
                double delta_th = CH_2PI / np_th;
                for (int it = 0; it < np_th; it++) {
                    double theta = it * delta_th;
                    double x = r * cos(theta);
                    double y = r * sin(theta);
                    for (int iz = 0; iz < num_layers; iz++) {
                        double z = height / 2 - iz * delta_h;
                        bce.push_back({x, y, -z});
                        bce.push_back({x, y, +z});
                    }
                }
            }
        }

        return bce;
    }

    // Use a Cartesian grid and accept/reject points
    double r_max = rad;
    double r_min = std::max(rad - num_layers * delta_r, 0.0);
    if (fill)
        r_min = 0;
    double r_max2 = r_max * r_max;
    double r_min2 = r_min * r_min;
    for (int ix = -np_r; ix <= np_r; ix++) {
        double x = ix * delta_r;
        for (int iy = -np_r; iy <= np_r; iy++) {
            double y = iy * delta_r;
            double r2 = x * x + y * y;
            if (r2 >= r_min2 && r2 <= r_max2) {
                for (int iz = 0; iz <= np_h; iz++) {
                    double z = -height / 2 + iz * delta_h;
                    bce.push_back({x, y, z});
                }
            }
            // Add cylinder caps (unless already filled)
            if (!fill && r2 < r_min2) {
                for (int iz = 0; iz < num_layers; iz++) {
                    double z = height / 2 - iz * delta_h;
                    bce.push_back({x, y, -z});
                    bce.push_back({x, y, +z});
                }
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsCylinderExterior(double rad, double height, bool polar) const {
    std::vector<ChVector3d> bce;

    double spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Calculate actual spacing and inflate cylinder
    int np_h = (int)std::round(height / spacing);
    double delta_h = height / np_h;
    np_h += 2 * (num_layers - 1);
    height += 2 * (num_layers - 1) * delta_h;

    // Use polar coordinates
    if (polar) {
        // Side wall: num_layers layers, the first one on the cylinder surface
        for (int ir = 0; ir < num_layers; ir++) {
            double r = rad + ir * spacing;
            int np_th = (int)std::round(2 * pi * r / spacing);
            double delta_th = (np_th > 0) ? (2 * pi) / np_th : 1;
            for (int it = 0; it < np_th; it++) {
                double theta = it * delta_th;
                double x = r * cos(theta);
                double y = r * sin(theta);
                for (int iz = 0; iz <= np_h; iz++) {
                    double z = -height / 2 + iz * delta_h;
                    bce.push_back({x, y, z});
                }
            }
        }

        // Add cylinder caps
        int np_r = (int)std::round(rad / spacing);
        double delta_r = rad / np_r;

        for (int ir = 0; ir < np_r; ir++) {
            double r = ir * delta_r;
            int np_th = std::max((int)std::round(2 * pi * r / spacing), 1);
            double delta_th = (2 * pi) / np_th;
            for (int it = 0; it < np_th; it++) {
                double theta = it * delta_th;
                double x = r * cos(theta);
                double y = r * sin(theta);
                for (int iz = 0; iz < num_layers; iz++) {
                    double z = -height / 2 + iz * delta_h;
                    bce.push_back({x, y, -z});
                    bce.push_back({x, y, +z});
                }
            }
        }

        return bce;
    }

    // Inflate cylinder and accept/reject points on a Cartesian grid.
    // Side wall points are those with rad <= r < rad + num_layers * delta_r (with a small tolerance).
    int np_r = (int)std::round(rad / spacing);
    double delta_r = rad / np_r;
    np_r += num_layers;

    double tol = 1e-6 * delta_r;
    double rad_min = rad - tol;
    double rad_max = rad + num_layers * delta_r - tol;
    double r_max2 = rad_max * rad_max;
    double r_min2 = rad_min * rad_min;
    for (int ix = -np_r; ix <= np_r; ix++) {
        double x = ix * delta_r;
        for (int iy = -np_r; iy <= np_r; iy++) {
            double y = iy * delta_r;
            double r2 = x * x + y * y;
            if (r2 >= r_min2 && r2 <= r_max2) {
                for (int iz = 0; iz <= np_h; iz++) {
                    double z = -height / 2 + iz * delta_h;
                    bce.push_back({x, y, z});
                }
            }
            // Add cylinder caps
            if (r2 < r_min2) {
                for (int iz = 0; iz < num_layers; iz++) {
                    double z = -height / 2 + iz * delta_h;
                    bce.push_back({x, y, -z});
                    bce.push_back({x, y, +z});
                }
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsConeInterior(double rad, double height, bool polar) const {
    return CreatePointsTruncatedConeInterior(rad, 0, height, polar);
}
std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsTruncatedConeInterior(double rad, double rad_tip, double height, bool polar) const {
    std::vector<ChVector3d> bce;

    double spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Calculate actual spacing
    int np_h = (int)std::round(height / spacing);
    double delta_h = height / np_h;

    // Use polar coordinates
    if (polar) {
        for (int iz = 0; iz < np_h; iz++) {
            double z = iz * delta_h;
            // Interpolate between rad_tip and rad based on the height
            double rz = rad_tip + (rad - rad_tip) * (height - z) / height;
            double rad_out = rz;
            double rad_in = std::max(rad_out - num_layers * spacing, 0.0);
            if (iz >= np_h - num_layers)
                rad_in = 0;
            int np_r = (int)std::round((rad_out - rad_in) / spacing);
            double delta_r = (rad_out - rad_in) / np_r;
            for (int ir = 0; ir <= np_r; ir++) {
                double r = rad_in + ir * delta_r;
                int np_th = (int)std::round(2 * pi * r / spacing);
                double delta_th = (2 * pi) / np_th;
                for (int it = 0; it < np_th; it++) {
                    double theta = it * delta_th;
                    double x = r * cos(theta);
                    double y = r * sin(theta);
                    bce.push_back({x, y, z});
                }
            }
        }

        // Add tip point only for a true cone (rad_tip = 0)
        if (rad_tip < std::numeric_limits<double>::epsilon()) {
            bce.push_back({0.0, 0.0, height});
        }

        //// TODO: add cap

        return bce;
    }

    // Use a regular grid and accept/reject points
    int np_r = (int)std::round(rad / spacing);
    double delta_r = rad / np_r;

    for (int iz = 0; iz <= np_h; iz++) {
        double z = iz * delta_h;
        // Interpolate between rad_tip and rad based on the height
        double rz = rad_tip + (rad - rad_tip) * (height - z) / height;
        double rad_out = rz;
        double rad_in = std::max(rad_out - num_layers * spacing, 0.0);
        double r_out2 = rad_out * rad_out;
        double r_in2 = rad_in * rad_in;
        for (int ix = -np_r; ix <= np_r; ix++) {
            double x = ix * delta_r;
            for (int iy = -np_r; iy <= np_r; iy++) {
                double y = iy * delta_r;
                double r2 = x * x + y * y;
                if (r2 >= r_in2 && r2 <= r_out2) {
                    bce.push_back({x, y, z});
                }
            }

            //// TODO: add cap
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsConeExterior(double rad, double height, bool polar) const {
    return CreatePointsTruncatedConeExterior(rad, 0, height, polar);
}
std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsTruncatedConeExterior(double rad, double rad_tip, double height, bool polar) const {
    std::vector<ChVector3d> bce;

    double spacing = m_paramsH->d0;
    int num_layers = m_paramsH->num_bce_layers;

    // Calculate actual spacing in the axial direction
    int np_h = (int)std::round(height / spacing);
    double delta_h = height / np_h;

    // The cone base is at z = 0 and its tip at z = height; the side surface is r(z) = rad - k * z.
    // Side wall layer i is the side surface offset by i * spacing along its outward normal, i.e., the cone with radius
    // r(z) + i * dr. The base and tip caps have layers at z = -i * delta_h and z = height + i * delta_h, respectively.
    // A true cone (rad_tip = 0) has no tip cap; its side wall layers extend up to their apex.
    double k = (rad - rad_tip) / height;
    double sk = std::sqrt(1 + k * k);
    double dr = spacing * sk;
    bool tip_cap = rad_tip > 0;
    double z_ext = (num_layers - 1) * delta_h;

    // Top of the side wall layer with given index
    auto z_top = [&](int il) { return tip_cap ? height + z_ext : height + il * dr / k; };

    // Use polar coordinates
    if (polar) {
        // Side wall layers, sampled along the cone generator and extended over the caps
        for (int il = 0; il < num_layers; il++) {
            double z_bot = -z_ext;
            double z_max = z_top(il);
            int np_g = std::max((int)std::round((z_max - z_bot) * sk / spacing), 1);
            double delta_z = (z_max - z_bot) / np_g;
            for (int iz = 0; iz <= np_g; iz++) {
                double z = z_bot + iz * delta_z;
                double r = std::max(rad - k * z + il * dr, 0.0);
                int np_th = std::max((int)std::round(2 * pi * r / spacing), 1);
                double delta_th = (2 * pi) / np_th;
                for (int it = 0; it < np_th; it++) {
                    double theta = it * delta_th;
                    bce.push_back({r * cos(theta), r * sin(theta), z});
                }
            }
        }

        // Cap layers (disks up to the innermost side wall layer)
        auto add_cap_layer = [&](double z) {
            double r_cap = rad - k * z;
            if (r_cap <= 0)
                return;
            int np_r = std::max((int)std::round(r_cap / spacing), 1);
            double delta_r = r_cap / np_r;
            for (int ir = 0; ir < np_r; ir++) {
                double r = ir * delta_r;
                int np_th = std::max((int)std::round(2 * pi * r / spacing), 1);
                double delta_th = (2 * pi) / np_th;
                for (int it = 0; it < np_th; it++) {
                    double theta = it * delta_th;
                    bce.push_back({r * cos(theta), r * sin(theta), z});
                }
            }
        };
        for (int il = 0; il < num_layers; il++) {
            add_cap_layer(-il * delta_h);
            if (tip_cap)
                add_cap_layer(height + il * delta_h);
        }

        return bce;
    }

    // Use a regular grid and accept/reject points.
    // A point is a BCE point if it is outside the cone, its distance from the side surface (measured along the normal) is
    // less than num_layers * spacing, and it lies on one of the first num_layers grid levels beyond each cap plane.
    int np_r = (int)std::round(rad / spacing);
    double delta_r = rad / np_r;
    double r_ext = std::max(rad + k * z_ext, rad_tip - k * z_ext) + num_layers * dr;
    np_r = (int)std::ceil(r_ext / delta_r) + 1;

    double tol = 1e-6 * spacing;
    double d_max = num_layers * spacing - tol;
    int iz_min = -(num_layers - 1);
    int iz_max = (int)std::floor(z_top(num_layers - 1) / delta_h + 1e-6);

    for (int iz = iz_min; iz <= iz_max; iz++) {
        double z = iz * delta_h;
        for (int ix = -np_r; ix <= np_r; ix++) {
            double x = ix * delta_r;
            for (int iy = -np_r; iy <= np_r; iy++) {
                double y = iy * delta_r;
                double r = std::sqrt(x * x + y * y);
                double d_side = (r - (rad - k * z)) / sk;
                double d_base = -z;
                double d_tip = tip_cap ? z - height : -1;
                bool outside = std::max({d_side, d_base, d_tip}) >= -tol;
                if (outside && d_side < d_max && d_base <= z_ext + tol && d_tip <= z_ext + tol)
                    bce.push_back({x, y, z});
            }
        }
    }

    return bce;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsCylinderAnnulus(double rad_inner, double rad_outer, double height, bool polar) const {
    std::vector<ChVector3d> points;

    Real spacing = m_paramsH->d0;
    double hheight = height / 2;

    // Calculate actual spacing
    int np_h = (int)std::round(hheight / spacing);
    double delta_h = hheight / np_h;

    // Use polar coordinates
    if (polar) {
        int np_r = (int)std::round((rad_outer - rad_inner) / spacing);
        double delta_r = (rad_outer - rad_inner) / np_r;
        for (int ir = 0; ir <= np_r; ir++) {
            double r = rad_inner + ir * delta_r;
            int np_th = (int)std::round(2 * pi * r / spacing);
            double delta_th = (2 * pi) / np_th;
            for (int it = 0; it < np_th; it++) {
                double theta = it * delta_th;
                double x = r * cos(theta);
                double y = r * sin(theta);
                for (int iz = -np_h; iz <= np_h; iz++) {
                    double z = iz * delta_h;
                    points.push_back({x, y, z});
                }
            }
        }

        return points;
    }

    // Use a regular grid and accept/reject points
    int np_r = (int)std::round(rad_outer / spacing);
    double delta_r = rad_outer / np_r;

    double r_in2 = rad_inner * rad_inner;
    double r_out2 = rad_outer * rad_outer;
    for (int ix = -np_r; ix <= np_r; ix++) {
        double x = ix * delta_r;
        for (int iy = -np_r; iy <= np_r; iy++) {
            double y = iy * delta_r;
            double r2 = x * x + y * y;
            if (r2 >= r_in2 && r2 <= r_out2) {
                for (int iz = -np_h; iz <= np_h; iz++) {
                    double z = iz * delta_h;
                    points.push_back({x, y, z});
                }
            }
        }
    }

    return points;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::CreatePointsMesh(ChTriangleMeshConnected& mesh) const {
    std::vector<ChVector3d> points;

    Real spacing = m_paramsH->d0;

    // Ensure mesh if watertight
    mesh.RepairDuplicateVertices(1e-9);
    auto bbox = mesh.GetBoundingBox();

    const double EPSI = 1e-6;

    ChVector3d ray_origin;
    for (double x = bbox.min.x(); x < bbox.max.x(); x += spacing) {
        ray_origin.x() = x + 1e-9;
        for (double y = bbox.min.y(); y < bbox.max.y(); y += spacing) {
            ray_origin.y() = y + 1e-9;
            for (double z = bbox.min.z(); z < bbox.max.z(); z += spacing) {
                ray_origin.z() = z + 1e-9;

                ChVector3d ray_dir[2] = {ChVector3d(5, 0.5, 0.25), ChVector3d(-3, 0.7, 10)};
                int intersectCounter[2] = {0, 0};

                for (unsigned int i = 0; i < mesh.m_face_v_indices.size(); ++i) {
                    auto& t_face = mesh.m_face_v_indices[i];
                    auto& v1 = mesh.m_vertices[t_face.x()];
                    auto& v2 = mesh.m_vertices[t_face.y()];
                    auto& v3 = mesh.m_vertices[t_face.z()];

                    // Find vectors for two edges sharing V1
                    auto edge1 = v2 - v1;
                    auto edge2 = v3 - v1;

                    int t_inter[2] = {0, 0};

                    for (unsigned int j = 0; j < 2; j++) {
                        // Begin calculating determinant - also used to calculate uu parameter
                        auto pvec = Vcross(ray_dir[j], edge2);
                        // if determinant is near zero, ray is parallel to plane of triangle
                        double det = Vdot(edge1, pvec);
                        // NOT CULLING
                        if (det > -EPSI && det < EPSI) {
                            t_inter[j] = 0;
                            continue;
                        }
                        double inv_det = 1.0 / det;

                        // calculate distance from V1 to ray origin
                        auto tvec = ray_origin - v1;

                        /// Calculate uu parameter and test bound
                        double uu = Vdot(tvec, pvec) * inv_det;
                        // The intersection lies outside of the triangle
                        if (uu < 0.0 || uu > 1.0) {
                            t_inter[j] = 0;
                            continue;
                        }

                        // Prepare to test vv parameter
                        auto qvec = Vcross(tvec, edge1);

                        // Calculate vv parameter and test bound
                        double vv = Vdot(ray_dir[j], qvec) * inv_det;
                        // The intersection lies outside of the triangle
                        if (vv < 0.0 || ((uu + vv) > 1.0)) {
                            t_inter[j] = 0;
                            continue;
                        }

                        double tt = Vdot(edge2, qvec) * inv_det;
                        if (tt > EPSI) {  /// ray intersection
                            t_inter[j] = 1;
                            continue;
                        }

                        // No hit, no win
                        t_inter[j] = 0;
                    }

                    intersectCounter[0] += t_inter[0];
                    intersectCounter[1] += t_inter[1];
                }

                if (((intersectCounter[0] % 2) == 1) && ((intersectCounter[1] % 2) == 1))  // inside mesh
                    points.push_back(ChVector3d(x, y, z));
            }
        }
    }

    return points;
}

//------------------------------------------------------------------------------

double ChFsiFluidSystemSPH::GetKernelLength() const {
    return m_paramsH->h;
}

double ChFsiFluidSystemSPH::GetInitialSpacing() const {
    return m_paramsH->d0;
}

int ChFsiFluidSystemSPH::GetNumBCELayers() const {
    return m_paramsH->num_bce_layers;
}

ChVector3d ChFsiFluidSystemSPH::GetContainerDim() const {
    return ChVector3d(m_paramsH->boxDimX, m_paramsH->boxDimY, m_paramsH->boxDimZ);
}

ChAABB ChFsiFluidSystemSPH::GetComputationalDomain() const {
    return ChAABB(ToChVector(m_paramsH->cMin), ToChVector(m_paramsH->cMax));
}

double ChFsiFluidSystemSPH::GetDensity() const {
    return m_paramsH->rho0;
}

double ChFsiFluidSystemSPH::GetViscosity() const {
    return m_paramsH->mu0;
}

double ChFsiFluidSystemSPH::GetBasePressure() const {
    return m_paramsH->base_pressure;
}

double ChFsiFluidSystemSPH::GetParticleMass() const {
    return m_paramsH->markerMass;
}

ChVector3d ChFsiFluidSystemSPH::GetGravitationalAcceleration() const {
    return ChVector3d(m_paramsH->gravity.x, m_paramsH->gravity.y, m_paramsH->gravity.z);
}

double ChFsiFluidSystemSPH::GetSoundSpeed() const {
    // Since this function can be called before Initialize (e.g., in DepthPressurePropertiesCallback in ChFsiProblemSPH),
    // the speed of sound must be updated based on the current set of parameters
    switch (m_paramsH->physics_problem) {
        case PhysicsProblem::CFD:
            m_paramsH->Cs = 10 * m_paramsH->v_Max;
            break;
        case PhysicsProblem::CRM:
            m_paramsH->Cs = sqrt(m_paramsH->K_bulk / m_paramsH->rho0);
            break;
    }
    return m_paramsH->Cs;
}

ChVector3d ChFsiFluidSystemSPH::GetBodyForce() const {
    return ChVector3d(m_paramsH->bodyForce3.x, m_paramsH->bodyForce3.y, m_paramsH->bodyForce3.z);
}

int ChFsiFluidSystemSPH::GetNumProximitySearchSteps() const {
    return m_paramsH->num_proximity_search_steps;
}

bool ChFsiFluidSystemSPH::GetUseVariableTimeStep() const {
    return m_paramsH->use_variable_time_step;
}

size_t ChFsiFluidSystemSPH::GetNumFluidMarkers() const {
    return m_data_mgr->countersH->numFluidMarkers;
}

size_t ChFsiFluidSystemSPH::GetNumExtendedMarkers() const {
    return m_data_mgr->countersH->numExtendedParticles;
}

size_t ChFsiFluidSystemSPH::GetEstimatedDeviceBytes() const {
    return m_data_mgr->GetCurrentGPUMemoryUsage();
}

size_t ChFsiFluidSystemSPH::GetNumRigidBodyMarkers() const {
    return m_data_mgr->countersH->numRigidMarkers;
}

size_t ChFsiFluidSystemSPH::GetNumFleaMeshMarkers() const {
    return m_data_mgr->countersH->numMesh1DMarkers + m_data_mgr->countersH->numMesh2DMarkers;
}

size_t ChFsiFluidSystemSPH::GetNumBoundaryMarkers() const {
    return m_data_mgr->countersH->numBoundaryMarkers;
}

//------------------------------------------------------------------------------

std::vector<ChVector3d> ChFsiFluidSystemSPH::GetParticlePositions(MarkerGroup group) const {
    auto pos3 = GetPositions(group);

    std::vector<ChVector3d> pos;
    for (const auto& p : pos3)
        pos.push_back(ToChVector(p));

    return pos;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::GetParticleVelocities(MarkerGroup group) const {
    auto vel3 = GetVelocities(group);

    std::vector<ChVector3d> vel;
    for (const auto& v : vel3)
        vel.push_back(ToChVector(v));

    return vel;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::GetParticleAccelerations(MarkerGroup group) const {
    auto acc3 = GetAccelerations(group);

    std::vector<ChVector3d> acc;
    for (const auto& a : acc3)
        acc.push_back(ToChVector(a));

    return acc;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::GetParticleForces(MarkerGroup group) const {
    auto frc3 = GetForces(group);

    std::vector<ChVector3d> frc;
    for (const auto& f : frc3)
        frc.push_back(ToChVector(f));

    return frc;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::GetParticleFluidProperties(MarkerGroup group) const {
    auto props3 = GetProperties(group);

    std::vector<ChVector3d> props;
    for (const auto& p : props3)
        props.push_back(ToChVector(p));

    return props;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::GetParticleStressDiagonal(MarkerGroup group) const {
    if (m_paramsH->physics_problem != PhysicsProblem::CRM)
        throw std::runtime_error("Particle stresses are only available for CRM problems.");

    SynchronizeCopyStream();
    auto tau3 = m_data_mgr->GetStressDiagonal(group);

    std::vector<ChVector3d> tau;
    for (const auto& t : tau3)
        tau.push_back(ToChVector(t));

    return tau;
}

std::vector<ChVector3d> ChFsiFluidSystemSPH::GetParticleStressOffDiagonal(MarkerGroup group) const {
    if (m_paramsH->physics_problem != PhysicsProblem::CRM)
        throw std::runtime_error("Particle stresses are only available for CRM problems.");

    SynchronizeCopyStream();
    auto tau3 = m_data_mgr->GetStressOffDiagonal(group);

    std::vector<ChVector3d> tau;
    for (const auto& t : tau3)
        tau.push_back(ToChVector(t));

    return tau;
}

//------------------------------------------------------------------------------

std::vector<int> ChFsiFluidSystemSPH::FindParticlesInBox(const ChFrame<>& frame, const ChVector3d& size, MarkerGroup group) {
    const ChVector3d& Pos = frame.GetPos();
    ChVector3d Ax = frame.GetRotMat().GetAxisX();
    ChVector3d Ay = frame.GetRotMat().GetAxisY();
    ChVector3d Az = frame.GetRotMat().GetAxisZ();

    auto hsize = 0.5 * mR3(size.x(), size.y(), size.z());
    auto pos = mR3(Pos.x(), Pos.y(), Pos.z());
    auto ax = mR3(Ax.x(), Ax.y(), Ax.z());
    auto ay = mR3(Ay.x(), Ay.y(), Ay.z());
    auto az = mR3(Az.x(), Az.y(), Az.z());

    return m_data_mgr->FindParticlesInBox(group, hsize, pos, ax, ay, az);
}

std::vector<Real3> ChFsiFluidSystemSPH::GetPositions(MarkerGroup group) const {
    SynchronizeCopyStream();
    return m_data_mgr->GetPositions(group);
}

ChFsiSphMarkerDeviceView ChFsiFluidSystemSPH::GetMarkerDeviceView() const {
    ChFsiSphMarkerDeviceView view;

    SynchronizeCopyStream();

    const auto& pos_rad = m_data_mgr->sphMarkers_D->posRadD;
    view.pos_rad = pos_rad.empty() ? nullptr : thrust::raw_pointer_cast(pos_rad.data());
    view.num_fluid_markers = m_data_mgr->countersH->numFluidMarkers;

    return view;
}

std::vector<Real3> ChFsiFluidSystemSPH::GetVelocities(MarkerGroup group) const {
    SynchronizeCopyStream();
    return m_data_mgr->GetVelocities(group);
}

std::vector<Real3> ChFsiFluidSystemSPH::GetAccelerations(MarkerGroup group) const {
    SynchronizeCopyStream();
    auto acc = m_data_mgr->GetSphAccelerations(group);

    // BCE markers on solids are last in both the SOLID and ALL groups
    if (group != MarkerGroup::FLUID && m_bce_mgr) {
        auto solid_acc = m_bce_mgr->GetSolidMarkerAccelerations();
        std::copy(solid_acc.begin(), solid_acc.end(), acc.end() - solid_acc.size());
    }

    return acc;
}

std::vector<Real3> ChFsiFluidSystemSPH::GetForces(MarkerGroup group) const {
    SynchronizeCopyStream();
    return m_data_mgr->GetForces(group);
}

std::vector<Real3> ChFsiFluidSystemSPH::GetProperties(MarkerGroup group) const {
    SynchronizeCopyStream();
    return m_data_mgr->GetProperties(group);
}

std::vector<int> ChFsiFluidSystemSPH::GetFreeSurfaceFlags(MarkerGroup group) const {
    SynchronizeCopyStream();
    return m_data_mgr->GetFreeSurfaceFlags(group);
}

std::vector<Real3> ChFsiFluidSystemSPH::GetPositions(const std::vector<int>& indices) const {
    SynchronizeCopyStream();
    return m_data_mgr->GetPositions(indices);
}

std::vector<Real3> ChFsiFluidSystemSPH::GetVelocities(const std::vector<int>& indices) const {
    SynchronizeCopyStream();
    return m_data_mgr->GetVelocities(indices);
}

std::vector<Real3> ChFsiFluidSystemSPH::GetAccelerations(const std::vector<int>& indices) const {
    auto all = GetAccelerations(MarkerGroup::ALL);
    std::vector<Real3> acc;
    acc.reserve(indices.size());
    for (auto i : indices)
        acc.push_back(all[i]);
    return acc;
}

std::vector<Real3> ChFsiFluidSystemSPH::GetForces(const std::vector<int>& indices) const {
    auto all = GetForces(MarkerGroup::ALL);
    std::vector<Real3> frc;
    frc.reserve(indices.size());
    for (auto i : indices)
        frc.push_back(all[i]);
    return frc;
}

}  // end namespace sph
}  // end namespace fsi
}  // end namespace chrono
