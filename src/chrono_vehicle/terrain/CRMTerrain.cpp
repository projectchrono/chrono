// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2023 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================
//
// Continuum representation (SPH-based) deformable terrain model.
//
// Reference frame is ISO (X forward, Y left, Z up).
// All units SI.
//
// =============================================================================

////#define DEBUG_LOG

#include <algorithm>
#include <cmath>

#include "chrono/utils/ChUtils.h"
#include "chrono_vehicle/terrain/CRMTerrain.h"

namespace chrono {

using namespace chrono::fsi;
using namespace chrono::fsi::sph;

namespace vehicle {

using std::cout;
using std::cerr;
using std::endl;

// -----------------------------------------------------------------------------

class VehicleAdvance : public fsi::ChFsiSystem::MBDCallback {
  public:
    VehicleAdvance(ChVehicle* vehicle) : m_vehicle(vehicle) {}
    virtual void Advance(double step, double threshold) override { m_vehicle->Advance(step); }
    ChVehicle* m_vehicle;
};

// -----------------------------------------------------------------------------

CRMTerrain::CRMTerrain(ChSystem& sys, double spacing)
    : ChFsiProblemCartesian(spacing, &sys),
      m_moving_patch(false),
      m_moved(false),
      m_buffer(0),
      m_Ishift(0),
      m_settling_enabled(false),
      m_settling_max_time(-1),
      m_settling_auto_limit(false),
      m_settling(false),
      m_settling_time(0),
      m_settling_period(0),
      m_settling_speed(0),
      m_settling_next(0),
      m_settling_last_fast(0) {}

void CRMTerrain::SetActiveDomain(const ChVector3d& box_dim) {
    GetFluidSystemSPH()->SetActiveDomain(box_dim);
}

void CRMTerrain::SetFreeFlowDuration(double delay) {
    GetFluidSystemSPH()->SetFreeFlowDuration(delay);
}

void CRMTerrain::RegisterVehicle(ChVehicle* vehicle) {
    auto vehicle_advance_cb = chrono_types::make_shared<VehicleAdvance>(vehicle);
    m_sysFSI->RegisterMBDCallback(vehicle_advance_cb);
}

void CRMTerrain::Initialize() {
    // By default, initialize soil pressure from self-weight
    if (!m_props_cb)
        RegisterParticlePropertiesCallback(chrono_types::make_shared<DepthPressurePropertiesCallback>());

    ChFsiProblemCartesian::Initialize();

    if (m_settling_enabled)
        InitializeSettling();
}

void CRMTerrain::DoStepDynamics(double step) {
    ChFsiProblemCartesian::DoStepDynamics(step);

    if (m_settling)
        CheckSettling(step);
}

void CRMTerrain::Advance(double step) {
    DoStepDynamics(step);
}

// -----------------------------------------------------------------------------

// Parameters of the soil settling criterion
static const double settling_speed_fraction = 0.03;   // threshold on the RMS particle speed, relative to the reference speed
static const double settling_rest_periods = 2;        // number of ringing periods for which the speed must stay below the threshold
static const double settling_max_periods = 20;        // default maximum settling time, in ringing periods
static const double settling_checks_per_period = 20;  // number of speed evaluations in a ringing period

void CRMTerrain::EnableSettling(double max_time) {
    ChAssertAlways(!m_initialized);
    m_settling_enabled = (max_time != 0);
    m_settling_max_time = max_time;
}

double CRMTerrain::CalcSoilWaveSpeed() const {
    const auto& params = m_sysSPH->GetParams();

    // Modulus for uniaxial strain (P-wave modulus)
    double E = params.E_young;
    double nu = params.Nu_poisson;
    double M = E * (1 - nu) / ((1 + nu) * (1 - 2 * nu));

    // For MCC rheology, the elastic moduli scale with pressure (limited to 0.1 - 1.0 of their nominal values).
    // Use the self-weight pressure at half the soil depth and assume normally consolidated soil.
    if (params.rheology_model_crm == RheologyCRM::MCC) {
        double p = 0.5 * m_sysSPH->GetDensity() * m_sysSPH->GetGravitationalAcceleration().Length() * m_sph_depth;
        double p_ref = 1000;
        double v = params.mcc_v_lambda - params.mcc_lambda * std::log(std::max(p, 1e-3 * p_ref) / p_ref);
        double K = v * p / params.mcc_kappa;
        M *= ChClamp(K / params.K_bulk, 0.1, 1.0);
    }

    return std::sqrt(M / m_sysSPH->GetDensity());
}

void CRMTerrain::InitializeSettling() {
    double g = m_sysSPH->GetGravitationalAcceleration().Length();
    double c = CalcSoilWaveSpeed();

    m_settling_period = 4 * m_sph_depth / c;
    m_settling_speed = g * m_sph_depth / c;

    // Nothing to settle without gravity or with a single layer of particles
    if (m_settling_speed <= 0)
        return;

    m_settling_auto_limit = m_settling_max_time < 0;
    if (m_settling_auto_limit)
        m_settling_max_time = settling_max_periods * m_settling_period;

    m_settling = true;
    m_sysSPH->SuspendActiveDomains(true);

    cout << "Soil settling phase: at most " << m_settling_max_time << " s (soil ringing period: " << m_settling_period << " s)" << endl;
}

void CRMTerrain::CheckSettling(double step) {
    m_settling_time = m_sysSPH->GetSimTime();
    bool time_limit = m_settling_time >= m_settling_max_time - 1e-3 * step;
    if (m_settling_time < m_settling_next && !time_limit)
        return;
    m_settling_next = m_settling_time + m_settling_period / settling_checks_per_period;

    // Check the RMS speed of the SPH particles (a NaN speed counts as motion)
    double speed = m_sysSPH->GetParticleSpeedRMS() / m_settling_speed;
    if (!(speed < settling_speed_fraction))
        m_settling_last_fast = m_settling_time;
    bool at_rest = m_settling_time - m_settling_last_fast >= settling_rest_periods * m_settling_period;

    if (!at_rest && !time_limit)
        return;

    // End the settling phase
    m_settling = false;
    m_sysSPH->SuspendActiveDomains(false);

    if (at_rest) {
        cout << "Soil settled at t = " << m_settling_time << " s" << endl;
    } else {
        cout << "\nWARNING!  Soil settling stopped at the " << (m_settling_auto_limit ? "default" : "specified") << " maximum settling time, t = " << m_settling_time << " s.\n"
             << "          The soil may not be at rest: RMS particle speed is " << 100 * speed << "% of the reference speed (threshold: " << 100 * settling_speed_fraction
             << "%, for " << settling_rest_periods * m_settling_period << " s).\n"
             << endl;
    }
}

// -----------------------------------------------------------------------------

void CRMTerrain::ConstructMovingPatch(const ChVector3d& box_size,
                                      std::shared_ptr<ChBody> body,
                                      double buffer_distance,
                                      double shift_distance) {
    m_sentinel = body;
    m_moving_patch = true;
    m_buffer = buffer_distance;

    // Initialize bounding boxes (in Y and Z directions only)
    int IsizeY = (int)std::round(box_size.y() / m_spacing);  // number of grid cells in Y direction
    int IsizeZ = (int)std::round(box_size.z() / m_spacing);  // number of grid cells in Z direction
    m_rearAABB = ChAABB(ChVector3d(0, -m_spacing / 2, -m_spacing / 2),                                            //
                        ChVector3d(0, +m_spacing / 2 + m_spacing * IsizeY, m_spacing / 2 + m_spacing * IsizeZ));  //
    m_frontAABB = ChAABB(ChVector3d(0, 0, 0),                                                                     //
                         ChVector3d(0, +m_spacing * IsizeY, m_spacing * IsizeZ));                                 //
    m_IfrontAABB = ChIntAABB(ChVector3i(0, 0, 0),                                                                 //
                             ChVector3i(0, +IsizeY, IsizeZ));                                                     //

    // Set the shift X length in number of grid cells
    m_Ishift = (int)std::round(shift_distance / m_spacing);

    // Set moving patch parameters
    m_Irear = 0;                                           // X grid coordinate of rear-most SPH particles
    m_Ifront = (int)std::round(box_size.x() / m_spacing);  // X grid coordinate of front-most SPH particles
    UpdateAABBs();                                         // source and destination AABBs

    // Create the SPH particles and boundary BCE markers (no top)
    Construct(box_size, ChVector3d(box_size.x() / 2, box_size.y() / 2, 0), BoxSide::ALL & ~BoxSide::Z_POS);

    // Create a particle relocator
    CreateParticleRelocator();
}

//
//     BCE           src AABB                                    dest AABB           BCE
//   _______    _____________________                       ___________________     _______
//  |       |  |                     |                     |                   |   |       |
//  |       |  |                     |                     |                   |   |       |
//                                        
//  x   x   x   o   o   o   o   o   o     ......   o   o   x   x   x   
//                          X   X   X                      O   O   O   O   O   O   X   X   X 
//                                        
//          |                       ^                      |                       ^  
//          |                       |                      |                       |
//           -----------------------                        ----------------------- 
//                   BCE shift                                      BCE shift
//
void CRMTerrain::Synchronize(double time) {
    m_moved = false;
    if (!m_moving_patch)
        return;

    // Check distance from monitored body to front boundary.
    double dist = m_spacing * m_Ifront - m_sentinel->GetFrameRefToAbs().GetPos().x();
    if (dist >= m_buffer)
        return;

    // Current computational domain
    ChAABB domainAABB = m_sysSPH->GetComputationalDomain();

    if (m_verbose) {
        cout << "Move patch (" << dist << " < " << m_buffer << ") at t = " << time << endl;
        cout << "  Rear boundary:  " << m_Irear << endl;
        cout << "  Front boundary: " << m_Ifront << endl;
        cout << "  Shift:          " << m_Ishift << endl;
        cout << "  Spacing:        " << m_spacing << endl;
        cout << "  Src. AABB  x: " << m_rearAABB.min.x() << "  " << m_rearAABB.max.x() << endl;
        cout << "             y: " << m_rearAABB.min.y() << "  " << m_rearAABB.max.y() << endl;
        cout << "             z: " << m_rearAABB.min.z() << "  " << m_rearAABB.max.z() << endl;
        cout << "  Dest. AABB x: " << m_IfrontAABB.min.x() << "  " << m_IfrontAABB.max.x() << endl;
        cout << "             y: " << m_IfrontAABB.min.y() << "  " << m_IfrontAABB.max.y() << endl;
        cout << "             z: " << m_IfrontAABB.min.z() << "  " << m_IfrontAABB.max.z() << endl;

        ChVector3i dim = m_IfrontAABB.max - m_IfrontAABB.min;
        cout << "  Num dest slots: " << (dim.x() + 1) * (dim.y() + 1) * (dim.z() + 1) << endl;

        cout << "  Current computational domain: " << domainAABB.min << "  " << domainAABB.max << endl;
    }

    // Move patch (operate directly on device data)
    BCEShift(ChVector3d(m_spacing * (m_Ishift + 1), 0, 0));
    SPHMoveAABB2AABB(m_rearAABB, m_IfrontAABB);

    // Update moving patch parameters for next shift
    m_Irear += m_Ishift;   // X grid coordinate of rear-most SPH particles
    m_Ifront += m_Ishift;  // X grid coordinate of front-most SPH particles
    UpdateAABBs();         // source and destination AABBs

    // Update computational domain (do not change BC types)
    domainAABB.min.x() += m_spacing * (m_Ishift + 1);
    domainAABB.max.x() += m_spacing * (m_Ishift + 1);
    m_sysSPH->SetComputationalDomain(domainAABB);

    if (m_verbose) {
        cout << "  Updated computational domain: " << domainAABB.min << "  " << domainAABB.max << endl;
    }

    // Force proximity search at the beginning of next step
    ForceProximitySearch();

    m_moved = true;
}

void CRMTerrain::UpdateAABBs() {
    double rear = m_spacing * m_Irear;
    double front = m_spacing * m_Ifront;
    double shift = m_spacing * m_Ishift;

    m_rearAABB.min.x() = rear - m_spacing / 2;
    m_rearAABB.max.x() = rear + shift + m_spacing / 2;

    m_frontAABB.min.x() = front;
    m_frontAABB.max.x() = front + shift;

    m_IfrontAABB.min.x() = m_Ifront + 1;
    m_IfrontAABB.max.x() = m_Ifront + 1 + m_Ishift;
}

}  // end namespace vehicle
}  // end namespace chrono
