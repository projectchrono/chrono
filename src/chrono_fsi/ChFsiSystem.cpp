// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2024 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Author: Radu Serban
// =============================================================================
//
// Base class for an FSI system, independent of the fluid solver
//
// =============================================================================

////#define DEBUG_LOG

#include <cmath>
#include <stdexcept>
#include <future>
#include <filesystem>

#include "chrono/core/ChTypes.h"

#include "chrono/utils/ChUtils.h"
#include "chrono/utils/ChUtilsCreators.h"
#include "chrono/utils/ChUtilsGenerators.h"

#include "chrono_fsi/ChFsiSystem.h"

using namespace rapidjson;

using std::cout;
using std::cerr;
using std::endl;

namespace chrono {
namespace fsi {

ChFsiSystem::ChFsiSystem(ChSystem* sysMBS, ChFsiFluidSystem* sysCFD)
    : m_sysMBS(sysMBS),
      m_sysCFD(sysCFD),
      m_fsi_interface(nullptr),
      m_is_initialized(false),
      m_verbose(true),
      m_gravity(VNULL),
      m_gravity_set(false),
      m_frame_acc_dir(VECT_X),
      m_frame_acc(nullptr),
      m_step_MBD(-1),
      m_step_CFD(-1),
      m_time(0),
      m_coupling(CouplingScheme::SEQUENTIAL),
      m_RTF(-1),
      m_ratio_MBD(-1) {}

ChFsiSystem::~ChFsiSystem() {}

void ChFsiSystem::AttachFluidSystem(ChFsiFluidSystem* sys) {
    m_sysCFD = sys;
    m_sysCFD->SetVerbose(m_verbose);
}

void ChFsiSystem::AttachMultibodySystem(ChSystem* sys) {
    m_sysMBS = sys;
    m_fsi_interface->AttachMultibodySystem(sys);
}

ChFsiFluidSystem& ChFsiSystem::GetFluidSystem() const {
    assert(m_sysCFD != nullptr);
    return *m_sysCFD;
}

ChSystem& ChFsiSystem::GetMultibodySystem() const {
    assert(m_sysMBS != nullptr);
    return *m_sysMBS;
}

ChFsiInterface& ChFsiSystem::GetFsiInterface() const {
    return *m_fsi_interface;
}

double ChFsiSystem::GetRtfCFD() const {
    if (!m_sysCFD)
        return 0;
    return m_sysCFD->GetRtf();
}

double ChFsiSystem::GetRtfMBD() const {
    if (!m_sysMBS)
        return 0;
    return m_sysMBS->GetRTF();
}

void ChFsiSystem::SetVerbose(bool verbose) {
    ChAssertAlways(m_fsi_interface);
    if (m_sysCFD)
        m_sysCFD->SetVerbose(verbose);
    m_fsi_interface->SetVerbose(verbose);
    m_verbose = verbose;
}

void ChFsiSystem::SetStepsizeMBD(double step) {
    m_step_MBD = step;
}

void ChFsiSystem::SetStepSizeCFD(double step) {
    m_step_CFD = step;
}

void ChFsiSystem::SetGravitationalAcceleration(const ChVector3d& gravity) {
    m_gravity = gravity;
    m_gravity_set = true;
    if (m_sysCFD)
        m_sysCFD->SetGravitationalAcceleration(gravity);
    if (m_sysMBS)
        m_sysMBS->SetGravitationalAcceleration(gravity);
}

void ChFsiSystem::SetFrameAcceleration(const ChVector3d& direction, std::shared_ptr<ChFunction> acceleration) {
    ChAssertAlways(direction.Length() > 0);
    m_frame_acc_dir = direction.GetNormalized();
    m_frame_acc = acceleration;
}

void ChFsiSystem::ApplyFrameAcceleration(double time) {
    // Use the multibody gravity as the gravitational acceleration, if never set explicitly; this is done at the first
    // call, before any effective gravity is set
    if (!m_gravity_set) {
        m_gravity = m_sysMBS->GetGravitationalAcceleration();
        m_gravity_set = true;
    }

    ChVector3d gravity = m_gravity - m_frame_acc->GetVal(time) * m_frame_acc_dir;
    m_sysCFD->SetGravitationalAcceleration(gravity);
    m_sysMBS->SetGravitationalAcceleration(gravity);
}

std::shared_ptr<FsiBody> ChFsiSystem::AddRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<ChBodyGeometry> geometry, bool check_embedded) {
    ChAssertAlways(m_fsi_interface);
    auto fsi_body = m_fsi_interface->AddRigidBody(body, geometry, check_embedded);
    m_sysCFD->OnAddRigidBody(fsi_body, check_embedded);
    return fsi_body;
}

#ifdef CHRONO_FEA

void ChFsiSystem::UseNodeDirections(NodeDirectionsMode mode) {
    // The FSI interface does not obtain exact node directions from the FEA meshes -> fall back on average directions
    if (mode == NodeDirectionsMode::EXACT)
        mode = NodeDirectionsMode::AVERAGE;
    ChAssertAlways(m_fsi_interface);
    ChDebugLog("uses direction data? " << (mode != NodeDirectionsMode::NONE));
    m_fsi_interface->UseNodeDirections(mode);
    if (m_sysCFD)
        m_sysCFD->UseNodeDirections(mode);
}

std::shared_ptr<FsiMesh1D> ChFsiSystem::AddFeaMesh1D(std::shared_ptr<fea::ChMesh> mesh, bool check_embedded) {
    // Search for contact surfaces associated with the FEA mesh
    for (const auto& surface : mesh->GetContactSurfaces()) {
        if (auto surface_segs = std::dynamic_pointer_cast<fea::ChContactSurfaceSegmentSet>(surface)) {
            if (!surface_segs->GetSegmentsXYZ().empty())
                return AddFeaMesh1D(surface_segs, check_embedded);
        }
    }

    // If no 1D surface contact found, create one with a default contact material and add segments from cable and beam
    // elements in the FEA mesh. Do not add the new contact surface to the mesh.
    ChContactMaterialData contact_material_data;
    auto surface_segs = chrono_types::make_shared<fea::ChContactSurfaceSegmentSet>(contact_material_data.CreateMaterial(ChContactMethod::SMC));
    surface_segs->AddAllSegments(*mesh, 0);

    // Return an empty pointer if the FEA mesh contains no 1D elements (cable or beam)
    return AddFeaMesh1D(surface_segs, check_embedded);
}

std::shared_ptr<FsiMesh2D> ChFsiSystem::AddFeaMesh2D(std::shared_ptr<fea::ChMesh> mesh, bool check_embedded) {
    // Search for contact surfaces associated with the FEA mesh
    for (const auto& surface : mesh->GetContactSurfaces()) {
        if (auto surface_mesh = std::dynamic_pointer_cast<fea::ChContactSurfaceMesh>(surface)) {
            if (!surface_mesh->GetTrianglesXYZ().empty())
                return AddFeaMesh2D(surface_mesh, check_embedded);
        }
    }

    // If no 2D surface contact found, create one with a default contact material and extract the boundary faces of the
    // FEA mesh. Do not add the new contact surface to the mesh.
    ChContactMaterialData contact_material_data;
    auto surface_mesh = chrono_types::make_shared<fea::ChContactSurfaceMesh>(contact_material_data.CreateMaterial(ChContactMethod::SMC));
    surface_mesh->AddFacesFromBoundary(*mesh, 0, true, false, false);  // do not include cable and beam elements

    // Return an empty pointer if the FEA mesh contains no 2D elements (shell or solid)
    return AddFeaMesh2D(surface_mesh, check_embedded);
}

std::shared_ptr<FsiMesh1D> ChFsiSystem::AddFeaMesh1D(std::shared_ptr<fea::ChContactSurfaceSegmentSet> surface, bool check_embedded) {
    ChAssertAlways(m_fsi_interface);

    // Only segments with XYZ nodes are coupled
    if (!surface || surface->GetSegmentsXYZ().empty())
        return nullptr;

    auto fsi_mesh1D = m_fsi_interface->AddFeaMesh1D(surface, check_embedded);
    m_sysCFD->OnAddFeaMesh1D(fsi_mesh1D, check_embedded);
    return fsi_mesh1D;
}

std::shared_ptr<FsiMesh2D> ChFsiSystem::AddFeaMesh2D(std::shared_ptr<fea::ChContactSurfaceMesh> surface, bool check_embedded) {
    ChAssertAlways(m_fsi_interface);

    // Only triangles with XYZ nodes are coupled
    if (!surface || surface->GetTrianglesXYZ().empty())
        return nullptr;

    auto fsi_mesh2D = m_fsi_interface->AddFeaMesh2D(surface, check_embedded);
    m_sysCFD->OnAddFeaMesh2D(fsi_mesh2D, check_embedded);
    return fsi_mesh2D;
}

#endif

void ChFsiSystem::Initialize() {
    ChAssertAlways(m_sysCFD);
    ChAssertAlways(m_fsi_interface);

    if (m_step_CFD < 0)
        m_step_CFD = m_sysCFD->GetStepSize();

    if (m_step_CFD < 0) {
        cout << "ERROR: Integration step size for fluid dynamics not set." << endl;
        throw std::runtime_error("Integration step size for fluid dynamics not set.");
    }

    if (m_step_MBD < 0) {
        m_step_MBD = m_step_CFD;
    }

    // Initialize the FSI interface and extract initial solid states
    m_fsi_interface->Initialize();

    std::vector<FsiBodyState> body_states;
#ifdef CHRONO_FEA
    std::vector<FsiMeshState> mesh1D_states;
    std::vector<FsiMeshState> mesh2D_states;
    m_fsi_interface->AllocateStateVectors(body_states, mesh1D_states, mesh2D_states);
    m_fsi_interface->StoreSolidStates(body_states, mesh1D_states, mesh2D_states);
#else
    m_fsi_interface->AllocateStateVectors(body_states);
    m_fsi_interface->StoreSolidStates(body_states);
#endif

    // Initialize fluid system with initial solid states
    m_sysCFD->SetStepSize(m_step_CFD);
#ifdef CHRONO_FEA
    m_sysCFD->Initialize(body_states, mesh1D_states, mesh2D_states);
#else
    m_sysCFD->Initialize(body_states);
#endif

    // Mark as initialized
    m_is_initialized = true;
}

const ChVector3d& ChFsiSystem::GetFsiBodyForce(size_t i) const {
    return m_fsi_interface->GetFsiBodyForce(i);
}

const ChVector3d& ChFsiSystem::GetFsiBodyTorque(size_t i) const {
    return m_fsi_interface->GetFsiBodyTorque(i);
}

void ChFsiSystem::AdvanceCFD(double step, double threshold) {
    double t = 0;
    constexpr double min_step = 1e-6;
    while (t < step) {
        // In case variable time step is not used - this will just return the step size

        double h = std::max<>(m_sysCFD->GetCurrentStepSize(), min_step);
        h = std::min<>(h, step - t);

        // double h_new = m_sysCFD.GetVariableStepSize();
        // double h = std::min<>(m_step_CFD, step - t);
        if (h <= threshold)
            break;
        m_sysCFD->DoStepDynamics(h);
        t += h;
    }
    m_timer_CFD = m_sysCFD->GetTimerStep();
}

void ChFsiSystem::AdvanceMBS(double step, double threshold) {
    double t = 0;
    if (m_MBD_callback) {
        m_MBD_callback->Advance(step, threshold);
    } else {
        while (t < step) {
            double h = std::min<>(m_step_MBD, step - t);
            if (h <= threshold)
                break;
            m_sysMBS->DoStepDynamics(h);
            t += h;
        }
    }
    m_timer_MBD = m_sysMBS->GetTimerStep();
}

void ChFsiSystem::DoStepDynamics(double step) {
    if (!m_is_initialized) {
        cout << "ERROR: FSI system not initialized!\n" << endl;
        throw std::runtime_error("FSI system not initialized!\n");
    }

    double factor = 1e-6;
    double threshold_CFD = factor * m_step_CFD;
    double threshold_MBD = factor * m_step_MBD;

    m_timer_step.reset();
    m_timer_FSI.reset();

    // With a prescribed frame acceleration, set the effective gravity for this step
    if (m_frame_acc)
        ApplyFrameAcceleration(m_time);

    if (m_coupling == CouplingScheme::CONCURRENT) {
        // Advance dynamics of the two phases.
        //   1. Advance the dynamics of the multibody system in a concurrent thread (does not block execution)
        //   2. Advance the dynamics of the fluid system (in the main thread)
        //   3. Wait for the MBS thread to finish execution.
        // Note that the fluid forces applied to the MBS over this step were evaluated from the solid states loaded
        // at the *previous* data exchange point.
        // An exception thrown by either phase propagates to the caller. If the fluid step throws, the destructor of
        // the future still waits for the MBS thread to finish; if the MBS step throws, get() rethrows its exception.
        m_timer_step.start();
        auto mbs = std::async(std::launch::async, &ChFsiSystem::AdvanceMBS, this, step, threshold_MBD);
        AdvanceCFD(step, threshold_CFD);
        mbs.get();
        m_timer_step.stop();

        // Data exchange between phases:
        //   1. [CFD -> MBS] Apply fluid forces and torques on FSI solids
        //   2. [MBS -> CFD] Load new solid phase states
        m_timer_FSI.start();
        m_sysCFD->OnExchangeSolidForces();
        m_fsi_interface->ExchangeSolidForces();
        m_fsi_interface->ExchangeSolidStates();
        m_sysCFD->OnExchangeSolidStates();
        m_timer_FSI.stop();
    } else {
        // Advance the dynamics of the two phases serially, exchanging data such that the fluid forces applied to the
        // MBS over this step are evaluated from the solid states at the beginning of this step.
        m_timer_step.start();

        // [MBS -> CFD] Load solid phase states at the beginning of the step
        m_timer_FSI.start();
        m_fsi_interface->ExchangeSolidStates();
        m_sysCFD->OnExchangeSolidStates();
        m_timer_FSI.stop();

        // Advance the dynamics of the fluid system, using the solid states just loaded
        AdvanceCFD(step, threshold_CFD);

        // [CFD -> MBS] Apply the fluid forces and torques that act on the FSI solids over this step
        m_timer_FSI.start();
        m_sysCFD->OnExchangeSolidForces();
        m_fsi_interface->ExchangeSolidForces();
        m_timer_FSI.stop();

        // Advance the dynamics of the multibody system, with those forces held constant over the step
        AdvanceMBS(step, threshold_MBD);

        m_timer_step.stop();
    }

    // Calculate RTF and MBD/CFD timer ratio
    m_RTF = m_timer_step() / step;
    if (m_timer_CFD > 0)
        m_ratio_MBD = m_timer_MBD / m_timer_CFD;

    // Update simulation time
    m_time += step;
}

}  // end namespace fsi
}  // end namespace chrono
