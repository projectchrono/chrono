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
// Authors: Radu Serban
// =============================================================================
//
// Base class for a track assembly which consists of one sprocket, one idler,
// a collection of track suspensions, a collection of rollers, and a collection
// of track shoes.
//
// The reference frame for a vehicle follows the ISO standard: Z-axis up, X-axis
// pointing forward, and Y-axis towards the left of the vehicle.
//
// =============================================================================

#include <cmath>

#include "chrono_vehicle/tracked_vehicle/ChTrackAssembly.h"

#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/input_output/ChOutputCSV.h"
#ifdef CHRONO_HAS_HDF5
    #include "chrono/input_output/ChOutputHDF5.h"
#endif

namespace chrono {
namespace vehicle {

ChTrackAssembly::ChTrackAssembly(const std::string& name, VehicleSide side)
    : ChPart(name), m_side(side) {}

// -----------------------------------------------------------------------------
// Get the complete state for the specified track shoe.
// -----------------------------------------------------------------------------
BodyState ChTrackAssembly::GetTrackShoeState(size_t id) const {
    BodyState state;

    state.pos = GetTrackShoePos(id);
    state.rot = GetTrackShoeRot(id);
    state.lin_vel = GetTrackShoeLinVel(id);
    state.ang_vel = GetTrackShoeAngVel(id);

    return state;
}

// -----------------------------------------------------------------------------
// Get the complete states for all track shoes.
// -----------------------------------------------------------------------------
void ChTrackAssembly::GetTrackShoeStates(BodyStates& states) const {
    size_t num_shoes = GetNumTrackShoes();
    assert(states.size() == num_shoes);

    for (size_t i = 0; i < num_shoes; ++i)
        states[i] = GetTrackShoeState(i);
}

// -----------------------------------------------------------------------------
// Initialize this track assembly subsystem.
// -----------------------------------------------------------------------------
void ChTrackAssembly::Initialize(std::shared_ptr<ChChassis> chassis, const ChVector3d& location, bool create_shoes) {
    m_parent = chassis;
    m_rel_loc = location;

    // Initialize the sprocket, idler, and brake
    GetSprocket()->Initialize(chassis, location + GetSprocketLocation(), this);
    m_brake->Initialize(chassis, GetSprocket());

    // Initialize the suspension subsystems
    for (size_t i = 0; i < m_suspensions.size(); ++i) {
        m_suspensions[i]->Initialize(chassis, location + GetRoadWhelAssemblyLocation(static_cast<int>(i)), this);
    }

    // Initialize the idler subsystem (after suspension, for idler templates that attach to a suspension arm)
    m_idler->Initialize(chassis, location + GetIdlerLocation(), this);

    // Initialize the roller subsystems (always attached to chassis body)
    for (size_t i = 0; i < m_rollers.size(); ++i) {
        m_rollers[i]->Initialize(chassis, chassis->GetBody(), location + GetRollerLocation(static_cast<int>(i)), this);
    }

    if (!create_shoes) {
        RemoveTrackShoes();
        return;
    }

    // Assemble the track. This positions all track shoes around the sprocket, road wheels, and idler
    // (implemented by derived classes)
    bool ccw = Assemble(chassis);

    // Loop over all track shoes
    // - allow them to connect themselves to their neighbor
    // - add terrain loads to chassis container (these are used only when co-simulating with external terrain)
    size_t num_shoes = GetNumTrackShoes();
    for (size_t i = 0; i < num_shoes; ++i) {
        auto this_shoe = GetTrackShoe(i);
        auto next_shoe = (i == num_shoes - 1) ? GetTrackShoe(0) : GetTrackShoe(i + 1);
        this_shoe->Connect(next_shoe, this, chassis.get(), ccw);
        auto fload = chrono_types::make_shared<ChLoadBodyForce>(this_shoe->GetShoeBody(), VNULL, false, VNULL, false);
        auto tload = chrono_types::make_shared<ChLoadBodyTorque>(this_shoe->GetShoeBody(), VNULL, false);
        fload->SetName(this_shoe->m_name + "_terrain_force");
        tload->SetName(this_shoe->m_name + "_terrain_torque");
        m_shoe_terrain_forces.push_back(fload);
        m_shoe_terrain_torques.push_back(tload);
        chassis->AddTerrainLoad(fload);
        chassis->AddTerrainLoad(tload);
    }

    // Mark as initialized
    ChPart::Initialize();
}

// -----------------------------------------------------------------------------

void ChTrackAssembly::InitializeInertiaProperties() {
    m_mass = 0;

    GetSprocket()->AddMass(m_mass);

    m_idler->AddMass(m_mass);

    for (auto& suspension : m_suspensions)
        suspension->AddMass(m_mass);

    for (auto& roller : m_rollers)
        roller->AddMass(m_mass);

    for (size_t i = 0; i < GetNumTrackShoes(); ++i)
        GetTrackShoe(i)->AddMass(m_mass);
}

void ChTrackAssembly::UpdateInertiaProperties() {
    m_xform = m_parent->GetTransform().TransformLocalToParent(ChFrame<>(m_rel_loc, QUNIT));

    ChVector3d com(0);
    ChMatrix33<> inertia(0);

    GetSprocket()->AddInertiaProperties(com, inertia);

    m_idler->AddInertiaProperties(com, inertia);

    for (auto& suspension : m_suspensions)
        suspension->AddInertiaProperties(com, inertia);

    for (auto& roller : m_rollers)
        roller->AddInertiaProperties(com, inertia);

    for (size_t i = 0; i < GetNumTrackShoes(); ++i)
        GetTrackShoe(i)->AddInertiaProperties(com, inertia);

    m_com.SetPos(GetTransform().TransformPointParentToLocal(com / GetMass()));
    m_com.SetRot(GetTransform().GetRot());

    const ChMatrix33<>& A = GetTransform().GetRotMat();
    m_inertia = A.transpose() * (inertia - CompositeInertia::InertiaShiftMatrix(com)) * A;
}

// -----------------------------------------------------------------------------

ChTrackSuspension::ForceTorque ChTrackAssembly::ReportSuspensionForce(size_t id) const {
    return m_suspensions[id]->ReportSuspensionForce();
}

double ChTrackAssembly::ReportTrackLength() const {
    if (GetTrackShoe(0))
        return GetTrackShoe(0)->GetPitch() * GetNumTrackShoes();
    return 0;
}

// -----------------------------------------------------------------------------

void ChTrackAssembly::SetSprocketVisualizationType(VisualizationType vis) {
    GetSprocket()->SetVisualizationType(vis);
}

void ChTrackAssembly::SetIdlerVisualizationType(VisualizationType vis) {
    GetIdler()->SetVisualizationType(vis);
}

void ChTrackAssembly::SetIdlerWheelVisualizationType(VisualizationType vis) {
    GetIdler()->GetIdlerWheel()->SetVisualizationType(vis);
}

void ChTrackAssembly::SetSuspensionVisualizationType(VisualizationType vis) {
    for (size_t i = 0; i < m_suspensions.size(); ++i) {
        m_suspensions[i]->SetVisualizationType(vis);
    }
}

void ChTrackAssembly::SetRoadWheelVisualizationType(VisualizationType vis) {
    for (size_t i = 0; i < m_suspensions.size(); ++i) {
        m_suspensions[i]->GetRoadWheel()->SetVisualizationType(vis);
    }
}

void ChTrackAssembly::SetRollerVisualizationType(VisualizationType vis) {
    for (size_t i = 0; i < m_rollers.size(); ++i) {
        m_rollers[i]->SetVisualizationType(vis);
    }
}

void ChTrackAssembly::SetTrackShoeVisualizationType(VisualizationType vis) {
    SetVisualizationType(vis);
    for (size_t i = 0; i < GetNumTrackShoes(); ++i) {
        GetTrackShoe(i)->SetVisualizationType(vis);
    }
}

// -----------------------------------------------------------------------------

// Update the state of this track assembly at the current time.
// -----------------------------------------------------------------------------
void ChTrackAssembly::Synchronize(double time, double braking) {
    // Zero out applied torque on sprocket axle
    GetSprocket()->m_axle->SetAppliedLoad(0.0);

    // Apply braking input
    m_brake->Synchronize(time, braking);
}

void ChTrackAssembly::Synchronize(double time, double braking, const TerrainForces& shoe_forces) {
    Synchronize(time, braking);

    // Apply track shoe forces
    for (size_t i = 0; i < GetNumTrackShoes(); ++i) {
        m_shoe_terrain_forces[i]->SetForce(shoe_forces[i].force, false);
        m_shoe_terrain_forces[i]->SetApplicationPoint(shoe_forces[i].point, false);
        m_shoe_terrain_torques[i]->SetTorque(shoe_forces[i].moment, false);
    }
}

void ChTrackAssembly::Advance(double step) {
    m_brake->Advance(step);
}

// -----------------------------------------------------------------------------

void ChTrackAssembly::SetOutput(bool state) {
    m_output = state;
    GetSprocket()->SetOutput(state);
    m_brake->SetOutput(state);
    m_idler->SetOutput(state);
    for (auto suspension : m_suspensions)
        suspension->SetOutput(state);
    for (auto roller : m_rollers)
        roller->SetOutput(state);
    if (GetNumTrackShoes() > 0)
        GetTrackShoe(0)->SetOutput(state);
}

// -----------------------------------------------------------------------------

std::vector<std::shared_ptr<ChBody>> ChTrackAssembly::GetBodyList() const {
    std::vector<std::shared_ptr<ChBody>> bodies;

    {
        auto b = GetSprocket()->GetBodyList();
        bodies.insert(bodies.end(), b.begin(), b.end());
    }

    {
        auto b = m_idler->GetBodyList();
        bodies.insert(bodies.end(), b.begin(), b.end());
    }

    for (auto& suspension : m_suspensions) {
        auto b = suspension->GetBodyList();
        bodies.insert(bodies.end(), b.begin(), b.end());
    }

    for (auto& roller : m_rollers) {
        auto b = roller->GetBodyList();
        bodies.insert(bodies.end(), b.begin(), b.end());
    }

    for (size_t i = 0; i < GetNumTrackShoes(); ++i) {
        auto b = GetTrackShoe(i)->GetBodyList();
        bodies.insert(bodies.end(), b.begin(), b.end());
    }

    return bodies;
}

// -----------------------------------------------------------------------------

void ChTrackAssembly::ExportComponentList(rapidjson::Document& jsonDocument) const {
    ChPart::ExportComponentList(jsonDocument);

    jsonDocument.AddMember("number shoes", static_cast<int>(GetNumTrackShoes()), jsonDocument.GetAllocator());

    {
        rapidjson::Document jsonSubDocument(&jsonDocument.GetAllocator());
        jsonSubDocument.SetObject();
        GetSprocket()->ExportComponentList(jsonSubDocument);
        jsonDocument.AddMember("sprocket", jsonSubDocument, jsonDocument.GetAllocator());
    }

    {
        rapidjson::Document jsonSubDocument(&jsonDocument.GetAllocator());
        jsonSubDocument.SetObject();
        m_brake->ExportComponentList(jsonSubDocument);
        jsonDocument.AddMember("brake", jsonSubDocument, jsonDocument.GetAllocator());
    }

    {
        rapidjson::Document jsonSubDocument(&jsonDocument.GetAllocator());
        jsonSubDocument.SetObject();
        m_idler->ExportComponentList(jsonSubDocument);
        jsonDocument.AddMember("idler", jsonSubDocument, jsonDocument.GetAllocator());
    }

    rapidjson::Value suspArray(rapidjson::kArrayType);
    for (auto suspension : m_suspensions) {
        rapidjson::Document jsonSubDocument(&jsonDocument.GetAllocator());
        jsonSubDocument.SetObject();
        suspension->ExportComponentList(jsonSubDocument);
        suspArray.PushBack(jsonSubDocument, jsonDocument.GetAllocator());
    }
    jsonDocument.AddMember("suspensions", suspArray, jsonDocument.GetAllocator());

    rapidjson::Value rollerArray(rapidjson::kArrayType);
    for (auto roller : m_rollers) {
        rapidjson::Document jsonSubDocument(&jsonDocument.GetAllocator());
        jsonSubDocument.SetObject();
        roller->ExportComponentList(jsonSubDocument);
        rollerArray.PushBack(jsonSubDocument, jsonDocument.GetAllocator());
    }
    jsonDocument.AddMember("rollers", rollerArray, jsonDocument.GetAllocator());

    if (GetNumTrackShoes() > 0) {
        rapidjson::Document jsonSubDocument(&jsonDocument.GetAllocator());
        jsonSubDocument.SetObject();
        GetTrackShoe(0)->ExportComponentList(jsonSubDocument);
        jsonDocument.AddMember("shoe 0", jsonSubDocument, jsonDocument.GetAllocator());
    }
}

// -----------------------------------------------------------------------------

void ChTrackAssembly::InitializeOutput(ChOutput::Format output_format, ChOutput::Mode out_mode, const std::string& out_dir, const std::string& out_name) {
    // Resize output structures
    m_out_suspensions.resize(m_suspensions.size());
    m_out_rollers.resize(m_rollers.size());

    // For each vehicle subsystem, collect components from their parts
    m_out_sprocket.comp.push_back(&GetSprocket()->GetComponents());
    m_out_brake.comp.push_back(&m_brake->GetComponents());
    m_out_idler.comp.push_back(&m_idler->GetComponents());
    m_out_idler.comp.push_back(&m_idler->GetIdlerWheel()->GetComponents());
    if (GetNumTrackShoes() > 0)
        m_out_shoe.comp.push_back(&GetTrackShoe(0)->GetComponents());
    for (size_t i = 0; i < m_suspensions.size(); i++) {
        m_out_suspensions[i].comp.push_back(&m_suspensions[i]->GetComponents());
        m_out_suspensions[i].comp.push_back(&m_suspensions[i]->GetRoadWheel()->GetComponents());
    }
    for (size_t i = 0; i < m_rollers.size(); i++)
        m_out_rollers[i].comp.push_back(&m_rollers[i]->GetComponents());

    // For each vehicle subsystem, create its output DB
    switch (output_format) {
        case ChOutput::Format::ASCII:
            m_out_sprocket.db = chrono_types::make_unique<ChOutputASCII>(out_dir, out_name + "_sprocket", out_mode);
            m_out_brake.db = chrono_types::make_unique<ChOutputASCII>(out_dir, out_name + "_brake", out_mode);
            m_out_idler.db = chrono_types::make_unique<ChOutputASCII>(out_dir, out_name + "_idler", out_mode);
            if (GetNumTrackShoes() > 0)
                m_out_shoe.db = chrono_types::make_unique<ChOutputASCII>(out_dir, out_name + "_shoe_0", out_mode);
            for (size_t i = 0; i < m_suspensions.size(); i++)
                m_out_suspensions[i].db = chrono_types::make_unique<ChOutputASCII>(out_dir, out_name + "_suspension_" + std::to_string(i), out_mode);
            for (size_t i = 0; i < m_rollers.size(); i++)
                m_out_rollers[i].db = chrono_types::make_unique<ChOutputASCII>(out_dir, out_name + "_roller_" + std::to_string(i), out_mode);
            break;
        case ChOutput::Format::CSV:
            m_out_sprocket.db = chrono_types::make_unique<ChOutputCSV>(out_dir, out_name + "_sprocket");
            m_out_brake.db = chrono_types::make_unique<ChOutputCSV>(out_dir, out_name + "_brake");
            m_out_idler.db = chrono_types::make_unique<ChOutputCSV>(out_dir, out_name + "_idler");
            if (GetNumTrackShoes() > 0)
                m_out_shoe.db = chrono_types::make_unique<ChOutputCSV>(out_dir, out_name + "_shoe_0");
            for (size_t i = 0; i < m_suspensions.size(); i++)
                m_out_suspensions[i].db = chrono_types::make_unique<ChOutputCSV>(out_dir, out_name + "_suspension_" + std::to_string(i));
            for (size_t i = 0; i < m_rollers.size(); i++)
                m_out_rollers[i].db = chrono_types::make_unique<ChOutputCSV>(out_dir, out_name + "_roller_" + std::to_string(i));
            break;
        case ChOutput::Format::HDF5:
#ifdef CHRONO_HAS_HDF5
            m_out_sprocket.db = chrono_types::make_unique<ChOutputHDF5>(out_dir, out_name + "_sprocket", out_mode);
            m_out_brake.db = chrono_types::make_unique<ChOutputHDF5>(out_dir, out_name + "_brake", out_mode);
            m_out_idler.db = chrono_types::make_unique<ChOutputHDF5>(out_dir, out_name + "_idler", out_mode);
            if (GetNumTrackShoes() > 0)
                m_out_shoe.db = chrono_types::make_unique<ChOutputHDF5>(out_dir, out_name + "_shoe_0", out_mode);
            for (size_t i = 0; i < m_suspensions.size(); i++)
                m_out_suspensions[i].db = chrono_types::make_unique<ChOutputHDF5>(out_dir, out_name + "_suspension_" + std::to_string(i), out_mode);
            for (size_t i = 0; i < m_rollers.size(); i++)
                m_out_rollers[i].db = chrono_types::make_unique<ChOutputHDF5>(out_dir, out_name + "_roller_" + std::to_string(i), out_mode);
#endif
            break;
    }
}

void ChTrackAssembly::WriteOutput(int frame, double time) const {
    m_out_sprocket.Write(frame, time);

    m_out_brake.Write(frame, time);

    m_out_idler.Write(frame, time);

    for (size_t i = 0; i < m_suspensions.size(); i++)
        m_out_suspensions[i].Write(frame, time);

    for (size_t i = 0; i < m_rollers.size(); i++)
        m_out_rollers[i].Write(frame, time);

    if (GetNumTrackShoes() > 0)
        m_out_shoe.Write(frame, time);
}

// -----------------------------------------------------------------------------

void ChTrackAssembly::SaveCheckpoint(ChCheckpoint& database) const {
    ChPart::SaveCheckpoint(database);

    GetSprocket()->SaveCheckpoint(database);

    m_brake->SaveCheckpoint(database);

    m_idler->SaveCheckpoint(database);

    for (const auto& suspension : m_suspensions) {
        suspension->SaveCheckpoint(database);
        suspension->GetRoadWheel()->SaveCheckpoint(database);
    }

    for (const auto roller : m_rollers) {
        roller->SaveCheckpoint(database);
    }

    for (int i = 0; i < GetNumTrackShoes(); i++) {
        GetTrackShoe(0)->SaveCheckpoint(database);
    }
}

void ChTrackAssembly::LoadCheckpoint(ChCheckpoint& database) {
    ChPart::LoadCheckpoint(database);

    GetSprocket()->LoadCheckpoint(database);

    m_brake->LoadCheckpoint(database);

    m_idler->LoadCheckpoint(database);

    for (const auto& suspension : m_suspensions) {
        suspension->LoadCheckpoint(database);
        suspension->GetRoadWheel()->LoadCheckpoint(database);
    }

    for (const auto roller : m_rollers) {
        roller->LoadCheckpoint(database);
    }

    for (int i = 0; i < GetNumTrackShoes(); i++) {
        GetTrackShoe(0)->LoadCheckpoint(database);
    }
}

// -----------------------------------------------------------------------------
// Log constraint violations
// -----------------------------------------------------------------------------
void ChTrackAssembly::LogConstraintViolations() {
    std::cout << "SPROCKET constraint violations\n";
    GetSprocket()->LogConstraintViolations();
    std::cout << "IDLER constraint violations\n";
    m_idler->LogConstraintViolations();
    for (size_t i = 0; i < m_suspensions.size(); i++) {
        std::cout << "SUSPENSION #" << i << " constraint violations\n";
        m_suspensions[i]->LogConstraintViolations();
    }
    for (size_t i = 0; i < m_rollers.size(); i++) {
        std::cout << "ROLLER #" << i << " constraint violations\n";
        m_rollers[i]->LogConstraintViolations();
    }
}

}  // end namespace vehicle
}  // end namespace chrono
