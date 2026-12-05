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
// Authors: Alessandro Tasora, Radu Serban
// =============================================================================

#include "chrono/physics/ChPhysicsItem.h"
#include "chrono/physics/ChSystem.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChPhysicsItem)

ChPhysicsItem::ChPhysicsItem() : system(nullptr), offset_x(0), offset_w(0), offset_L(0), m_init_stage(InitPhase::NONE) {}

ChPhysicsItem::ChPhysicsItem(const ChPhysicsItem& other) : ChObj(other) {
    // Do not copy the system; this is initialized at insertion time
    system = nullptr;
    offset_x = other.offset_x;
    offset_w = other.offset_w;
    offset_L = other.offset_L;
    // A copy is not initialized; it records its own reference configuration
    m_init_stage = InitPhase::NONE;
}

ChPhysicsItem::~ChPhysicsItem() {
    // Note that this might remove collision model from system
    SetSystem(nullptr);
}

void ChPhysicsItem::SetSystem(ChSystem* m_system) {
    system = m_system;
}

ChAABB ChPhysicsItem::GetTotalAABB() const {
    return ChAABB();
}

ChVector3d ChPhysicsItem::GetCenter() const {
    auto bbox = GetTotalAABB();
    return (bbox.min + bbox.max) * 0.5;
}

void ChPhysicsItem::InitializePhase(InitPhase phase) {
    if (phase == InitPhase::STATE && m_init_stage == InitPhase::NONE)
        InitializePhase(InitPhase::STRUCTURE);

    if (m_init_stage < phase) {
        if (phase == InitPhase::STRUCTURE)
            SetupInitial();
        else if (phase == InitPhase::STATE)
            SetupInitialState();
        m_init_stage = phase;
    }

    InitializeChildren(phase);
}

void ChPhysicsItem::ResetInitialization() {
    m_init_stage = InitPhase::NONE;
    SetInitializationPending();
}

void ChPhysicsItem::SetInitializationPending() {
    if (system)
        system->m_items_pending = true;
}

void ChPhysicsItem::Update(double time, UpdateFlags update_flags) {
    ChObj::Update(time, update_flags);
}

void ChPhysicsItem::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChPhysicsItem>();

    // serialize parent class
    ChObj::ArchiveOut(archive_out);

    // serialize all member data:
    // archive_out << CHNVP(system); ***TODO***
    // archive_out << CHNVP(offset_x);
    // archive_out << CHNVP(offset_w);
    // archive_out << CHNVP(offset_L);
}

/// Method to allow de serialization of transient data from archives.
void ChPhysicsItem::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChPhysicsItem>();

    // deserialize parent class
    ChObj::ArchiveIn(archive_in);

    // A deserialized item is not initialized
    m_init_stage = InitPhase::NONE;

    // stream in all member data:
    // archive_in >> CHNVP(system); ***TODO***
    // archive_in >> CHNVP(offset_x);
    // archive_in >> CHNVP(offset_w);
    // archive_in >> CHNVP(offset_L);
}

}  // end namespace chrono
