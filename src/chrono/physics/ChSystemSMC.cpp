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
// Authors: Radu Serban, Alessandro Tasora
// =============================================================================
//
// Physical system in which contact is modeled using a smooth (penalty-based)
// method.
//
// =============================================================================

#include <limits>

#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChContactContainerSMC.h"

#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChIterativeSolverLS.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChSystemSMC)

ChSystemSMC::ChSystemSMC(const std::string& name)
    : ChSystem(name),
      m_use_mat_props(true),
      m_contact_model(Hertz),
      m_adhesion_model(AdhesionForceModel::Constant),
      m_tdispl_model(OneStep),
      m_stiff_contact(false),
      m_force_algo(new ChDefaultContactForceTorqueSMC) {
    // Set default solver
    SetSolverType(ChSolver::Type::PSOR);

    // Set default contact container
    contact_container = chrono_types::make_shared<ChContactContainerSMC>();
    contact_container->SetSystem(this);

    // For default SMC there is no need to create contacts 'in advance'
    // when models are closer than the safety envelope, so set default envelope to 0
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);

    m_minSlipVelocity = 1e-4;
    m_characteristicVelocity = 1;
}

ChSystemSMC::ChSystemSMC(const ChSystemSMC& other) : ChSystem(other) {
    m_use_mat_props = other.m_use_mat_props;
    m_contact_model = other.m_contact_model;
    m_adhesion_model = other.m_adhesion_model;
    m_tdispl_model = other.m_tdispl_model;
    m_stiff_contact = other.m_stiff_contact;
    m_minSlipVelocity = other.m_minSlipVelocity;
    m_characteristicVelocity = other.m_characteristicVelocity;

    // Note that the contact container and the force algorithm are not copied, but rather new default ones are created.
    contact_container = chrono_types::make_shared<ChContactContainerSMC>();
    contact_container->SetSystem(this);
    m_force_algo = chrono_types::make_unique<ChDefaultContactForceTorqueSMC>();
}

void ChSystemSMC::SetContactContainer(std::shared_ptr<ChContactContainer> container) {
    if (std::dynamic_pointer_cast<ChContactContainerSMC>(container))
        ChSystem::SetContactContainer(container);
}

void ChSystemSMC::SetSlipVelocityThreshold(double vel) {
    m_minSlipVelocity = std::max(vel, std::numeric_limits<double>::epsilon());
}

void ChSystemSMC::SetContactForceTorqueAlgorithm(std::unique_ptr<ChContactForceTorqueSMC>&& algorithm) {
    m_force_algo = std::move(algorithm);
}


CH_ENUM_MAPPER_BEGIN(ChSystemSMC_ContactForceModel_mapper, ChSystemSMC::ContactForceModel)
CH_ENUM_VAL(Hooke)
CH_ENUM_VAL(Hertz)
CH_ENUM_VAL(PlainCoulomb)
CH_ENUM_VAL(Flores)
CH_ENUM_MAPPER_END(ChSystemSMC_ContactForceModel_mapper)

CH_ENUM_MAPPER_BEGIN(ChSystemSMC_AdhesionForceModel_mapper, ChSystemSMC::AdhesionForceModel)
CH_ENUM_VAL(Constant)
CH_ENUM_VAL(DMT)
CH_ENUM_VAL(Perko)
CH_ENUM_MAPPER_END(ChSystemSMC_AdhesionForceModel_mapper)

CH_ENUM_MAPPER_BEGIN(ChSystemSMC_TangentialDisplacementModel_mapper, ChSystemSMC::TangentialDisplacementModel)
CH_ENUM_VAL(None)
CH_ENUM_VAL(OneStep)
CH_ENUM_VAL(MultiStep)
CH_ENUM_MAPPER_END(ChSystemSMC_TangentialDisplacementModel_mapper)


void ChSystemSMC::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChSystemSMC>();

    // serialize parent class
    ChSystem::ArchiveOut(archive_out);

    // serialize all member data:
    archive_out << CHNVP(m_use_mat_props);
    archive_out << CHNVP(m_minSlipVelocity);
    archive_out << CHNVP(m_characteristicVelocity);
    archive_out << CHNVP(ChSystemSMC_ContactForceModel_mapper(m_contact_model), "contact_model");
    archive_out << CHNVP(ChSystemSMC_AdhesionForceModel_mapper(m_adhesion_model), "adhesion_model");
    archive_out << CHNVP(ChSystemSMC_TangentialDisplacementModel_mapper(m_tdispl_model), "tangential_model");
    //// TODO  complete...
}

/// Method to allow de serialization of transient data from archives.
void ChSystemSMC::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChSystemSMC>();

    // deserialize parent class
    ChSystem::ArchiveIn(archive_in);

    // stream in all member data:
    archive_in >> CHNVP(m_use_mat_props);
    archive_in >> CHNVP(m_minSlipVelocity);
    archive_in >> CHNVP(m_characteristicVelocity);
    archive_in >> CHNVP(ChSystemSMC_ContactForceModel_mapper(m_contact_model), "contact_model");
    archive_in >> CHNVP(ChSystemSMC_AdhesionForceModel_mapper(m_adhesion_model), "adhesion_model");
    archive_in >> CHNVP(ChSystemSMC_TangentialDisplacementModel_mapper(m_tdispl_model), "tangential_model");
    //// TODO  complete...

    // Recompute statistics, offsets, etc.
    this->Setup();
}

}  // end namespace chrono
