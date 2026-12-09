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
// Authors: Alessandro Tasora
// =============================================================================

#include <cstdlib>
#include <algorithm>

#include "chrono/physics/ChFeeder.h"
#include "chrono/physics/ChSystem.h"

#include "chrono/physics/ChContactContainerNSC.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChFeeder)

ChFeeder::ChFeeder() {
    v_x = 0;
    v_y = 0;
    v_z = 0;
    w_x = 0;
    w_y = 0;
    w_z = 0;
}

ChFeeder::ChFeeder(const ChFeeder& other) : ChPhysicsItem(other) {
    feeder = other.feeder;
    reference = other.reference;
    v_x = other.v_x;
    v_y = other.v_y;
    v_z = other.v_z;
    w_x = other.w_x;
    w_y = other.w_y;
    w_z = other.w_z;
}

ChFeeder::~ChFeeder() {}

void ChFeeder::SetFeederVibration(ChFrame<> ref, double vx, double vy, double vz, double wx, double wy, double wz) {
    reference = ref;
    v_x = vx;
    v_y = vy;
    v_z = vz;
    w_x = wx;
    w_y = wy;
    w_z = wz;
}

void ChFeeder::GetFeederVibration(ChFrame<>& ref,
                                  double& vx,
                                  double& vy,
                                  double& vz,
                                  double& wx,
                                  double& wy,
                                  double& wz) {
    ref = reference;
    vx = v_x;
    vy = v_y;
    vz = v_z;
    wx = w_x;
    wy = w_y;
    wz = w_z;
}

void ChFeeder::IntLoadConstraint_Ct(const unsigned int off, ChVectorDynamic<>& Qc, const double c, const double c_vel) {
    // This feeder class works only if the contact container is of NSC type because we are going to modify the Ct =
    // dC/dt component of the constraints; the SMC contacts do not have it.

    if (auto mcontainer = std::dynamic_pointer_cast<ChContactContainerNSC>(this->system->GetContactContainer())) {
        // A class for iterating all over the NSC contacts. We assume that these have been already initialized and that
        // their offset is already set via some bookkeeping.
        class MyContactCallback : public ChContactContainer::ReportContactCallback {
          public:
            ChFeeder* myfeeder;
            ChVectorDynamic<>* Qc;
            double c;
            // State offset of the contacts: the container's offset plus a running
            // count in the container's own order (sliding contacts with 3 rows first, then rolling ones with
            // 6), instead of the solver-descriptor offset, which is stale here and only equals the state
            // offset when no other constraints precede the contacts
            unsigned int base = 0;
            unsigned int n_sliding = 0;
            unsigned int k = 0;

            virtual ~MyContactCallback() {}

            // Callback used to report contact points already added to the container.
            // If it returns false, the contact scanning will be stopped.
            virtual bool OnReportContact(
                const ChVector3d& pA,             // contact pA
                const ChVector3d& pB,             // contact pB
                const ChMatrix33<>& plane_coord,  // contact frame (X direction is contact normal)
                double distance,                  // contact distance
                double eff_radius,                // effective radius of curvature at contact
                const ChVector3d& react_forces,   // react. forces (if already computed), expressed in 'plane_coord'
                const ChVector3d& react_torques,  // react.torques, if rolling friction (if already computed)
                ChContactable* contactobjA,       // first contactable object (may be nullptr)
                ChContactable* contactobjB,       // second contactable object (may be nullptr)
                int offset                        // offset of first constraint (normal component)
                ) override {
                // Modify the Ct term in Qc only if the contact is touching a feeder object:
                if ((myfeeder->GetFeederObject().get() == contactobjA) ||
                    (myfeeder->GetFeederObject().get() == contactobjB)) {
                    // position of contact respect to the vibration mode reference, defining the screw motion
                    ChVector3d local_rad = myfeeder->reference.TransformPointParentToLocal(pB);
                    // speed of the contact point, on the feeder (can be +/-), given the six values of the eigenvector
                    // screw motion
                    ChVector3d local_pseudovel =
                        ChVector3d(myfeeder->v_x, myfeeder->v_y, myfeeder->v_z) +
                        Vcross(ChVector3d(myfeeder->w_x, myfeeder->w_y, myfeeder->w_z), local_rad);
                    ChVector3d pseudovel = myfeeder->reference.TransformDirectionLocalToParent(local_pseudovel);
                    // speed in the reference of the contact
                    ChVector3d contact_pseudovel = plane_coord.transpose() * pseudovel;

                    // The -Ct term to impose in the constraint.
                    // Note on signs: the Ct term should be negative for imposing positive contact-relative velocity,
                    // because of sign conventions in chrono.
                    ChVector3d contact_Ct;

                    // Heuristic formula: compute the tangential imposed speed, assuming other object is hit/moved only
                    // in ascending direction, and assuming the speed is constant in all ascending phase (whereas it
                    // would be sinusoidal in reality, but would need some info on which point of the sinusoid, on
                    // average, is hit, and this might require some statistical data or some info like gravity
                    // acceleration and frequency, which are not needed in the simple formula below)

                    if (contact_pseudovel.x() >= 0)
                        contact_Ct = -contact_pseudovel;
                    else
                        contact_Ct = contact_pseudovel;

                    // Final touch: set the normal component of Ct as zero, to avoid unnecessary "pop corn" effect, that
                    // should tend to zero anyway in high frequency feeders:
                    contact_Ct.x() = 0;

                    // Write the Ct term in the Qc vector, as required by IntLoadConstraint_Ct
                    // added to (not overwriting) the C/h terms already loaded in Qc
                    unsigned int so = base + (k < n_sliding ? 3 * k : 3 * n_sliding + 6 * (k - n_sliding));
                    (*Qc)(so) += contact_Ct.x() * c;      // Ct =dC/dt term, N normal direction (
                    (*Qc)(so + 1) += contact_Ct.y() * c;  // Ct =dC/dt term, Tu direction
                    (*Qc)(so + 2) += contact_Ct.z() * c;  // Ct =dC/dt term, Tv direction
                }
                (void)offset;
                k++;
                return true;
            }
        };

        auto callback = chrono_types::make_shared<MyContactCallback>();
        callback->myfeeder = this;
        callback->Qc = &Qc;
        callback->c = c;
        callback->base = mcontainer->GetOffset_L();
        callback->n_sliding = mcontainer->GetNumContactsSliding();

        mcontainer->ReportAllContacts(callback);
    }
}

void ChFeeder::Update(double time, UpdateFlags update_flags) {
    // inherit parent class function
    ChPhysicsItem::Update(time, update_flags);
}

void ChFeeder::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChFeeder>();

    // serialize parent class
    ChPhysicsItem::ArchiveOut(archive_out);

    // serialize all member data:
    // archive_out << CHNVP(feeder);
    archive_out << CHNVP(reference);
    archive_out << CHNVP(v_x);
    archive_out << CHNVP(v_y);
    archive_out << CHNVP(v_z);
    archive_out << CHNVP(w_x);
    archive_out << CHNVP(w_y);
    archive_out << CHNVP(w_z);
}

void ChFeeder::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChFeeder>();

    // deserialize parent class
    ChPhysicsItem::ArchiveIn(archive_in);

    // stream in all member data:
    // archive_in >> CHNVP(feeder);
    archive_in >> CHNVP(reference);
    archive_in >> CHNVP(v_x);
    archive_in >> CHNVP(v_y);
    archive_in >> CHNVP(v_z);
    archive_in >> CHNVP(w_x);
    archive_in >> CHNVP(w_y);
    archive_in >> CHNVP(w_z);
}

}  // end namespace chrono
