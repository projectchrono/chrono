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

#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChForce.h"

namespace chrono {

// Register into the object factory, to enable run-time dynamic creation and persistence
CH_FACTORY_REGISTER(ChForce)

ChForce::ChForce()
    : Body(nullptr),
      mode(FORCE),
      frame(BODY),
      align(BODY_DIR),
      app_point_abs(VNULL),
      app_point_rel(VNULL),
      restpos(VNULL),
      force_magnitude(0),
      vdir(VECT_X),
      vreldir(VECT_X),
      force(VNULL),
      relforce(VNULL) {
    modulation = chrono_types::make_shared<ChFunctionConst>(1);
    move_x = chrono_types::make_shared<ChFunctionConst>(0);
    move_y = chrono_types::make_shared<ChFunctionConst>(0);
    move_z = chrono_types::make_shared<ChFunctionConst>(0);
    f_x = chrono_types::make_shared<ChFunctionConst>(0);
    f_y = chrono_types::make_shared<ChFunctionConst>(0);
    f_z = chrono_types::make_shared<ChFunctionConst>(0);
}

ChForce::ChForce(const ChForce& other) : ChObj(other) {
    Body = other.Body;

    force_magnitude = other.force_magnitude;
    force = other.force;
    relforce = other.relforce;
    vdir = other.vdir;
    vreldir = other.vreldir;
    app_point_abs = other.app_point_abs;
    app_point_rel = other.app_point_rel;
    restpos = other.restpos;
    align = other.align;
    frame = other.frame;
    mode = other.mode;

    ChTime = other.ChTime;

    Qf = other.Qf;

    modulation = std::shared_ptr<ChFunction>(other.modulation->Clone());

    move_x = std::shared_ptr<ChFunction>(other.move_x->Clone());
    move_y = std::shared_ptr<ChFunction>(other.move_y->Clone());
    move_z = std::shared_ptr<ChFunction>(other.move_z->Clone());

    f_x = std::shared_ptr<ChFunction>(other.f_x->Clone());
    f_y = std::shared_ptr<ChFunction>(other.f_y->Clone());
    f_z = std::shared_ptr<ChFunction>(other.f_z->Clone());
}

void ChForce::SetFrame(ReferenceFrame ref_frame) {
    frame = ref_frame;
    SetApplicationPointAbs(app_point_abs);
}

void ChForce::SetApplicationPointAbs(const ChVector3d& mypoint) {
    // abs pos
    app_point_abs = mypoint;
    // rel pos
    app_point_rel = GetBody()->TransformPointParentToLocal(app_point_abs);

    // computes initial rest position.
    ChVector3d displace = VNULL;
    if (move_x)
        displace.x() = move_x->GetVal(ChTime);
    if (move_y)
        displace.y() = move_y->GetVal(ChTime);
    if (move_z)
        displace.z() = move_z->GetVal(ChTime);

    switch (frame) {
        case WORLD:
            restpos = Vsub(app_point_abs, displace);
            break;
        case BODY:
            restpos = Vsub(app_point_rel, displace);
            break;
    }
}

void ChForce::SetApplicationPointRel(const ChVector3d& myrelpoint) {
    // rel pos
    app_point_rel = myrelpoint;
    // abs pos
    app_point_abs = GetBody()->TransformPointLocalToParent(app_point_rel);

    // computes initial rest position.
    ChVector3d displace = VNULL;
    if (move_x)
        displace.x() = move_x->GetVal(ChTime);
    if (move_y)
        displace.y() = move_y->GetVal(ChTime);
    if (move_z)
        displace.z() = move_z->GetVal(ChTime);

    switch (frame) {
        case WORLD:
            restpos = Vsub(app_point_abs, displace);
            break;
        case BODY:
            restpos = Vsub(app_point_rel, displace);
            break;
    }
}

void ChForce::SetDirAbs(const ChVector3d& newf) {
    vdir = Vnorm(newf);
    vreldir = GetBody()->TransformDirectionParentToLocal(vdir);
    UpdateState();  // update also F
}

void ChForce::SetDirRel(const ChVector3d& newf) {
    vreldir = Vnorm(newf);
    vdir = GetBody()->TransformDirectionLocalToParent(vreldir);
    UpdateState();  // update also F
}

void ChForce::SetForceMagnitude(double newf) {
    force_magnitude = newf;
    UpdateState();  // update also F
}

void ChForce::GetBodyForceTorque(ChVector3d& body_force, ChVector3d& body_torque) const {
    switch (mode) {
        case FORCE: {
            body_force = force;  // Fb = F.w
            ChStarMatrix33<> Xpos(app_point_rel);
            body_torque = -(Xpos.transpose() * relforce);  // Mb = - [u]'[A]'F,w   = - [u]'F,l
            break;
        }
        case TORQUE: {
            body_force = VNULL;      // Fb = 0;
            body_torque = relforce;  // Mb = [A]'F,w   = F,l
            break;
        }
        default:
            break;
    }
}

void ChForce::UpdateState() {
    ChBody* my_body;
    double modforce;
    ChVector3d vectforce;
    ChVector3d vmotion;
    ChVector3d xyzforce;

    my_body = GetBody();

    // ====== Update the position of point of application

    vmotion = VNULL;
    if (move_x)
        vmotion.x() = move_x->GetVal(ChTime);
    if (move_y)
        vmotion.y() = move_y->GetVal(ChTime);
    if (move_z)
        vmotion.z() = move_z->GetVal(ChTime);

    switch (frame) {
        case WORLD:
            app_point_abs = Vadd(restpos, vmotion);                               // Uw
            app_point_rel = my_body->TransformPointParentToLocal(app_point_abs);  // Uo1 = [A]'(Uw-Xo1)
            break;
        case BODY:
            app_point_rel = Vadd(restpos, vmotion);                               // Uo1
            app_point_abs = my_body->TransformPointLocalToParent(app_point_rel);  // Uw = Xo1+[A]Uo1
            break;
    }

    // ====== Update the fm force vector and add fv

    modforce = force_magnitude * modulation->GetVal(ChTime);

    vectforce = VNULL;
    xyzforce = VNULL;
    if (f_x)
        xyzforce.x() = f_x->GetVal(ChTime);
    if (f_y)
        xyzforce.y() = f_y->GetVal(ChTime);
    if (f_z)
        xyzforce.z() = f_z->GetVal(ChTime);

    switch (align) {
        case WORLD_DIR:
            vreldir = my_body->TransformDirectionParentToLocal(vdir);
            vectforce = Vmul(vdir, modforce);
            vectforce = Vadd(vectforce, xyzforce);
            break;
        case BODY_DIR:
            vdir = my_body->TransformDirectionLocalToParent(vreldir);
            vectforce = Vmul(vdir, modforce);
            xyzforce = my_body->TransformDirectionLocalToParent(xyzforce);
            vectforce = Vadd(vectforce, xyzforce);
            break;
    }

    force = vectforce;                                           // Fw
    relforce = my_body->TransformDirectionParentToLocal(force);  // Fo1 = [A]'Fw

    // ====== Update the Qc lagrangian!

    switch (mode) {
        case FORCE: {
            Qf(0) = force.x();  // pos.lagrangian Qfx
            Qf(1) = force.y();
            Qf(2) = force.z();

            //   Qfrot= (-[A][u][G])'f

            ChStarMatrix33<> Xpos(app_point_rel);
            ChVector3d VQtemp = Xpos.transpose() * relforce;  // = [u]'[A]'F,w

            ChGlMatrix34<> mGl(my_body->GetCoordsys().rot);
            ChVectorN<double, 4> Qfrot = -mGl.transpose() * VQtemp.eigen();  // Q = - [Gl]'[u]'[A]'F,w

            Qf.segment(3, 4) = Qfrot;

            break;
        }

        case TORQUE:
            Qf(0) = 0;  // pos.lagrangian Qfx
            Qf(1) = 0;
            Qf(2) = 0;

            // rot.lagangian
            ChGlMatrix34<> mGl(my_body->GetCoordsys().rot);
            ChVectorN<double, 4> Qfrot = mGl.transpose() * relforce.eigen();

            Qf.segment(3, 4) = Qfrot;

            break;
    }
}

void ChForce::Update(double time, UpdateFlags update_flags) {
    ChObj::Update(time, update_flags);
    UpdateState();
}


CH_ENUM_MAPPER_BEGIN(ChForce_ForceType_mapper, ChForce::ForceType);
CH_ENUM_VAL(FORCE);
CH_ENUM_VAL(TORQUE);
CH_ENUM_MAPPER_END(ChForce_ForceType_mapper)

CH_ENUM_MAPPER_BEGIN(ChForce_ReferenceFrame_mapper, ChForce::ReferenceFrame)
CH_ENUM_VAL(BODY)
CH_ENUM_VAL(WORLD)
CH_ENUM_MAPPER_END(ChForce_ReferenceFrame_mapper)

CH_ENUM_MAPPER_BEGIN(ChForce_AlignmentFrame_mapper, ChForce::AlignmentFrame)
CH_ENUM_VAL(BODY_DIR)
CH_ENUM_VAL(WORLD_DIR)
CH_ENUM_MAPPER_END(ChForce_AlignmentFrame_mapper)

bool ChForce::TestMigrationFilter(ChMigrationFilter& filter) {
    return Body ? Body->TestMigrationFilter(filter) : true;
}

void ChForce::ArchiveOut(ChArchiveOut& archive_out) {
    // class version number
    archive_out.VersionWrite<ChForce>();

    // serialize parent class too
    ChObj::ArchiveOut(archive_out);

    // stream out all member data

    archive_out << CHNVP(ChForce_ForceType_mapper(mode), "force_type");
    archive_out << CHNVP(ChForce_ReferenceFrame_mapper(frame), "reference_frame_type");
    archive_out << CHNVP(ChForce_AlignmentFrame_mapper(align), "alignment_frame_type");

    archive_out << CHNVP(app_point_rel);
    archive_out << CHNVP(app_point_abs);
    archive_out << CHNVP(move_x);
    archive_out << CHNVP(move_y);
    archive_out << CHNVP(move_z);
    archive_out << CHNVP(restpos);
    archive_out << CHNVP(f_x);
    archive_out << CHNVP(f_y);
    archive_out << CHNVP(f_z);
    archive_out << CHNVP(force_magnitude);
    archive_out << CHNVP(modulation, "f_time");
    archive_out << CHNVP(vreldir);
    archive_out << CHNVP(vdir);
}

void ChForce::ArchiveIn(ChArchiveIn& archive_in) {
    // class version number
    /*int version =*/archive_in.VersionRead<ChForce>();

    // deserialize parent class too
    ChObj::ArchiveIn(archive_in);

    // stream in all member data

    archive_in >> CHNVP(ChForce_ForceType_mapper(mode), "force_type");
    archive_in >> CHNVP(ChForce_ReferenceFrame_mapper(frame), "reference_frame_type");
    archive_in >> CHNVP(ChForce_AlignmentFrame_mapper(align), "alignment_frame_type");

    archive_in >> CHNVP(app_point_rel);
    archive_in >> CHNVP(app_point_abs);
    archive_in >> CHNVP(move_x);
    archive_in >> CHNVP(move_y);
    archive_in >> CHNVP(move_z);
    archive_in >> CHNVP(restpos);
    archive_in >> CHNVP(f_x);
    archive_in >> CHNVP(f_y);
    archive_in >> CHNVP(f_z);
    archive_in >> CHNVP(force_magnitude);
    archive_in >> CHNVP(modulation, "f_time");
    archive_in >> CHNVP(vreldir);
    archive_in >> CHNVP(vdir);
}

}  // end namespace chrono