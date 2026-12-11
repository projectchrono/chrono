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

#include "chrono/solver/ChSolver.h"

namespace chrono {

CH_ENUM_MAPPER_BEGIN(ChSolver_Type_mapper, ChSolver::Type)
CH_ENUM_VAL(PSOR)
CH_ENUM_VAL(PSSOR)
CH_ENUM_VAL(PJACOBI)
CH_ENUM_VAL(PMINRES)
CH_ENUM_VAL(BARZILAIBORWEIN)
CH_ENUM_VAL(APGD)
CH_ENUM_VAL(ADMM)
CH_ENUM_VAL(SPARSE_LU)
CH_ENUM_VAL(SPARSE_QR)
CH_ENUM_VAL(PARDISO_MKL)
CH_ENUM_VAL(MUMPS)
CH_ENUM_VAL(GMRES)
CH_ENUM_VAL(MINRES)
CH_ENUM_VAL(BICGSTAB)
CH_ENUM_VAL(CUSTOM)
CH_ENUM_MAPPER_END(ChSolver_Type_mapper)

ChSolver::ChSolver() : conditioning_factor(1), verbose(false), write_matrix(false), output_dir(""), frame_id("") {}

void ChSolver::EnableWrite(bool val, const std::string& frame, const std::string& out_dir) {
    write_matrix = val;
    output_dir = out_dir;
    frame_id = frame;
}

void ChSolver::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChSolver>();
    // solver type:
    Type type = GetType();
    archive_out << CHNVP(ChSolver_Type_mapper(type), "solver_type"); // unneded - but useful for debugging
    // serialize all member data:
    archive_out << CHNVP(verbose);
}

void ChSolver::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChSolver>();
    // solver type:
    Type type = GetType();
    archive_in >> CHNVP(ChSolver_Type_mapper(type), "solver_type");  // unneded - but useful for debugging
    // stream in all member data:
    archive_in >> CHNVP(verbose);
}

std::string ChSolver::GetTypeAsString(Type type) {
    switch (type) {
        case Type::PSOR:
            return "PSOR";
        case Type::PSSOR:
            return "PSSOR";
        case Type::PJACOBI:
            return "PJACOBI";
        case Type::PMINRES:
            return "PMINRES";
        case Type::BARZILAIBORWEIN:
            return "BARZILAIBORWEIN";
        case Type::APGD:
            return "APGD";
        case Type::ADMM:
            return "ADMM";
        case Type::SPARSE_LU:
            return "SPARSE_LU";
        case Type::SPARSE_QR:
            return "SPARSE_QR";
        case Type::PARDISO_MKL:
            return "PARDISO_MKL";
        case Type::MUMPS:
            return "MUMPS";
        case Type::GMRES:
            return "GMRES";
        case Type::MINRES:
            return "MINRES";
        case Type::BICGSTAB:
            return "BICGSTAB";
        case Type::CUSTOM:
            return "CUSTOM";
    }

    return "UNKNOWN";
}

}  // end namespace chrono
