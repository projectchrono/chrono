// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Dan Negrut
// =============================================================================
//
// Internal helpers for the tolerance checks of ChFfrfReduction and ChFfrfBody.
//
// =============================================================================

#ifndef CH_FFRF_TOLERANCES_H
#define CH_FFRF_TOLERANCES_H

#include <sstream>
#include <string>

namespace chrono {
namespace fea {
namespace ffrf_tolerances {

inline std::string MeasuredLimit(double measured, double limit) {
    std::ostringstream message;
    message << " (" << std::scientific << measured << ", limit " << limit << ')';
    return message.str();
}

template <class SparseMatrix, class Vector>
SparseMatrix ScaleOperator(const SparseMatrix& matrix, const Vector& inverse_scale) {
    SparseMatrix scaled = matrix;
    for (int outer = 0; outer < scaled.outerSize(); ++outer)
        for (typename SparseMatrix::InnerIterator entry(scaled, outer); entry; ++entry)
            entry.valueRef() *= inverse_scale[entry.row()] * inverse_scale[entry.col()];
    return scaled;
}

}  // namespace ffrf_tolerances
}  // namespace fea
}  // namespace chrono

#endif
