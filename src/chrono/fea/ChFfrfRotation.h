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
// Contributors: Dan Negrut
// =============================================================================
//
// Internal rotation-vector helpers shared by ChFfrfBody (boundary-node coupling) and ChFfrfReductionResult::Recover
// (section loads). Both must use the same map, or recovered moments stop being the ones the body applies.
// Not installed.
//
// =============================================================================

#ifndef CH_FFRF_ROTATION_H
#define CH_FFRF_ROTATION_H

#include <cmath>
#include <Eigen/Core>

namespace chrono {
namespace fea {
namespace ffrf_rotation {

inline Eigen::Matrix3d Skew(const Eigen::Vector3d& a) {
    Eigen::Matrix3d s;
    s << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
    return s;
}

// L = J_l(theta)^-1 = I - [theta]/2 + a [theta]^2; b gives da = b theta.dot(dtheta).
// Series protect the coefficients and their derivatives from cancellation near zero.
inline void LeftCoefficients(const Eigen::Vector3d& theta, double& a, double& b) {
    double u = theta.squaredNorm();
    if (u < 0.01) {
        a = 1.0 / 12 + u / 720 + u * u / 30240 + u * u * u / 1209600;
        b = 1.0 / 360 + u / 7560 + u * u / 201600;
    } else {
        double t = std::sqrt(u), cot = 1 / std::tan(t / 2);
        a = (1 - t * cot / 2) / u;
        b = (t * cot / 2 + u * (1 + cot * cot) / 4 - 2) / (u * u);
    }
}

inline Eigen::Matrix3d InverseLeft(const Eigen::Vector3d& theta) {
    double a, b;
    LeftCoefficients(theta, a, b);
    Eigen::Matrix3d s = Skew(theta);
    return Eigen::Matrix3d::Identity() - 0.5 * s + a * s * s;
}

}  // end namespace ffrf_rotation
}  // end namespace fea
}  // end namespace chrono

#endif
