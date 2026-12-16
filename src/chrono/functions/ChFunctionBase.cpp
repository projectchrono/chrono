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

#include <algorithm>
#include <memory>
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <iomanip>
#include <limits>

#include "chrono/functions/ChFunctionBase.h"

namespace chrono {

// Derivative at x of a function f, by a second-order finite difference of its values at x, x + h, and x + 2h.
// It uses no value before x, so it is the slope with which f continues where its slope jumps, and f need not be defined
// before x.
template <typename Function>
static double ForwardDerivative(const Function& f, double x) {
    // The interval h balances the truncation error and the roundoff error. For a function that oscillates with w rad per
    // unit of x, they are about (h w)^2 / 3 and 1e-16 / (h w), relative to its slope. Far from the origin, h grows to
    // remain well above the spacing of the representable numbers.
    double h = std::max(4e-6, 1e-12 * std::abs(x));
    h = (x + h) - x;  // the interval that is actually represented
    const double f0 = f(x);
    return (4 * (f(x + h) - f0) - (f(x + 2 * h) - f0)) / (2 * h);
}

// Register into the object factory, to enable run-time dynamic creation and persistence
// CH_FACTORY_REGISTER(ChFunction) // NO! this is an abstract class, rather use for children concrete classes.

CH_ENUM_MAPPER_BEGIN(ChFunction_Type_enum_mapper, ChFunction::Type)
CH_ENUM_VAL(BSPLINE)
CH_ENUM_VAL(CONSTANT)
CH_ENUM_VAL(CONSTACC)
CH_ENUM_VAL(CONSTJERK)
CH_ENUM_VAL(CUSTOM)
CH_ENUM_VAL(CYCLOIDAL)
CH_ENUM_VAL(DERIVATIVE)
CH_ENUM_VAL(FILLET3)
CH_ENUM_VAL(INTEGRAL)
CH_ENUM_VAL(INTERP)
CH_ENUM_VAL(LAMBDA)
CH_ENUM_VAL(MIRROR)
CH_ENUM_VAL(OPERATOR)
CH_ENUM_VAL(POLY)
CH_ENUM_VAL(POLY23)
CH_ENUM_VAL(POLY345)
CH_ENUM_VAL(RAMP)
CH_ENUM_VAL(REPEAT)
CH_ENUM_VAL(SEQUENCE)
CH_ENUM_VAL(SINE)
CH_ENUM_VAL(SINE_STEP)
CH_ENUM_MAPPER_END(ChFunction_Type_enum_mapper)

double ChFunction::GetDer(double x) const {
    return ForwardDerivative([this](double s) { return GetVal(s); }, x);
}

double ChFunction::GetDer2(double x) const {
    return ForwardDerivative([this](double s) { return GetDer(s); }, x);
}

double ChFunction::GetDer3(double x) const {
    return ForwardDerivative([this](double s) { return GetDer2(s); }, x);
}

double ChFunction::GetDerN(double x, int der_order) const {
    switch (der_order) {
        case 0:
            return GetVal(x);
        case 1:
            return GetDer(x);
        case 2:
            return GetDer2(x);
        case 3:
            return GetDer3(x);
        default:
            return GetVal(x);
    }
}

// some analysis functions
double ChFunction::GetMax(double xmin, double xmax, double sampling_step, int derivative) const {
    double mret = std::numeric_limits<double>::min();
    for (double mx = xmin; mx <= xmax; mx += sampling_step) {
        if (this->GetDerN(mx, derivative) > mret)
            mret = this->GetDerN(mx, derivative);
    }
    return mret;
}

double ChFunction::GetMin(double xmin, double xmax, double sampling_step, int derivative) const {
    double mret = std::numeric_limits<double>::max();
    for (double mx = xmin; mx <= xmax; mx += sampling_step) {
        if (this->GetDerN(mx, derivative) < mret)
            mret = this->GetDerN(mx, derivative);
    }
    return mret;
}

double ChFunction::GetMean(double xmin, double xmax, double sampling_step, int derivative) const {
    double mret = 0;
    int numpts = 0;
    for (double mx = xmin; mx <= xmax; mx = mx + sampling_step) {
        numpts++;
        mret += this->GetDerN(mx, derivative);
    }
    return mret / static_cast<double>(numpts);
}

double ChFunction::GetSquaredMean(double xmin, double xmax, double sampling_step, int derivative) const {
    double mret = 0;
    int numpts = 0;
    for (double mx = xmin; mx <= xmax; mx = mx + sampling_step) {
        numpts++;
        mret += std::pow(this->GetDerN(mx, derivative), 2.);
    }
    return std::sqrt(mret / static_cast<double>(numpts));
}

double ChFunction::GetIntegral(double xmin, double xmax, double sampling_step, int derivative) const {
    double mret = 0;
    double ya = this->GetDerN(xmin, derivative);
    double yb = 0;
    for (double mx = xmin + sampling_step; mx <= xmax; mx += sampling_step) {
        yb = this->GetDerN(mx, derivative);
        mret += sampling_step * (ya + yb) * 0.5;  // trapezoidal quadrature
        ya = yb;
    }
    return mret;
}

void ChFunction::ArchiveOut(ChArchiveOut& archive_out) {
    // version number
    archive_out.VersionWrite<ChFunction>();
}

/// Method to allow de serialization of transient data from archives.
void ChFunction::ArchiveIn(ChArchiveIn& archive_in) {
    // version number
    /*int version =*/archive_in.VersionRead<ChFunction>();
}

void ChFunction::OutputToASCIIFile(std::ostream& outfile, double xmin, double xmax, int samples, char delimiter) {
    if (samples <= 1)
        throw std::invalid_argument("Not enough samples requested");
    if (xmax <= xmin)
        throw std::invalid_argument("Cannot save ChFunction if Xmax < Xmin");

    outfile << std::setprecision(8) << std::defaultfloat;

    double dx = (xmax - xmin) / (samples - 1);

    double x = xmin;
    for (int i = 1; i <= samples; i++) {
        outfile << x;
        outfile << delimiter;
        outfile << this->GetVal(x);
        outfile << std::endl;
        x += dx;
    }
}

ChMatrixDynamic<> ChFunction::SampleUpToDerN(double xmin, double xmax, double step, int derN) {
    ChMatrixDynamic<> data;
    int num_samples = (xmax - xmin) / step;
    data.resize(num_samples, derN + 2);  // data = [x, y(x), y_dx(x), ...]
    double x = xmin;
    for (int i = 0; i < num_samples; ++i) {
        data(i, 0) = x;
        for (int j = 0; j < derN + 1; ++j) {
            data(i, j + 1) = GetDerN(x, j);
        }
        x += step;
    }
    return data;
}

}  // end namespace chrono