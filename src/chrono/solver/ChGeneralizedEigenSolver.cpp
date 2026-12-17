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
// Authors: Alessandro Tasora, Dario Mangoni
// =============================================================================

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/solver/ChKrylovSchurEig.h"
#include "chrono/solver/ChRigidBodyModes.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/core/ChMatrix.h"

#include <Eigen/Core>
#include <Eigen/SparseCore>
#include <Eigen/SVD>

using namespace Eigen;

namespace chrono {

namespace {

// Shift-and-invert operator of a generalized eigenvalue problem, on the unknowns that the matrix B multiplies.
// The operator (A - sigma*B)^-1 * B depends on the unknowns with nonzero columns in B only. The others, such as the Lagrange
// multipliers of constraints, add nothing but zero eigenvalues to it, the infinite eigenvalues of the problem, which
// roundoff can turn into spurious ones.
class ReducedShiftInvertOperator : public ChKrylovSchurEig::Operator {
  public:
    ReducedShiftInvertOperator(const ChSparseMatrix& A,
                               const ChSparseMatrix& B,
                               std::complex<double> sigma,
                               std::shared_ptr<ChDirectSolverLScomplex> linear_solver,
                               const std::vector<int>& unknowns)
        : m_operator(A, B, sigma, linear_solver), m_unknowns(unknowns), m_x(A.rows()), m_y(A.rows()) {}

    virtual void Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) override { y = ApplyFull(x)(m_unknowns); }

    // The product with all unknowns: for an eigenvector x of this operator, an eigenvector of the problem.
    const ChVectorDynamic<std::complex<double>>& ApplyFull(const ChVectorDynamic<std::complex<double>>& x) {
        m_x.setZero();
        m_x(m_unknowns) = x;
        m_operator.Apply(m_x, m_y);
        return m_y;
    }

  private:
    ChKrylovSchurEig::ShiftInvertOperator m_operator;
    const std::vector<int> m_unknowns;
    ChVectorDynamic<std::complex<double>> m_x;
    ChVectorDynamic<std::complex<double>> m_y;
};

}  // namespace

int ChGeneralizedEigenSolver::SolveQuadratic(const ChSparseMatrix& M,
                                             const ChSparseMatrix& R,
                                             const ChSparseMatrix& K,
                                             const ChSparseMatrix& Cq,
                                             ChMatrixDynamic<ScalarType>& eigvects,
                                             ChVectorDynamic<ScalarType>& eigvals,
                                             const std::list<std::pair<int, double>>& requests,
                                             bool scaleCq,
                                             bool positions_only) const {
    throw std::runtime_error("ChGeneralizedEigenSolver: this eigenvalue solver does not solve the quadratic problem of a damped system");
}

void ChGeneralizedEigenSolver::GetNaturalFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& natural_freq) {
    natural_freq.resize(eigvals.size());

    for (int i = 0; i < eigvals.size(); ++i) {
        natural_freq(i) = GetNaturalFrequency(eigvals(i));
    }
}

void ChGeneralizedEigenSolver::GetDampedFrequencies(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& damped_freq) {
    damped_freq.resize(eigvals.size());

    for (int i = 0; i < eigvals.size(); ++i) {
        damped_freq(i) = eigvals(i).imag() / CH_2PI;
    }
}

void ChGeneralizedEigenSolver::GetDampingRatios(const ChVectorDynamic<ScalarType>& eigvals, ChVectorDynamic<double>& damp_ratios) {
    damp_ratios.resize(eigvals.size());

    for (int i = 0; i < eigvals.size(); ++i) {
        damp_ratios(i) = eigvals(i) == ScalarType(0) ? 0 : -eigvals(i).real() / std::abs(eigvals(i));
    }
}

ChGeneralizedEigenSolverKrylovSchur::ChGeneralizedEigenSolverKrylovSchur(std::shared_ptr<ChDirectSolverLScomplex> linear_solver) : m_linear_solver(linear_solver) {}

int ChGeneralizedEigenSolverKrylovSchur::Solve(const ChSparseMatrix& A,  ///< input A matrix
                                               const ChSparseMatrix& B,  ///< input B matrix
                                               ChMatrixDynamic<ScalarType>& eigvects,
                                               ChVectorDynamic<ScalarType>& eigvals,
                                               int num_modes,
                                               ScalarType sigma) const {
    // The unknowns that B multiplies: the problem has at most as many finite eigenvalues
    std::vector<bool> multiplied(B.cols(), false);
    for (int i = 0; i < B.outerSize(); i++) {
        for (ChSparseMatrix::InnerIterator it(B, i); it; ++it) {
            if (it.value() != 0)
                multiplied[it.col()] = true;
        }
    }
    std::vector<int> unknowns;
    for (int i = 0; i < B.cols(); i++) {
        if (multiplied[i])
            unknowns.push_back(i);
    }
    const int n = static_cast<int>(unknowns.size());

    num_modes = std::min(num_modes, n);
    if (num_modes < 1) {
        eigvects.resize(A.rows(), 0);
        eigvals.resize(0);
        return 0;
    }

    // Dimension of the Krylov subspace
    const int m = std::min(std::max(2 * num_modes, m_min_subspace_size), n);

    // Setup the Krylov Schur solver:
    m_timer_eigen_setup.start();
    ChVectorDynamic<ScalarType> v1;
    v1.setRandom(n);  // note: to make deterministic may be preceded by something like  std::srand((unsigned int)1234567);

    // Shift-and-invert operator of the generalized eigenvalue problem
    ReducedShiftInvertOperator op(A, B, sigma, m_linear_solver, unknowns);

    m_timer_eigen_setup.stop();

    m_timer_eigen_solver.start();

    ChKrylovSchurEig eigen_solver;
    eigen_solver.SetMaxIterations(m_max_iterations);
    eigen_solver.SetTolerance(m_tolerance);
    ChMatrixDynamic<ScalarType> op_eigvects;
    ChVectorDynamic<ScalarType> op_eigvals;
    bool converged = eigen_solver.Solve(op, v1, num_modes, m, op_eigvects, op_eigvals);
    int niter = eigen_solver.GetNumIterations();

    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();

    // The eigenvalues come by decreasing magnitude. Infinite eigenvalues of the problem are zero eigenvalues of the operator,
    // up to roundoff: leave them out.
    int nconv = 0;
    while (nconv < op_eigvals.size() && std::abs(op_eigvals(nconv)) > 1e-14 * std::abs(op_eigvals(0)))
        nconv++;

    // Eigenpairs of the problem: the eigenvalues are transformed back, and one more product with the operator gives the
    // eigenvectors with all unknowns
    eigvals.resize(nconv);
    eigvects.resize(A.rows(), nconv);
    for (int i = 0; i < nconv; ++i) {
        eigvals(i) = (1.0 / op_eigvals(i)) + sigma;
        eigvects.col(i) = (op.ApplyFull(op_eigvects.col(i)) / op_eigvals(i)).normalized();
    }

    if (m_sort_ritz_pairs)
        SortRitzPairs(eigvals, eigvects, [](const ChVectorDynamic<ScalarType>& eigv, int a, int b) {
            return std::abs(eigv(a)) < std::abs(eigv(b));
        });

    m_timer_solution_postprocessing.stop();

    if (m_verbose) {
        if (!converged) {
            std::cout << "KrylovSchurEig FAILED." << std::endl;
            std::cout << " shift   = (" << sigma.real() << "," << sigma.imag() << ")" << std::endl;
            std::cout << " nconv = " << nconv << std::endl;
            std::cout << " niter = " << niter << std::endl;
        } else {
            std::cout << "KrylovSchurEig successful." << std::endl;
            std::cout << " shift   = (" << sigma.real() << "," << sigma.imag() << ")" << std::endl;
            std::cout << " nconv   = " << nconv << std::endl;
            std::cout << " niter   = " << niter << std::endl;
            std::cout << " missed  = " << eigen_solver.GetNumMissed() << " (found by the search for repeated eigenvalues)" << std::endl;
        }

        ChVectorDynamic<ScalarType> resCallback(A.rows());
        for (int i = 0; i < nconv; i++) {
            ChVectorDynamic<ScalarType> v = eigvects.col(i);
            resCallback = op.ApplyFull(v(unknowns)) - v / (eigvals(i) - sigma);
            std::cout << "   Eig " << i << "= " << eigvals(i).real() << ", " << eigvals(i).imag() << "i "
                      << "   freq= " << GetNaturalFrequency(eigvals(i)) << " Hz"
                      << "; res: " << resCallback.lpNorm<Eigen::Infinity>() << std::endl;
        }
    }

    return nconv;
}

// -----------------------------------------------------------------------------
// Modes of a damped system.

namespace {

// Mode of a damped system, in the scaled coordinates of a DampedSystem.
struct DampedMode {
    std::complex<double> lambda;               // eigenvalue
    double distance;                           // distance of the eigenvalue from the base frequency, i*w
    int rigid_body_mode;                       // index of a rigid-body mode, or -1
    ChVectorDynamic<std::complex<double>> u;   // positions, with unit norm
    ChVectorDynamic<std::complex<double>> mu;  // Lagrange multipliers, if requested
};

// Damped system with constraints, and the search for its modes.
// The modes are eigenpairs of (lambda^2*M + lambda*R + K)*u + Cq'*mu = 0 with Cq*u = 0. The matrices are those of coordinates
// scaled to unit masses, so that nothing here depends on the units of the model.
class DampedSystem {
  public:
    DampedSystem(const ChSparseMatrix& M,
                 const ChSparseMatrix& R,
                 const ChSparseMatrix& K,
                 const ChSparseMatrix& Cq,
                 bool scale_constraints,
                 std::shared_ptr<ChDirectSolverLScomplex> linear_solver,
                 double tolerance,
                 int max_iterations)
        : m_linear_solver(linear_solver), m_tolerance(tolerance), m_max_iterations(max_iterations) {
        ChRigidBodyModes rigid_body;
        rigid_body.Find(M, K, Cq);
        m_frequencies = rigid_body.GetFrequencies();
        m_rounding_error = rigid_body.GetRoundingError();

        // scaled matrices; the constraints are scaled to rows of unit norm
        m_scales = rigid_body.GetCoordinateScales();
        m_M = m_scales.asDiagonal() * M * m_scales.asDiagonal();
        m_R = m_scales.asDiagonal() * R * m_scales.asDiagonal();
        m_K = m_scales.asDiagonal() * K * m_scales.asDiagonal();
        m_Cq = Cq * m_scales.asDiagonal();
        m_constraint_scales = ChVectorDynamic<>::Ones(Cq.rows());
        for (int i = 0; i < m_Cq.rows() && scale_constraints; i++) {
            const double norm = m_Cq.row(i).norm();
            if (norm > 0) {
                m_constraint_scales(i) = 1 / norm;
                m_Cq.row(i) *= m_constraint_scales(i);
            }
        }

        // rigid-body modes, orthonormal in the scaled coordinates
        const int n = static_cast<int>(M.rows());
        const int num_rigid = rigid_body.GetNumModes();
        m_rigid_body_modes = m_scales.cwiseInverse().asDiagonal() * rigid_body.GetModes();

        // first elastic frequency and scale of the velocities; without stiffness, the size of the damping rates
        const ChVectorDynamic<> damping_rates = ChVectorDynamic<>(m_R.diagonal()).cwiseAbs();
        if (static_cast<int>(m_frequencies.size()) > num_rigid) {
            m_first_frequency = m_frequencies[num_rigid];
            m_velocity_scale = 3 * std::sqrt(m_first_frequency * m_frequencies.back());
        } else {
            m_first_frequency = damping_rates.maxCoeff() > 0 ? damping_rates.mean() : 1;
            m_velocity_scale = m_first_frequency;
        }

        // For any mode, |lambda|^2*u^H*M*u <= |lambda|*|u^H*R*u| + |u^H*K*u|. The factor allows for a mass matrix that is not diagonal
        m_eigenvalue_limit = 100 * (m_R.norm() + std::sqrt(m_K.norm()));

        // The invariant subspace of the rigid-body modes p in the states [u; lambda*u/g] consists of [p; 0] and, for the modes
        // without damping forces, [0; p]: zero is then a defective eigenvalue. Without damping: R*p is zero up to roundoff
        m_rigid_body_states.setZero(2 * n, num_rigid);
        m_rigid_body_states.topRows(n) = m_rigid_body_modes.cast<std::complex<double>>();
        if (num_rigid > 0) {
            const Eigen::JacobiSVD<Eigen::MatrixXd> svd(m_R * m_rigid_body_modes, Eigen::ComputeThinV);
            const double zero = std::max({10 * std::numeric_limits<double>::epsilon() * damping_rates.maxCoeff(), 1e-6 * m_first_frequency, 3 * std::sqrt(m_rounding_error)});
            int num_undamped = 0;
            while (num_undamped < num_rigid && svd.singularValues()(num_rigid - 1 - num_undamped) <= zero)
                num_undamped++;
            const Eigen::MatrixXd undamped = m_rigid_body_modes * svd.matrixV().rightCols(num_undamped);
            m_rigid_body_states.conservativeResizeLike(ChMatrixDynamic<std::complex<double>>::Zero(2 * n, num_rigid + num_undamped));
            m_rigid_body_states.bottomRightCorner(n, num_undamped) = undamped.cast<std::complex<double>>();
        }
    }

    // Number of rigid-body modes.
    int GetNumRigidBodyModes() const { return static_cast<int>(m_rigid_body_modes.cols()); }

    // First elastic frequency, to a few percent.
    double GetFirstFrequency() const { return m_first_frequency; }

    // Eigenvector of a mode in the original coordinates: the positions u or the full state [u; lambda*u; mu].
    ChVectorDynamic<std::complex<double>> GetEigenvector(const DampedMode& mode, bool positions_only) const {
        const Eigen::Index n = m_scales.size();
        ChVectorDynamic<std::complex<double>> x(positions_only ? n : 2 * n + m_constraint_scales.size());
        x.head(n) = m_scales.cwiseProduct(mode.u);
        if (!positions_only) {
            x.segment(n, n) = mode.lambda * x.head(n);
            x.tail(m_constraint_scales.size()) = m_constraint_scales.cwiseProduct(mode.mu);
        }
        return x.normalized();
    }

    // Find the num_modes modes with the eigenvalues closest to i*w, by increasing distance, the rigid-body modes included.
    // Fewer are returned if the system has no more, or if the search does not converge.
    std::vector<DampedMode> FindModes(int num_modes, double w, bool with_multipliers) {
        const int n = static_cast<int>(m_scales.size());
        const int num_rigid = GetNumRigidBodyModes();
        const int num_states = 2 * n - static_cast<int>(m_rigid_body_states.cols());
        const std::complex<double> target(0, w);
        if (m_frequencies.empty())  // the constraints leave no motion
            return {};

        SetupOperator(w);
        const std::complex<double> shift(0, m_shift);
        const double offset = std::abs(m_shift - w);

        // The rigid-body modes are known. Their eigenvalue is zero, at the distance w
        std::vector<DampedMode> modes;
        for (int i = 0; i < num_rigid; i++)
            modes.push_back({0.0, w, i, m_rigid_body_modes.col(i).cast<std::complex<double>>(), {}});

        // The search leaves them out. It finds the eigenvalues lambda closest to the shift, from the largest eigenvalues
        // 1 / (lambda - shift) of the operator. The first goal is two for each mode wanted, since the conjugate of an eigenvalue
        // may be almost as close to the shift; at a low base frequency, the rigid-body modes are among those wanted. The search
        // then goes on until it has every eigenvalue that can be as close to i*w as the last mode wanted: such an eigenvalue may
        // be farther from the shift, by the distance between the shift and i*w
        double complete = std::numeric_limits<double>::infinity();  // distance from i*w up to which all modes are found
        if (num_states > 0) {
            auto wanted = [&](const ChVectorDynamic<std::complex<double>>& theta) {
                std::vector<double> distances(num_rigid, w);
                for (int i = 0; i < theta.size(); i++) {
                    const std::complex<double> lambda = shift + 1.0 / theta(i);
                    if (IsMode(lambda))
                        distances.push_back(std::abs(lambda - target));
                }
                if (static_cast<int>(distances.size()) < num_modes)
                    return 0.0;
                std::nth_element(distances.begin(), distances.begin() + num_modes - 1, distances.end());
                return 1 / (distances[num_modes - 1] + offset);
            };

            int num_eigs = w < 0.5 * m_first_frequency ? 2 * std::max(num_modes - num_rigid, 0) + 2 : 2 * num_modes;
            int subspace_size = std::max(2 * num_eigs, 30);
            if (3 * subspace_size > 2 * num_states)  // most of the space: take all of it, and find all eigenvalues
                num_eigs = subspace_size = num_states;

            ChKrylovSchurEig eigen_solver;
            eigen_solver.SetMaxIterations(m_max_iterations);
            eigen_solver.SetTolerance(m_tolerance);
            eigen_solver.SetInvariantSubspace(m_rigid_body_states);
            ChMatrixDynamic<std::complex<double>> vectors;
            ChVectorDynamic<std::complex<double>> theta;
            m_converged = eigen_solver.Solve(*m_operator, m_start_vector, num_eigs, subspace_size, wanted, vectors, theta);
            if (!m_converged && num_states <= 400)
                m_converged = eigen_solver.Solve(*m_operator, m_start_vector, num_states, num_states, wanted, vectors, theta);
            if (!m_converged)
                complete = 1 / eigen_solver.GetCompleteMagnitude() - offset;
            m_num_iterations = eigen_solver.GetNumIterations();
            m_num_missed = eigen_solver.GetNumMissed();

            for (int i = 0; i < theta.size(); i++) {
                const std::complex<double> lambda = shift + 1.0 / theta(i);
                if (IsMode(lambda))
                    modes.push_back({lambda, std::abs(lambda - target), -1, vectors.col(i).head(n).normalized(), {}});
            }
        }

        // the modes wanted
        std::stable_sort(modes.begin(), modes.end(), [](const DampedMode& a, const DampedMode& b) { return a.distance < b.distance; });
        if (static_cast<int>(modes.size()) > num_modes)
            modes.erase(modes.begin() + num_modes, modes.end());
        while (!modes.empty() && modes.back().distance > complete)
            modes.pop_back();
        for (auto& mode : modes) {
            if (mode.rigid_body_mode < 0 && !IsAccurate(mode, w)) {
                std::ostringstream msg;
                msg << "ChGeneralizedEigenSolverKrylovSchur: inaccurate mode with eigenvalue " << mode.lambda << ", found around the angular frequency " << w;
                throw std::runtime_error(msg.str());
            }
            if (with_multipliers)
                mode.mu = m_operator->GetMultipliers(mode.lambda, mode.u);
        }
        return modes;
    }

    // Data of the last search, for diagnostic output.
    double GetShift() const { return m_shift; }
    bool HasConverged() const { return m_converged; }
    int GetNumIterations() const { return m_num_iterations; }
    int GetNumMissed() const { return m_num_missed; }

  private:
    // True if an eigenvalue found by the search represents a mode other than the rigid-body modes.
    // Of the two eigenvalues of an oscillating mode, this is the one with positive imaginary part; an imaginary part within
    // the errors, which grow with the distance from the shift, counts as zero. Two kinds of eigenvalues do not count:
    // - zero, which the iteration can find again if it is defective without [0; p] being an eigenvector, as for spinning bodies:
    //   it belongs to a rigid-body mode;
    // - those above the limit for the modes of this system: the infinite eigenvalues due to constraints and to coordinates
    //   without mass, which roundoff makes finite.
    bool IsMode(std::complex<double> lambda) const {
        if (GetNumRigidBodyModes() > 0 && std::abs(lambda) < 1e-6 * m_first_frequency)
            return false;
        if (!(std::abs(lambda) <= m_eigenvalue_limit))
            return false;
        return lambda.imag() >= -std::max(1e-5, 10 * m_tolerance) * std::abs(lambda - std::complex<double>(0, m_shift));
    }

    // True if a mode found around i*w satisfies the equations of the system, projected on the mode.
    // The terms of u^H*(lambda^2*M + lambda*R + K)*u cancel up to the error of the eigenvalue, relative to its distance from
    // i*w, and the rounding errors of the strain energy.
    bool IsAccurate(const DampedMode& mode, double w) const {
        const std::complex<double> mass = mode.u.dot(m_M * mode.u);
        const std::complex<double> damping = mode.lambda * mode.u.dot(m_R * mode.u);
        const std::complex<double> stiffness = mode.u.dot(m_K * mode.u);
        const double size = std::pow(std::abs(mode.lambda) + w, 2) * std::abs(mass) + std::abs(damping) + std::abs(stiffness);
        return std::abs(mode.lambda * mode.lambda * mass + damping + stiffness) <= 100 * m_tolerance * size + 10 * m_rounding_error * std::abs(mass);
    }

    // Set up the shift-and-invert operator of the search for modes around i*w, and its start vector.
    // The shift is i*w, unless it is so close to an eigenvalue that the rounding errors of the operator spoil the others. The
    // lowest natural frequencies are known, and so are the rigid-body modes, with eigenvalue zero. Closeness to another eigenvalue
    // shows in the growth of a vector to which the operator is applied; the shift is then moved and the operator set up again.
    void SetupOperator(double w) {
        const double w1 = m_first_frequency;
        m_shift = w;
        for (double wj : m_frequencies) {
            const double gap = wj > 0 ? std::min(1e6 * m_rounding_error, 0.1 * wj * wj) : std::min(std::max(1e6 * m_rounding_error, 1e-8 * w1 * w1), 0.25 * w1 * w1);
            if (std::abs(wj * wj - m_shift * m_shift) < gap)
                m_shift = std::sqrt(wj * wj + gap);
        }

        // Start vector: random, but not the first one of ChKrylovSchurEig, whose own start vectors for the search of further copies
        // of a repeated eigenvalue must be different
        std::mt19937 generator(1);
        ChVectorDynamic<std::complex<double>> random(2 * m_scales.size());
        for (int i = 0; i < random.size(); i++) {
            const double re = 2.0 * generator() / generator.max() - 1;
            const double im = 2.0 * generator() / generator.max() - 1;
            random(i) = std::complex<double>(re, im);
        }

        const int max_attempts = 4;
        for (int attempt = 1;; attempt++) {
            try {
                m_operator = std::make_unique<ChKrylovSchurEig::QuadraticShiftInvertOperator>(m_M, m_R, m_K, m_Cq, std::complex<double>(0, m_shift),
                                                                                              std::max(m_shift, m_velocity_scale), m_linear_solver);
                ChVectorDynamic<std::complex<double>> x = random;
                for (int i = 0; i < 2; i++) {
                    x -= m_rigid_body_states * (m_rigid_body_states.adjoint() * x).eval();
                    x.normalize();
                    m_start_vector.resize(x.size());
                    m_operator->Apply(x, m_start_vector);
                    x = m_start_vector;
                }
                const double growth = (x - m_rigid_body_states * (m_rigid_body_states.adjoint() * x)).norm();
                if (growth * std::max(m_shift, 1e-3 * w1) < 1e5 || attempt == max_attempts)
                    return;
            } catch (const std::invalid_argument&) {  // the factorization failed
                if (attempt == max_attempts)
                    throw;
            }
            m_shift = std::max(1.02 * m_shift, 0.1 * w1);
        }
    }

    ChSparseMatrix m_M;   // mass matrix
    ChSparseMatrix m_R;   // damping matrix
    ChSparseMatrix m_K;   // stiffness matrix
    ChSparseMatrix m_Cq;  // constraint Jacobian

    ChVectorDynamic<> m_scales;             // factors of the coordinates
    ChVectorDynamic<> m_constraint_scales;  // factors of the constraints

    ChMatrixDynamic<> m_rigid_body_modes;                       // rigid-body modes, as orthonormal columns
    ChMatrixDynamic<std::complex<double>> m_rigid_body_states;  // their invariant subspace, as orthonormal columns
    std::vector<double> m_frequencies;                          // lowest natural frequencies, rigid-body modes first
    double m_first_frequency;                                   // first elastic frequency
    double m_velocity_scale;                                    // scale of the velocities in the states, at least
    double m_rounding_error;                                    // size of the rounding errors in the squares of the frequencies
    double m_eigenvalue_limit;                                  // upper limit for the magnitudes of the eigenvalues

    std::shared_ptr<ChDirectSolverLScomplex> m_linear_solver;
    double m_tolerance;
    int m_max_iterations;

    std::unique_ptr<ChKrylovSchurEig::QuadraticShiftInvertOperator> m_operator;
    ChVectorDynamic<std::complex<double>> m_start_vector;
    double m_shift = 0;
    bool m_converged = true;
    int m_num_iterations = 0;
    int m_num_missed = 0;
};

// Collect the modes found by all requests, each of them once.
// Modes with nearly equal eigenvalues are the same one or copies of a repeated mode, of which a request may have found only
// some, the last ones it needed. Of such a group, those of the request that found the most are kept.
std::vector<DampedMode> MergeModes(const std::vector<std::vector<DampedMode>>& found, double tolerance) {
    struct Item {
        const DampedMode* mode;
        int request;
        int group;
    };
    std::vector<Item> items;
    std::vector<DampedMode> modes;
    int num_rigid = 0;
    for (size_t k = 0; k < found.size(); k++) {
        for (const auto& mode : found[k]) {
            if (mode.rigid_body_mode < 0) {
                items.push_back({&mode, static_cast<int>(k), -1});
            } else if (mode.rigid_body_mode == num_rigid) {  // the rigid-body modes of a request are the first ones
                modes.push_back(mode);
                num_rigid++;
            }
        }
    }

    for (size_t i = 0; i < items.size(); i++) {
        if (items[i].group >= 0)
            continue;
        // the group of this mode: those with nearly the same eigenvalue, those with nearly the same eigenvalue as one of them, ...
        const int group = static_cast<int>(i);
        std::vector<size_t> members = {i};
        std::vector<int> count(found.size(), 0);
        items[i].group = group;
        for (size_t a = 0; a < members.size(); a++) {
            const DampedMode& mode_a = *items[members[a]].mode;
            count[items[members[a]].request]++;
            for (size_t b = i + 1; b < items.size(); b++) {
                const DampedMode& mode_b = *items[b].mode;
                if (items[b].group < 0 && std::abs(mode_a.lambda - mode_b.lambda) <= 10 * tolerance * std::max(mode_a.distance, mode_b.distance)) {
                    items[b].group = group;
                    members.push_back(b);
                }
            }
        }
        const int request = static_cast<int>(std::max_element(count.begin(), count.end()) - count.begin());
        for (size_t a : members) {
            if (items[a].request == request)
                modes.push_back(*items[a].mode);
        }
    }
    return modes;
}

}  // namespace

int ChGeneralizedEigenSolverKrylovSchur::SolveQuadratic(const ChSparseMatrix& M,
                                                        const ChSparseMatrix& R,
                                                        const ChSparseMatrix& K,
                                                        const ChSparseMatrix& Cq,
                                                        ChMatrixDynamic<ScalarType>& eigvects,
                                                        ChVectorDynamic<ScalarType>& eigvals,
                                                        const std::list<std::pair<int, double>>& requests,
                                                        bool scaleCq,
                                                        bool positions_only) const {
    if (M.rows() == 0) {
        eigvals.resize(0);
        eigvects.resize(positions_only ? 0 : Cq.rows(), 0);
        return 0;
    }

    // Stops the timers when the function exits, also when an exception is thrown
    struct TimerGuard {
        std::vector<ChTimer*> timers;
        ~TimerGuard() {
            for (auto timer : timers)
                timer->stop();
        }
    } guard{{&m_timer_eigen_setup, &m_timer_eigen_solver, &m_timer_solution_postprocessing}};

    m_timer_eigen_setup.start();
    DampedSystem system(M, R, K, Cq, scaleCq, m_linear_solver, m_tolerance, m_max_iterations);
    m_timer_eigen_setup.stop();

    m_timer_eigen_solver.start();
    std::vector<std::vector<DampedMode>> found;
    for (const auto& request : requests) {
        if (request.first < 1)
            continue;
        found.push_back(system.FindModes(request.first, std::abs(request.second), !positions_only));
        if (m_verbose) {
            std::cout << "KrylovSchurEig, damped modes: " << (system.HasConverged() ? "successful." : "FAILED.") << std::endl;
            std::cout << " base    = " << request.second / CH_2PI << " Hz" << std::endl;
            std::cout << " shift   = (0," << system.GetShift() << ")" << std::endl;
            std::cout << " nmodes  = " << found.back().size() << " of " << request.first << std::endl;
            std::cout << " niter   = " << system.GetNumIterations() << std::endl;
            std::cout << " missed  = " << system.GetNumMissed() << " (found by the search for repeated eigenvalues)" << std::endl;
        }
    }
    m_timer_eigen_solver.stop();

    m_timer_solution_postprocessing.start();
    const std::vector<DampedMode> modes = MergeModes(found, m_tolerance);
    const int num_modes = static_cast<int>(modes.size());
    eigvals.resize(num_modes);
    eigvects.resize(positions_only ? M.rows() : 2 * M.rows() + Cq.rows(), num_modes);
    for (int i = 0; i < num_modes; i++) {
        eigvals(i) = modes[i].lambda;
        eigvects.col(i) = system.GetEigenvector(modes[i], positions_only);
    }
    if (m_sort_ritz_pairs)
        SortRitzPairs(eigvals, eigvects);
    m_timer_solution_postprocessing.stop();

    if (m_verbose) {
        std::cout << " " << system.GetNumRigidBodyModes() << " rigid-body modes, first elastic frequency about " << system.GetFirstFrequency() / CH_2PI << " Hz" << std::endl;
        for (int i = 0; i < num_modes; i++)
            std::cout << "   Eig " << i << "= " << eigvals(i).real() << ", " << eigvals(i).imag() << "i   freq= " << GetNaturalFrequency(eigvals(i)) << " Hz" << std::endl;
    }

    return num_modes;
}

}  // end namespace chrono
