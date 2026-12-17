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
#include "chrono/solver/ChModeSearch.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/core/ChMatrix.h"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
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

int ChGeneralizedEigenSolver::SolveUndamped(const ChSparseMatrix& M,
                                            const ChSparseMatrix& K,
                                            const ChSparseMatrix& Cq,
                                            ChMatrixDynamic<ScalarType>& eigvects,
                                            ChVectorDynamic<ScalarType>& eigvals,
                                            const std::list<std::pair<int, double>>& requests,
                                            bool scaleCq,
                                            bool positions_only) const {
    return SolveUndampedGeneralized(*this, M, K, Cq, eigvects, eigvals, requests, scaleCq, positions_only);
}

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
// Modes of undamped and damped systems.

namespace {

// Search for modes with the Krylov-Schur method, from the eigenvalues of a shift-and-invert operator.
// Its base class SearchType is the search for the modes of any system, ChModeSearch, or of an undamped one, ChUndampedModeSearch.
template <typename SearchType>
class KrylovSchurModeSearch : public SearchType {
  public:
    using Mode = ChScaledMode<std::complex<double>>;

    KrylovSchurModeSearch(const ChSparseMatrix& M,
                          const ChSparseMatrix& K,
                          const ChSparseMatrix& Cq,
                          bool scale_constraints,
                          double tolerance,
                          int max_iterations,
                          std::shared_ptr<ChDirectSolverLScomplex> linear_solver)
        : SearchType(M, K, Cq, scale_constraints, tolerance, max_iterations), m_linear_solver(linear_solver) {}

  protected:
    using SearchType::m_max_iterations;
    using SearchType::m_problem;
    using SearchType::m_status;
    using SearchType::m_tolerance;

    // True if an eigenvalue found by the iteration represents a mode other than the rigid-body modes.
    virtual bool IsMode(std::complex<double> lambda) const = 0;

    // Set the known invariant subspace of the operator, which the iteration leaves out, as orthonormal columns.
    // This also sets the start vector of the iteration: random, but not the first one of ChKrylovSchurEig, whose own start vectors
    // for the search of further copies of a repeated eigenvalue must be different.
    void SetKnownSubspace(const ChMatrixDynamic<std::complex<double>>& S) {
        m_known_subspace = S;
        m_random_vector.resize(S.rows());
        std::mt19937 generator(1);
        for (int i = 0; i < m_random_vector.size(); i++) {
            const double re = 2.0 * generator() / generator.max() - 1;
            const double im = 2.0 * generator() / generator.max() - 1;
            m_random_vector(i) = std::complex<double>(re, im);
        }
        m_start_vector = m_random_vector;
    }

    // Find the modes with the eigenvalues closest to a target, with an operator for the shift sigma.
    // They are added to 'modes', which holds the rigid-body modes, as many as necessary for the num_modes closest ones to be among
    // all these, and then some. The first num_coordinates entries of an eigenvector of the operator are the positions.
    // The iteration finds the eigenvalues lambda closest to the shift, from the largest eigenvalues 1 / (lambda - sigma) of the
    // operator, num_eigs of them first. It then goes on until it has every eigenvalue that can be as close to the target as the
    // last mode wanted: such an eigenvalue may be farther from the shift, by the distance between the shift and the target.
    void AddClosestModes(ChKrylovSchurEig::Operator& op, std::complex<double> sigma, std::complex<double> target, int num_modes, int num_eigs, std::vector<Mode>& modes) {
        const int size = static_cast<int>(m_known_subspace.rows() - m_known_subspace.cols());
        if (size < 1)
            return;
        const double offset = std::abs(sigma - target);
        std::vector<double> known_distances;
        for (const auto& mode : modes)
            known_distances.push_back(mode.distance);
        auto wanted = [&](const ChVectorDynamic<std::complex<double>>& theta) {
            std::vector<double> distances = known_distances;
            for (int i = 0; i < theta.size(); i++) {
                const std::complex<double> lambda = sigma + 1.0 / theta(i);
                if (IsMode(lambda))
                    distances.push_back(std::abs(lambda - target));
            }
            if (static_cast<int>(distances.size()) < num_modes)
                return 0.0;
            std::nth_element(distances.begin(), distances.begin() + num_modes - 1, distances.end());
            return (1 + 1e-9) / (distances[num_modes - 1] + offset);  // the last mode wanted is enough, despite rounding errors
        };

        int subspace_size = std::max(2 * num_eigs, 30);
        if (3 * subspace_size > 2 * size)  // most of the space: take all of it, and find all eigenvalues
            num_eigs = subspace_size = size;

        ChKrylovSchurEig eigen_solver;
        eigen_solver.SetMaxIterations(m_max_iterations);
        eigen_solver.SetTolerance(m_tolerance);
        eigen_solver.SetInvariantSubspace(m_known_subspace);
        ChMatrixDynamic<std::complex<double>> vectors;
        ChVectorDynamic<std::complex<double>> theta;
        m_status.converged = eigen_solver.Solve(op, m_start_vector, num_eigs, subspace_size, wanted, vectors, theta);
        if (!m_status.converged && size <= 400)
            m_status.converged = eigen_solver.Solve(op, m_start_vector, size, size, wanted, vectors, theta);
        m_status.shift = sigma;
        m_status.num_iterations = eigen_solver.GetNumIterations();
        m_status.num_missed = eigen_solver.GetNumMissed();

        for (int i = 0; i < theta.size(); i++) {
            const std::complex<double> lambda = sigma + 1.0 / theta(i);
            if (IsMode(lambda))
                modes.push_back({lambda, std::abs(lambda - target), -1, vectors.col(i).head(m_problem.GetNumCoordinates()).normalized(), {}});
        }

        // If the iteration did not converge, it has all modes up to some distance from the target only: leave the others out
        if (!m_status.converged) {
            const double complete = 1 / eigen_solver.GetCompleteMagnitude() - offset;
            modes.erase(std::remove_if(modes.begin(), modes.end(), [complete](const Mode& mode) { return mode.distance > complete; }), modes.end());
        }
    }

    std::shared_ptr<ChDirectSolverLScomplex> m_linear_solver;  // direct solver for the operator
    ChMatrixDynamic<std::complex<double>> m_known_subspace;    // invariant subspace of the operator for the rigid-body modes
    ChVectorDynamic<std::complex<double>> m_random_vector;     // random vector
    ChVectorDynamic<std::complex<double>> m_start_vector;      // start vector of the iteration
};

// Search for the modes of an undamped system with the Krylov-Schur method.
// The modes are eigenpairs of (K + lambda*M)*u + Cq'*mu = 0 with Cq*u = 0, where lambda = -w^2 for the angular frequencies w.
class UndampedModeSearch : public KrylovSchurModeSearch<ChUndampedModeSearch<std::complex<double>>> {
  public:
    using BaseType = KrylovSchurModeSearch<ChUndampedModeSearch<std::complex<double>>>;
    using BaseType::BaseType;

    virtual void Setup() override {
        BaseType::Setup();
        SetKnownSubspace(m_rigid_body.GetScaledModes().cast<std::complex<double>>());
    }

    virtual ChVectorDynamic<std::complex<double>> GetEigenvector(const Mode& mode, bool positions_only) const override {
        return BaseType::GetEigenvector(mode, positions_only).normalized();
    }

  private:
    // A shift farther from zero than that of the rigid-body modes, for the direct solver of the user.
    virtual double GetLowShift() const override { return -m_rigid_body.GetShiftDistance(0); }

    virtual void SetupOperator(double shift) override {
        if (m_operator && m_sigma == -shift)
            return;
        m_problem.ClearFactorization();  // that of the rigid-body modes
        m_operator.reset();
        m_sigma = -shift;
        m_operator = std::make_unique<ChKrylovSchurEig::ConstrainedShiftInvertOperator>(m_problem.GetMassMatrix(), m_problem.GetStiffnessMatrix(),
                                                                                        m_problem.GetConstraintJacobian(), m_sigma, m_linear_solver);
    }

    virtual ChVectorDynamic<std::complex<double>> ApplyOperator(const ChVectorDynamic<std::complex<double>>& x) override {
        ChVectorDynamic<std::complex<double>> y(x.size());
        m_operator->Apply(x, y);
        return y;
    }

    virtual void FindElasticModes(int num_modes, int num_elastic, double w2, std::vector<Mode>& modes) override {
        AddClosestModes(*m_operator, m_sigma, -w2, num_modes, num_elastic, modes);
        MakeShapesReal(w2, modes);
    }

    virtual ChVectorDynamic<std::complex<double>> GetMultipliers(const Mode& mode) override {
        if (!m_operator)  // there were requests for rigid-body modes only
            return m_problem.GetMultipliers(0, mode.u.real()).cast<std::complex<double>>();
        ChVectorDynamic<std::complex<double>> mu = m_operator->GetMultipliers(mode.lambda, mode.u);
        if (mode.u.imag().isZero(0))
            mu.imag().setZero();
        return mu;
    }

    // True if an eigenvalue is real, up to its error, which grows with the distance from the shift.
    bool IsReal(std::complex<double> lambda) const { return std::abs(lambda.imag()) <= 1e-3 * std::abs(lambda - m_sigma); }

    // Of a conjugate pair, which an unsymmetric stiffness matrix can have, the eigenvalue with positive imaginary part counts. The
    // infinite eigenvalues due to constraints and to coordinates without mass, which roundoff makes finite, do not.
    virtual bool IsMode(std::complex<double> lambda) const override { return std::abs(lambda) <= m_problem.GetFrequencyLimit() && (lambda.imag() >= 0 || IsReal(lambda)); }

    // Make the shapes of the modes with real eigenvalues real, and those of a repeated eigenvalue orthogonal in the mass matrix.
    // The iteration finds a complex multiple of a real eigenvector and, for a repeated eigenvalue, complex combinations of its
    // eigenvectors. The real and imaginary parts of m such vectors span a space of dimension m, and hence give a real basis.
    void MakeShapesReal(double w2, std::vector<Mode>& modes) const {
        const ChSparseMatrix& M = m_problem.GetMassMatrix();
        const ChSparseMatrix& K = m_problem.GetStiffnessMatrix();
        std::vector<bool> grouped(modes.size());
        for (size_t i = 0; i < modes.size(); i++)
            grouped[i] = modes[i].rigid_body_mode >= 0 || !IsReal(modes[i].lambda);

        for (size_t i = 0; i < modes.size(); i++) {
            if (grouped[i])
                continue;
            // the modes with nearly the same eigenvalue as this one, or as another one of the group
            std::vector<size_t> group = {i};
            grouped[i] = true;
            for (size_t a = 0; a < group.size(); a++) {
                const Mode& mode_a = modes[group[a]];
                for (size_t b = i + 1; b < modes.size(); b++) {
                    const double size = std::max({mode_a.distance, modes[b].distance, std::abs(mode_a.lambda)});
                    if (!grouped[b] && std::abs(mode_a.lambda.real() - modes[b].lambda.real()) <= 10 * m_tolerance * size) {
                        grouped[b] = true;
                        group.push_back(b);
                    }
                }
            }

            // a real basis V of the space of their vectors, orthonormal in the mass matrix
            const int m = static_cast<int>(group.size());
            Eigen::MatrixXd X(m_problem.GetNumCoordinates(), 2 * m);
            for (int a = 0; a < m; a++) {
                const ChVectorDynamic<std::complex<double>>& u = modes[group[a]].u;
                X.col(2 * a) = u.real() / GetMassNorm(u);
                X.col(2 * a + 1) = u.imag() / GetMassNorm(u);
            }
            const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> mass(X.transpose() * (M * X));
            Eigen::MatrixXd V = X * (mass.eigenvectors().rightCols(m) * mass.eigenvalues().tail(m).cwiseSqrt().cwiseInverse().asDiagonal());

            // the modes in this space, by increasing frequency. If unsymmetric forces couple them, they remain as they are
            std::vector<double> eigvals;
            for (size_t a : group)
                eigvals.push_back(modes[a].lambda.real());
            std::sort(eigvals.begin(), eigvals.end(), std::greater<double>());
            if (m > 1) {
                const Eigen::MatrixXd H = V.transpose() * (K * V);
                const double size = std::abs(modes[i].lambda) + modes[i].distance;
                if (!((H - H.transpose()).norm() <= 100 * m_tolerance * size + 10 * m_rigid_body.GetRoundingError()))
                    continue;
                const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> stiffness(0.5 * (H + H.transpose()));
                V = (V * stiffness.eigenvectors()).eval();
            }
            for (int a = 0; a < m; a++) {
                Mode& mode = modes[group[a]];
                mode.lambda = eigvals[a];
                mode.distance = std::abs(eigvals[a] + w2);
                mode.u = V.col(a).cast<std::complex<double>>();
            }
        }
    }

    std::unique_ptr<ChKrylovSchurEig::ConstrainedShiftInvertOperator> m_operator;
    double m_sigma = 0;  // shift of the operator
};

// Search for the modes of a damped system with the Krylov-Schur method.
// The modes are eigenpairs of (lambda^2*M + lambda*R + K)*u + Cq'*mu = 0 with Cq*u = 0. The eigenvalue of a mode with the angular
// frequency w is i*w if it is not damped.
class DampedModeSearch : public KrylovSchurModeSearch<ChModeSearch<std::complex<double>>> {
  public:
    using BaseType = KrylovSchurModeSearch<ChModeSearch<std::complex<double>>>;

    DampedModeSearch(const ChSparseMatrix& M,
                     const ChSparseMatrix& R,
                     const ChSparseMatrix& K,
                     const ChSparseMatrix& Cq,
                     bool scale_constraints,
                     double tolerance,
                     int max_iterations,
                     std::shared_ptr<ChDirectSolverLScomplex> linear_solver)
        : BaseType(M, K, Cq, scale_constraints, tolerance, max_iterations, linear_solver), m_R(m_problem.Scale(R)) {}

    virtual void Setup() override {
        BaseType::Setup();
        m_problem.ClearFactorization();  // that of the rigid-body modes

        // first elastic frequency and scale of the velocities; without stiffness, the size of the damping rates
        const ChVectorDynamic<> damping_rates = ChVectorDynamic<>(m_R.diagonal()).cwiseAbs();
        m_first_frequency = m_rigid_body.GetFirstElasticFrequency();
        if (m_first_frequency > 0) {
            m_velocity_scale = 3 * std::sqrt(m_first_frequency * m_rigid_body.GetFrequencies().back());
        } else {
            m_first_frequency = damping_rates.size() > 0 && damping_rates.maxCoeff() > 0 ? damping_rates.mean() : 1;
            m_velocity_scale = m_first_frequency;
        }

        // For any mode, |lambda|^2*u^H*M*u <= |lambda|*|u^H*R*u| + |u^H*K*u|. The factor allows for a mass matrix that is not diagonal
        m_eigenvalue_limit = 100 * (m_R.norm() + std::sqrt(m_problem.GetStiffnessMatrix().norm()));

        // The invariant subspace of the rigid-body modes p in the states [u; lambda*u/g] consists of [p; 0] and, for the modes
        // without damping forces, [0; p]: zero is then a defective eigenvalue. Without damping: R*p is zero up to roundoff
        const int n = m_problem.GetNumCoordinates();
        const int num_rigid = m_rigid_body.GetNumModes();
        const ChMatrixDynamic<>& rigid_body_modes = m_rigid_body.GetScaledModes();
        Eigen::MatrixXd undamped(n, 0);
        if (num_rigid > 0) {
            const Eigen::JacobiSVD<Eigen::MatrixXd> svd(m_R * rigid_body_modes, Eigen::ComputeThinV);
            const double zero =
                std::max({10 * std::numeric_limits<double>::epsilon() * damping_rates.maxCoeff(), 1e-6 * m_first_frequency, 3 * std::sqrt(m_rigid_body.GetRoundingError())});
            int num_undamped = 0;
            while (num_undamped < num_rigid && svd.singularValues()(num_rigid - 1 - num_undamped) <= zero)
                num_undamped++;
            undamped = rigid_body_modes * svd.matrixV().rightCols(num_undamped);
        }
        ChMatrixDynamic<std::complex<double>> states = ChMatrixDynamic<std::complex<double>>::Zero(2 * n, num_rigid + undamped.cols());
        states.topLeftCorner(n, num_rigid) = rigid_body_modes.cast<std::complex<double>>();
        states.bottomRightCorner(n, undamped.cols()) = undamped.cast<std::complex<double>>();
        SetKnownSubspace(states);
    }

    virtual int GetEigenvectorSize(bool positions_only) const override {
        return positions_only ? m_problem.GetNumCoordinates() : 2 * m_problem.GetNumCoordinates() + m_problem.GetNumConstraints();
    }

    // Eigenvector of a mode in the original coordinates: the positions u or the full state [u; lambda*u; mu].
    virtual ChVectorDynamic<std::complex<double>> GetEigenvector(const Mode& mode, bool positions_only) const override {
        ChVectorDynamic<std::complex<double>> x = BaseType::GetEigenvector(mode, positions_only);
        if (!positions_only)
            x.segment(mode.u.size(), mode.u.size()) = mode.lambda * x.head(mode.u.size());
        return x.normalized();
    }

  private:
    virtual std::vector<Mode> FindClosestModes(int num_modes, double w) override {
        const int num_rigid = m_rigid_body.GetNumModes();
        if (m_rigid_body.GetFrequencies().empty())  // the constraints leave no motion
            return {};

        // The rigid-body modes are known. Their eigenvalue is zero, at the distance w
        std::vector<Mode> modes;
        for (int i = 0; i < num_rigid; i++)
            modes.push_back({0.0, w, i, m_rigid_body.GetScaledModes().col(i).cast<std::complex<double>>(), {}});

        // For the others, the first goal is two eigenvalues for each mode wanted, since the conjugate of an eigenvalue may be almost
        // as close to the shift; at a low base frequency, the rigid-body modes are among those wanted
        SetupOperator(w);
        const int num_eigs = w < 0.5 * m_first_frequency ? 2 * std::max(num_modes - num_rigid, 0) + 2 : 2 * num_modes;
        AddClosestModes(*m_operator, std::complex<double>(0, m_shift), std::complex<double>(0, w), num_modes, num_eigs, modes);

        KeepClosest(modes, num_modes);
        for (const auto& mode : modes) {
            if (mode.rigid_body_mode < 0 && !IsAccurate(mode, w)) {
                std::ostringstream msg;
                msg << "ChGeneralizedEigenSolverKrylovSchur: inaccurate mode with eigenvalue " << mode.lambda << ", found around the angular frequency " << w;
                throw std::runtime_error(msg.str());
            }
        }
        return modes;
    }

    virtual ChVectorDynamic<std::complex<double>> GetMultipliers(const Mode& mode) override { return m_operator->GetMultipliers(mode.lambda, mode.u); }

    // Of the two eigenvalues of an oscillating mode, the one with positive imaginary part counts; an imaginary part within the
    // errors, which grow with the distance from the shift, counts as zero. Two kinds of eigenvalues do not count:
    // - zero, which the iteration can find again if it is defective without [0; p] being an eigenvector, as for spinning bodies:
    //   it belongs to a rigid-body mode;
    // - those above the limit for the modes of this system: the infinite eigenvalues due to constraints and to coordinates
    //   without mass, which roundoff makes finite.
    virtual bool IsMode(std::complex<double> lambda) const override {
        if (m_rigid_body.GetNumModes() > 0 && std::abs(lambda) < 1e-6 * m_first_frequency)
            return false;
        if (!(std::abs(lambda) <= m_eigenvalue_limit))
            return false;
        return lambda.imag() >= -std::max(1e-5, 10 * m_tolerance) * std::abs(lambda - std::complex<double>(0, m_shift));
    }

    // True if a mode found around i*w satisfies the equations of the system, projected on the mode.
    // The terms of u^H*(lambda^2*M + lambda*R + K)*u cancel up to the error of the eigenvalue, relative to its distance from
    // i*w, and the rounding errors of the strain energy.
    bool IsAccurate(const Mode& mode, double w) const {
        const std::complex<double> mass = mode.u.dot(m_problem.GetMassMatrix() * mode.u);
        const std::complex<double> damping = mode.lambda * mode.u.dot(m_R * mode.u);
        const std::complex<double> stiffness = mode.u.dot(m_problem.GetStiffnessMatrix() * mode.u);
        const double size = std::pow(std::abs(mode.lambda) + w, 2) * std::abs(mass) + std::abs(damping) + std::abs(stiffness);
        return std::abs(mode.lambda * mode.lambda * mass + damping + stiffness) <= 100 * m_tolerance * size + 10 * m_rigid_body.GetRoundingError() * std::abs(mass);
    }

    // Set up the shift-and-invert operator of the search for modes around i*w.
    // The shift is i*w, unless it is so close to an eigenvalue that the rounding errors of the operator spoil the others. The
    // lowest natural frequencies are known, and so are the rigid-body modes, with eigenvalue zero. Closeness to another eigenvalue
    // shows in the growth of a vector to which the operator is applied; the shift is then moved and the operator set up again.
    // This vector, in which the eigenvectors of the closest eigenvalues dominate, is also the start vector of the iteration.
    void SetupOperator(double w) {
        const double shift2 = m_rigid_body.GetShift(w * w);
        m_shift = shift2 > w * w ? std::sqrt(shift2) : w;
        if (m_rigid_body.GetNumModes() > 0)
            m_shift = std::max(m_shift, 1e-4 * m_first_frequency);

        const int max_attempts = 4;
        for (int attempt = 1;; attempt++) {
            try {
                m_operator = std::make_unique<ChKrylovSchurEig::QuadraticShiftInvertOperator>(m_problem.GetMassMatrix(), m_R, m_problem.GetStiffnessMatrix(),
                                                                                              m_problem.GetConstraintJacobian(), std::complex<double>(0, m_shift),
                                                                                              std::max(m_shift, m_velocity_scale), m_linear_solver);
                m_start_vector = m_random_vector;
                for (int i = 0; i < 2; i++) {
                    ChVectorDynamic<std::complex<double>> x = m_start_vector - m_known_subspace * (m_known_subspace.adjoint() * m_start_vector);
                    x.normalize();
                    m_operator->Apply(x, m_start_vector);
                }
                const double growth = (m_start_vector - m_known_subspace * (m_known_subspace.adjoint() * m_start_vector)).norm();
                if (growth * std::max(m_shift, 1e-3 * m_first_frequency) < 1e5 || attempt == max_attempts)
                    return;
            } catch (const std::invalid_argument&) {  // the factorization failed
                if (attempt == max_attempts)
                    throw;
            }
            m_shift = std::max(1.02 * m_shift, 0.1 * m_first_frequency);
        }
    }

    ChSparseMatrix m_R;             // damping matrix
    double m_first_frequency = 0;   // first elastic frequency
    double m_velocity_scale = 0;    // scale of the velocities in the states, at least
    double m_eigenvalue_limit = 0;  // upper limit for the magnitudes of the eigenvalues

    std::unique_ptr<ChKrylovSchurEig::QuadraticShiftInvertOperator> m_operator;
    double m_shift = 0;  // the shift of the operator is i times this angular frequency
};

}  // namespace

int ChGeneralizedEigenSolverKrylovSchur::SolveUndamped(const ChSparseMatrix& M,
                                                       const ChSparseMatrix& K,
                                                       const ChSparseMatrix& Cq,
                                                       ChMatrixDynamic<ScalarType>& eigvects,
                                                       ChVectorDynamic<ScalarType>& eigvals,
                                                       const std::list<std::pair<int, double>>& requests,
                                                       bool scaleCq,
                                                       bool positions_only) const {
    UndampedModeSearch search(M, K, Cq, scaleCq, m_tolerance, m_max_iterations, m_linear_solver);
    return SolveModes(search, requests, positions_only, eigvects, eigvals);
}

int ChGeneralizedEigenSolverKrylovSchur::SolveQuadratic(const ChSparseMatrix& M,
                                                        const ChSparseMatrix& R,
                                                        const ChSparseMatrix& K,
                                                        const ChSparseMatrix& Cq,
                                                        ChMatrixDynamic<ScalarType>& eigvects,
                                                        ChVectorDynamic<ScalarType>& eigvals,
                                                        const std::list<std::pair<int, double>>& requests,
                                                        bool scaleCq,
                                                        bool positions_only) const {
    DampedModeSearch search(M, R, K, Cq, scaleCq, m_tolerance, m_max_iterations, m_linear_solver);
    return SolveModes(search, requests, positions_only, eigvects, eigvals);
}

}  // end namespace chrono
