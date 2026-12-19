// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2022 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Krylov-Schur method of G. W. Stewart, "A Krylov-Schur algorithm for large
// eigenproblems", SIAM J. Matrix Anal. Appl. 23(3):601-614, 2001.
// =============================================================================
// Authors: Alessandro Tasora
// =============================================================================

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "chrono/solver/ChKrylovSchurEig.h"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/SparseCore>

namespace chrono {

// -----------------------------------------------------------------------------

ChKrylovSchurEig::ShiftInvertOperator::ShiftInvertOperator(const ChSparseMatrix& As,
                                                           const ChSparseMatrix& Bs,
                                                           std::complex<double> sigma,
                                                           std::shared_ptr<ChDirectSolverLScomplex> linear_solver)
    : m_B(Bs.cast<std::complex<double>>()), m_linear_solver(linear_solver) {
    m_linear_solver->A() = As.cast<std::complex<double>>() - sigma * Bs.cast<std::complex<double>>();
    if (!m_linear_solver->Setup())  // factorize
        throw std::invalid_argument("ChKrylovSchurEig: factorization failed with the given shift");
}

void ChKrylovSchurEig::ShiftInvertOperator::Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) {
    m_linear_solver->Solve(m_B * x);
    y = m_linear_solver->x();
}

// -----------------------------------------------------------------------------

ChKrylovSchurEig::ConstrainedSystem::ConstrainedSystem(const std::vector<std::pair<std::complex<double>, const ChSparseMatrix*>>& terms,
                                                       const ChSparseMatrix& Cq,
                                                       std::shared_ptr<ChDirectSolverLScomplex> linear_solver)
    : m_num_coordinates(static_cast<int>(Cq.cols())), m_constraint_scale(1), m_rhs(Cq.cols() + Cq.rows()), m_linear_solver(linear_solver) {
    const int n = m_num_coordinates;
    const int m = static_cast<int>(Cq.rows());
    std::vector<Eigen::Triplet<std::complex<double>>> entries;
    ChVectorDynamic<std::complex<double>> diagonal = ChVectorDynamic<std::complex<double>>::Zero(n);
    for (const auto& term : terms) {
        for (int i = 0; i < term.second->outerSize(); i++) {
            for (ChSparseMatrix::InnerIterator it(*term.second, i); it; ++it) {
                const std::complex<double> value = term.first * it.value();
                entries.emplace_back(static_cast<int>(it.row()), static_cast<int>(it.col()), value);
                if (it.row() == it.col())
                    diagonal(it.row()) += value;
            }
        }
    }

    // the constraints, scaled to the size of the other entries
    const double size = n > 0 ? diagonal.cwiseAbs().mean() : 0;
    if (size > 0)
        m_constraint_scale = size;
    for (int i = 0; i < Cq.outerSize(); i++) {
        for (ChSparseMatrix::InnerIterator it(Cq, i); it; ++it) {
            const double value = m_constraint_scale * it.value();
            entries.emplace_back(n + static_cast<int>(it.row()), static_cast<int>(it.col()), value);
            entries.emplace_back(static_cast<int>(it.col()), n + static_cast<int>(it.row()), value);
        }
        entries.emplace_back(n + i, n + i, -1e-14 * m_constraint_scale);  // keeps the matrix regular if the constraints are redundant
    }

    m_linear_solver->A().resize(n + m, n + m);
    m_linear_solver->A().setFromTriplets(entries.begin(), entries.end());
    if (!m_linear_solver->Setup())  // factorize
        throw std::invalid_argument("ChKrylovSchurEig: factorization failed with the given shift");
}

void ChKrylovSchurEig::ConstrainedSystem::Solve(const ChVectorDynamic<std::complex<double>>& f) {
    m_rhs.setZero();
    m_rhs.head(m_num_coordinates) = f;
    m_linear_solver->Solve(m_rhs);
}

// -----------------------------------------------------------------------------

ChKrylovSchurEig::ConstrainedShiftInvertOperator::ConstrainedShiftInvertOperator(const ChSparseMatrix& M,
                                                                                 const ChSparseMatrix& K,
                                                                                 const ChSparseMatrix& Cq,
                                                                                 std::complex<double> sigma,
                                                                                 std::shared_ptr<ChDirectSolverLScomplex> linear_solver)
    : m_M(M.cast<std::complex<double>>()), m_sigma(sigma), m_system({{sigma, &M}, {1.0, &K}}, Cq, linear_solver) {}

void ChKrylovSchurEig::ConstrainedShiftInvertOperator::Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) {
    m_system.Solve(-(m_M * x));
    y = m_system.GetPositions();
}

ChVectorDynamic<std::complex<double>> ChKrylovSchurEig::ConstrainedShiftInvertOperator::GetMultipliers(std::complex<double> lambda,
                                                                                                       const ChVectorDynamic<std::complex<double>>& u) {
    // (K + lambda*M)*u + Cq'*mu = 0 and Cq*u = 0, written with the matrix K + sigma*M
    m_system.Solve((m_sigma - lambda) * (m_M * u));
    return m_system.GetMultipliers();
}

// -----------------------------------------------------------------------------

ChKrylovSchurEig::QuadraticShiftInvertOperator::QuadraticShiftInvertOperator(const ChSparseMatrix& M,
                                                                             const ChSparseMatrix& R,
                                                                             const ChSparseMatrix& K,
                                                                             const ChSparseMatrix& Cq,
                                                                             std::complex<double> sigma,
                                                                             double g,
                                                                             std::shared_ptr<ChDirectSolverLScomplex> linear_solver)
    : m_M(M.cast<std::complex<double>>()),
      m_R(R.cast<std::complex<double>>()),
      m_sigma(sigma),
      m_g(g),
      m_system({{sigma * sigma, &M}, {sigma, &R}, {1.0, &K}}, Cq, linear_solver) {}

void ChKrylovSchurEig::QuadraticShiftInvertOperator::Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) {
    // For x = [a; b], the state y = [u; w] with (A - sigma*B)*y = B*x, written as one equation for u
    const Eigen::Index n = m_M.rows();
    const ChVectorDynamic<std::complex<double>> a = x.head(n);
    const ChVectorDynamic<std::complex<double>> b = x.tail(n);
    m_system.Solve(-(m_M * (m_g * b + m_sigma * a) + m_R * a));
    y.head(n) = m_system.GetPositions();
    y.tail(n) = (a + m_sigma * y.head(n)) / m_g;
}

ChVectorDynamic<std::complex<double>> ChKrylovSchurEig::QuadraticShiftInvertOperator::GetMultipliers(std::complex<double> lambda, const ChVectorDynamic<std::complex<double>>& u) {
    // Q(lambda)*u + Cq'*mu = 0 and Cq*u = 0, with Q(lambda) = lambda^2*M + lambda*R + K, written with the matrix Q(sigma)
    m_system.Solve((m_sigma * m_sigma - lambda * lambda) * (m_M * u) + (m_sigma - lambda) * (m_R * u));
    return m_system.GetMultipliers();
}

// -----------------------------------------------------------------------------
// Implementation of the Krylov-Schur method (Stewart, 2001).

namespace {

using KrylovVector = ChVectorDynamic<std::complex<double>>;
using KrylovMatrix = Eigen::Matrix<std::complex<double>, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor>;

// Vectors and eigenvalues below this fraction of the norm of the operator are roundoff.
const double roundoff = 1e-14;

// Number of iterations without a further converged eigenvalue after which a search ends.
const int max_stalled_iterations = 40;

// Move the eigenvalue at position i of the Schur form U*T*U^H up to position j < i.
// Eigen has no function for this: the eigenvalue is moved by swaps of adjacent diagonal entries, each done with a Givens
// rotation.
void MoveEigenvalueUp(KrylovMatrix& U, KrylovMatrix& T, int i, int j) {
    for (int k = i - 1; k >= j; k--) {
        Eigen::JacobiRotation<std::complex<double>> rotation;
        rotation.makeGivens(T(k, k + 1), T(k + 1, k + 1) - T(k, k));
        T.applyOnTheLeft(k, k + 1, rotation.adjoint());
        T.applyOnTheRight(k, k + 1, rotation);
        U.applyOnTheRight(k, k + 1, rotation);
        T(k + 1, k) = 0;
    }
}

// Krylov-Schur decomposition A*Q_k = Q_k*S_k + q_{k+1}*b^H of order k of an operator A.
// The columns of Q_{k+1} = [Q_k, q_{k+1}] are orthonormal, the Rayleigh quotient S_k is upper triangular after each
// iteration (a Schur form, with the Ritz values on its diagonal), and b holds the residual coefficients of the Ritz pairs.
// The matrix H holds S_k in its leading rows and b^H in its last row. A Ritz pair whose residual coefficient is small has
// converged: it is locked (deflated), that is, the iterations work on the remaining part only. The locked pairs come
// first. In complex arithmetic the Schur form is triangular, so each eigenvalue is selected, tested for convergence and
// locked on its own.
class KrylovSchurDecomposition {
  public:
    // Decomposition of order zero, with room for the given order.
    KrylovSchurDecomposition(ChKrylovSchurEig::Operator& op, int size, int max_order, double tolerance)
        : m_op(op), m_size(size), m_tolerance(tolerance), m_order(0), m_num_locked(0), m_norm(0), m_invariant(true) {
        Reserve(max_order);
    }

    // Lock an invariant subspace of the operator, spanned by the columns of S, before anything else.
    // Its basis is refined by subspace iteration while that reduces its error (it does not if the operator has larger
    // eigenvalues elsewhere), and then rotated to make the Rayleigh quotient triangular.
    void LockSubspace(const KrylovMatrix& S) {
        const int k = static_cast<int>(S.cols());
        KrylovMatrix Q = Orthonormalize(S);
        double smallest_error = std::numeric_limits<double>::infinity();
        for (int step = 0; step < 4; step++) {
            KrylovMatrix AQ(m_size, k);
            for (int i = 0; i < k; i++)
                AQ.col(i) = Apply(Q.col(i));
            const KrylovMatrix H = Q.adjoint() * AQ;
            const double error = (AQ - Q * H).norm();
            if (!(error < smallest_error))
                break;
            smallest_error = error;
            Eigen::ComplexSchur<KrylovMatrix> schur(H, true);
            m_Q.leftCols(k) = Q * schur.matrixU();
            m_H.topLeftCorner(k, k) = schur.matrixT().triangularView<Eigen::Upper>();
            if (error <= 0.01 * m_tolerance * m_H.diagonal().head(k).cwiseAbs().minCoeff())
                break;
            Q = Orthonormalize(AQ);
        }
        m_num_locked = k;
        m_order = k;
    }

    // Start a new Krylov subspace, orthogonal to the locked vectors.
    // Two applications of the operator remove the components of the start vector in its null space. Returns false if
    // nothing but roundoff remains: the operator has no further nonzero eigenvalues.
    bool Start(const KrylovVector& v0) {
        KrylovVector v = v0;
        m_order = m_num_locked;
        Orthogonalize(v, m_num_locked);
        double norm = v.norm();
        for (int i = 0; i < 2; i++) {
            if (!(norm > 0))
                return false;
            v = Apply(v / norm);
            Orthogonalize(v, m_num_locked);
            norm = v.norm();
            if (!(norm > roundoff * m_norm))
                return false;
        }
        m_Q.col(m_num_locked) = v / norm;
        m_H.row(m_num_locked).setZero();
        m_invariant = false;
        return true;
    }

    // One iteration towards num_eigs locked eigenvalues.
    // The decomposition is expanded to order subspace_size by Arnoldi steps, the Rayleigh quotient of the part that is not
    // locked brought to Schur form with its Ritz values by decreasing magnitude, and the decomposition truncated to the
    // wanted Ritz values and num_extra more, which speed up the convergence. Ritz pairs that have converged are locked; if
    // the subspace is invariant, these are all of them.
    void Iterate(int num_eigs, int num_extra, int subspace_size) {
        Reserve(subspace_size);
        Expand(subspace_size);

        // Schur form of the active part, the largest Ritz values first. The decomposition is transformed accordingly: the
        // coupling block of the locked part, the active basis vectors and the residual row are rotated by the Schur vectors U
        const int p = m_num_locked;
        const int num_active = m_order - p;
        Eigen::ComplexSchur<KrylovMatrix> schur(m_H.block(p, p, num_active, num_active), true);
        KrylovMatrix U = schur.matrixU();
        KrylovMatrix T = schur.matrixT().triangularView<Eigen::Upper>();
        const int num_kept = m_invariant ? num_active : std::min(num_active, num_eigs - p + num_extra);
        for (int j = 0; j < num_kept; j++) {
            Eigen::Index largest = 0;
            T.diagonal().tail(num_active - j).cwiseAbs().maxCoeff(&largest);
            MoveEigenvalueUp(U, T, j + static_cast<int>(largest), j);
        }
        m_H.block(p, p, num_active, num_active) = T;
        m_H.block(0, p, p, num_active) = (m_H.block(0, p, p, num_active) * U).eval();
        m_Q.middleCols(p, num_active) = (m_Q.middleCols(p, num_active) * U).eval();
        Eigen::RowVectorXcd b = m_H(m_order, m_order - 1) * U.row(num_active - 1);

        // truncation: the last basis vector becomes the one after those kept
        const int k = p + num_kept;
        m_Q.col(k) = m_Q.col(m_order).eval();
        m_H.row(k).setZero();
        m_H.row(k).segment(p, num_kept) = b.head(num_kept);
        m_order = k;

        // locking of the leading Ritz pairs that have converged, in order: |b_i| < max(||H||_F * epsilon, tol * |lambda_i|)
        const double epsilon = 2e-16;
        const double smallest = epsilon * m_H.topLeftCorner(k + 1, k).norm();
        if (m_invariant)
            m_num_locked = k;
        while (m_num_locked < std::min(num_eigs, k) && std::abs(m_H(k, m_num_locked)) <= std::max(smallest, m_tolerance * std::abs(m_H(m_num_locked, m_num_locked))))
            m_num_locked++;
    }

    // Number of locked eigenvalues.
    int GetNumLocked() const { return m_num_locked; }

    // Order of the decomposition.
    int GetOrder() const { return m_order; }

    // Largest magnitude of an eigenvalue that the Krylov subspace contains approximately, but that has not converged.
    // This is the magnitude of the first Ritz value that is not locked, plus its residual; infinite if there is none.
    double GetUnconvergedMagnitude() const {
        if (m_order == m_num_locked)
            return std::numeric_limits<double>::infinity();
        return std::abs(m_H(m_num_locked, m_num_locked)) + std::abs(m_H(m_order, m_num_locked));
    }

    // True if the basis spans an invariant subspace of the operator: to find further eigenvalues, a new Krylov subspace must
    // be started.
    bool IsInvariant() const { return m_invariant; }

    // The i-th locked eigenvalue.
    std::complex<double> GetEigenvalue(int i) const { return m_H(i, i); }

    // Eigenvector of the i-th locked eigenvalue, by back substitution in the triangular Rayleigh quotient.
    // An eigenvalue that is equal to another one within the tolerance, with as small a coupling between the two, is a copy
    // of a repeated eigenvalue. The coupling is an error, and without it the eigenvectors of the copies are independent.
    KrylovVector GetEigenvector(int i) const {
        const std::complex<double> lambda = m_H(i, i);
        const double copy_tol = 10 * m_tolerance * std::abs(lambda);
        KrylovVector y = KrylovVector::Zero(i + 1);
        y(i) = 1;
        for (int j = i - 1; j >= 0; j--) {
            const std::complex<double> coupling = (m_H.row(j).segment(j + 1, i - j) * y.segment(j + 1, i - j)).value();
            std::complex<double> difference = m_H(j, j) - lambda;
            if (std::abs(difference) <= copy_tol && std::abs(coupling) <= copy_tol)
                continue;
            if (std::abs(difference) < roundoff * m_norm)
                difference = roundoff * m_norm;
            y(j) = -coupling / difference;
            if (std::abs(y(j)) > 1e100)  // prevent an overflow: the length of y does not matter
                y /= std::abs(y(j));
        }
        return (m_Q.leftCols(i + 1) * y).normalized();
    }

  private:
    // Make room for a decomposition of the given order.
    void Reserve(int order) {
        if (m_H.cols() < order) {
            m_Q.conservativeResize(m_size, order + 1);
            m_H.conservativeResizeLike(KrylovMatrix::Zero(order + 1, order));
        }
    }

    // Orthonormal basis of the columns of X.
    static KrylovMatrix Orthonormalize(const KrylovMatrix& X) { return Eigen::HouseholderQR<KrylovMatrix>(X).householderQ() * KrylovMatrix::Identity(X.rows(), X.cols()); }

    // Product of the operator with a unit vector.
    KrylovVector Apply(const KrylovVector& x) {
        KrylovVector y(m_size);
        m_op.Apply(x, y);
        const double norm = y.norm();
        if (!std::isfinite(norm))
            throw std::runtime_error("ChKrylovSchurEig: the operator returned infinite or undefined values");
        m_norm = std::max(m_norm, norm);
        return y;
    }

    // Orthogonalize v against the first k basis vectors by two Gram-Schmidt passes, and return its components along them.
    KrylovVector Orthogonalize(KrylovVector& v, int k) const {
        KrylovVector w = m_Q.leftCols(k).adjoint() * v;
        v -= m_Q.leftCols(k) * w;
        KrylovVector w2 = m_Q.leftCols(k).adjoint() * v;
        v -= m_Q.leftCols(k) * w2;
        return w + w2;
    }

    // Expand the decomposition to the given order by Arnoldi steps, or less if the subspace becomes invariant.
    void Expand(int order) {
        for (int k = m_order; k < order; k++) {
            KrylovVector v = Apply(m_Q.col(k));
            m_H.col(k).setZero();
            m_H.col(k).head(k + 1) = Orthogonalize(v, k + 1);
            const double norm = v.norm();
            m_order = k + 1;
            m_H.row(k + 1).setZero();
            if (!(norm > roundoff * m_norm) || k + 1 == m_size) {
                m_invariant = true;
                m_Q.col(k + 1).setZero();
                return;
            }
            m_H(k + 1, k) = norm;
            m_Q.col(k + 1) = v / norm;
        }
    }

    ChKrylovSchurEig::Operator& m_op;  // operator A
    const int m_size;                  // size of A
    const double m_tolerance;          // convergence tolerance, relative to the magnitude of each eigenvalue
    KrylovMatrix m_Q;                  // orthonormal basis, as columns
    KrylovMatrix m_H;                  // Rayleigh quotient over the residual row
    int m_order;                       // order of the decomposition
    int m_num_locked;                  // number of locked Ritz pairs
    double m_norm;                     // norm of A, from the largest product with a unit vector
    bool m_invariant;                  // true if the basis spans an invariant subspace
};

}  // namespace

// -----------------------------------------------------------------------------

ChKrylovSchurEig::ChKrylovSchurEig()
    : m_max_iterations(500), m_tolerance(1e-6), m_num_converged(0), m_num_iterations(0), m_num_missed(0), m_complete_magnitude(std::numeric_limits<double>::infinity()) {}

bool ChKrylovSchurEig::Solve(Operator& op,
                             const ChVectorDynamic<std::complex<double>>& v0,
                             int num_eigs,
                             int subspace_size,
                             ChMatrixDynamic<std::complex<double>>& eigvects,
                             ChVectorDynamic<std::complex<double>>& eigvals) {
    // wanted: the num_eigs eigenvalues of largest magnitude
    auto wanted = [num_eigs](const ChVectorDynamic<std::complex<double>>& found) { return found.size() < num_eigs ? 0.0 : std::abs(found(num_eigs - 1)); };
    Solve(op, v0, num_eigs, subspace_size, wanted, eigvects, eigvals);
    if (m_num_converged > num_eigs) {
        m_num_converged = num_eigs;
        eigvals.conservativeResize(num_eigs);
        eigvects.conservativeResize(Eigen::NoChange, num_eigs);
    }
    return m_num_converged == num_eigs;
}

bool ChKrylovSchurEig::Solve(Operator& op,
                             const ChVectorDynamic<std::complex<double>>& v0,
                             int num_eigs,
                             int subspace_size,
                             const WantedMagnitude& wanted,
                             ChMatrixDynamic<std::complex<double>>& eigvects,
                             ChVectorDynamic<std::complex<double>>& eigvals) {
    // Each restart must have room beyond the wanted Ritz pairs, unless the subspace is the whole space.
    const int size = static_cast<int>(v0.size());
    const int num_left_out = static_cast<int>(m_invariant_subspace.cols());
    const int num_free = size - num_left_out;
    if (num_eigs < 1 || num_eigs > subspace_size || subspace_size > num_free || (num_eigs == subspace_size && subspace_size < num_free))
        throw std::invalid_argument("ChKrylovSchurEig: the sizes must satisfy 1 <= num_eigs < subspace_size <= problem size, or be all equal");

    // Start vectors after the first one: random, always the same ones.
    std::mt19937 generator;
    auto random_vector = [&generator, size]() {
        KrylovVector v(size);
        for (int i = 0; i < size; i++) {
            const double re = 2.0 * generator() / generator.max() - 1;
            const double im = 2.0 * generator() / generator.max() - 1;
            v(i) = std::complex<double>(re, im);
        }
        return v;
    };

    KrylovSchurDecomposition decomposition(op, size, num_left_out + subspace_size, m_tolerance);
    if (num_left_out > 0)
        decomposition.LockSubspace(m_invariant_subspace);
    m_num_iterations = 0;
    m_num_missed = 0;

    // Search until num_locked eigenvalues are locked, with a Krylov subspace of at most max_order vectors (the locked ones
    // included). The search can end before: it does not converge, or there are no further nonzero eigenvalues. If the
    // Krylov subspace becomes invariant, the search goes on from another start vector.
    enum class SearchResult { CONVERGED, NOT_CONVERGED, NO_MORE };
    auto search = [&](int num_locked, int max_order) {
        const int num_extra = (3 * (max_order - num_locked)) / 10;
        int num_stalled = 0;
        while (decomposition.GetNumLocked() < num_locked) {
            if (m_num_iterations >= m_max_iterations || num_stalled >= max_stalled_iterations)
                return SearchResult::NOT_CONVERGED;
            if (decomposition.IsInvariant() && !decomposition.Start(random_vector()))
                return SearchResult::NO_MORE;
            const int num_before = decomposition.GetNumLocked();
            decomposition.Iterate(num_locked, num_extra, max_order);
            m_num_iterations++;
            num_stalled = decomposition.GetNumLocked() > num_before ? 0 : num_stalled + 1;
        }
        return SearchResult::CONVERGED;
    };

    // The eigenvalues found, by decreasing magnitude, and their positions in the decomposition.
    std::vector<int> order;
    ChVectorDynamic<std::complex<double>> found;
    auto update_found = [&]() {
        order.clear();
        for (int i = num_left_out; i < decomposition.GetNumLocked(); i++)
            order.push_back(i);
        std::stable_sort(order.begin(), order.end(),
                         [&decomposition](int a, int b) { return std::abs(decomposition.GetEigenvalue(a)) > std::abs(decomposition.GetEigenvalue(b)); });
        found.resize(order.size());
        for (size_t i = 0; i < order.size(); i++)
            found(i) = decomposition.GetEigenvalue(order[i]);
    };

    // The first search, and further ones until all eigenvalues down to the wanted magnitude are found
    SearchResult result = SearchResult::NO_MORE;
    if (decomposition.Start(v0))
        result = search(num_left_out + num_eigs, num_left_out + subspace_size);
    update_found();
    while (result == SearchResult::CONVERGED && std::abs(found(found.size() - 1)) > wanted(found)) {
        const int num_locked = decomposition.GetNumLocked();
        if (num_locked == size)
            break;
        const int max_order = std::min(std::max(num_locked + std::max(num_eigs / 2, 30), decomposition.GetOrder() + 10), size);
        result = search(std::min(num_locked + std::max(num_eigs / 4, 4), max_order), max_order);
        update_found();
    }

    // If the search did not converge, it found the eigenvalues above those that its subspace only approximates
    const double unconverged = result == SearchResult::NOT_CONVERGED ? decomposition.GetUnconvergedMagnitude() : 0;

    // Look for eigenvalues that were missed, copies of repeated ones: from another start vector, orthogonal to all
    // eigenvectors found, find the next one. If it is larger than the magnitude down to which all should have been found, it
    // was missed, and others may be.
    m_complete_magnitude = 0;
    while (result != SearchResult::NO_MORE) {
        m_complete_magnitude = std::max(wanted(found), unconverged);
        const int num_locked = decomposition.GetNumLocked();
        if (num_locked == size || !decomposition.Start(random_vector()))
            break;
        const SearchResult check = search(num_locked + 1, std::min(num_locked + 20, size));
        if (check == SearchResult::NOT_CONVERGED) {
            if (decomposition.GetOrder() > num_locked && decomposition.GetUnconvergedMagnitude() > (1 + 1e-6) * m_complete_magnitude) {
                m_complete_magnitude = decomposition.GetUnconvergedMagnitude();
                result = SearchResult::NOT_CONVERGED;
            }
            break;
        }
        int num_missed = 0;
        for (int i = num_locked; i < decomposition.GetNumLocked(); i++) {
            if (std::abs(decomposition.GetEigenvalue(i)) > (1 + 1e-6) * m_complete_magnitude)
                num_missed++;
        }
        update_found();
        if (num_missed == 0)
            break;
        m_num_missed += num_missed;
    }

    eigvals = found;
    eigvects.resize(size, found.size());
    for (size_t i = 0; i < order.size(); i++)
        eigvects.col(i) = decomposition.GetEigenvector(order[i]);
    m_num_converged = static_cast<int>(found.size());

    return result != SearchResult::NOT_CONVERGED;
}

}  // end namespace chrono
