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
#include <numeric>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/SparseCore>

#include "chrono/solver/ChKrylovSchurEig.h"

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
// Implementation of the Krylov-Schur method (Stewart, 2001).
// The method keeps a Krylov-Schur decomposition A*Q_k = Q_k*S_k + q_{k+1}*b^H of order k: the columns of
// Q_{k+1} = [Q_k, q_{k+1}] are orthonormal, the Rayleigh quotient S_k is upper triangular (a Schur form, with the Ritz
// values on its diagonal), and b holds the residual coefficients of the Ritz pairs. Each restart expands the
// decomposition to order m by Arnoldi steps, computes the Schur form of the m x m Rayleigh quotient with the k wanted
// Ritz values (those of largest magnitude) in its leading block, and truncates the decomposition back to order k. A Ritz
// pair whose residual coefficient is small has converged: it is locked (deflated), and later restarts work on the
// remaining part only. The matrix H holds the Rayleigh quotient in its leading rows and b^H in its last row. In complex
// arithmetic the Schur form is triangular, so each eigenvalue is selected, tested for convergence and locked on its own.

namespace {

// Reorder the Schur decomposition U*T*U^H so that the selected eigenvalues come first on the diagonal of T.
// Eigen has no function for this: each selected eigenvalue is moved up by swaps of adjacent diagonal entries, each done
// with a Givens rotation.
void ReorderSchur(ChMatrixDynamic<std::complex<double>>& U, ChMatrixDynamic<std::complex<double>>& T, const ChVectorDynamic<bool>& select) {
    using std::swap;

    // build the permutation vector
    ChVectorDynamic<int> permutation(select.size());
    Eigen::Index ind = 0;
    for (Eigen::Index j = 0; j < select.size(); j++) {
        if (select(j)) {
            permutation(j) = ind;
            ind++;
        }
    }
    for (Eigen::Index j = 0; j < select.size(); j++) {
        if (!select(j)) {
            permutation(j) = ind;
            ind++;
        }
    }

    for (Eigen::Index i = 0; i < permutation.size() - 1; i++) {
        Eigen::Index j;
        for (j = i; j < permutation.size(); j++) {
            if (permutation(j) == i)
                break;
        }
        eigen_assert(permutation(j) == i);
        for (Eigen::Index k = j - 1; k >= i; k--) {
            Eigen::JacobiRotation<std::complex<double>> rotation;
            rotation.makeGivens(T(k, k + 1), T(k + 1, k + 1) - T(k, k));
            T.applyOnTheLeft(k, k + 1, rotation.adjoint());
            T.applyOnTheRight(k, k + 1, rotation);
            U.applyOnTheRight(k, k + 1, rotation);
            swap(permutation.coeffRef(k), permutation.coeffRef(k + 1));
        }
    }
}

// Test the convergence of the i-th Ritz pair (counted from 1) of the truncated decomposition.
// H is (k+1) x k, the Rayleigh quotient S_k over the residual row b^H; the Ritz pair has converged if
// |b_i| < max(||H||_F * epsilon, tol * |lambda_i|), with lambda_i = S_k(i, i).
bool TestConvergence(const ChMatrixDynamic<std::complex<double>>& H, int k, int i, double tol) {
    const double epsilon = 2e-16;
    return std::abs(H(k, i - 1)) < std::max(H.norm() * epsilon, std::abs(H(i - 1, i - 1)) * tol);
}

// Truncate the decomposition from order m to order k.
// Keep the first k basis vectors and the last one (q_{m+1}, which becomes q_{k+1}), and the leading k x k block of the
// Rayleigh quotient with the first k residual coefficients.
void TruncateKrylov(ChMatrixDynamic<std::complex<double>>& Q, ChMatrixDynamic<std::complex<double>>& H, const int k, const int m) {
    auto Qo = Q;
    auto Ho = H;

    Q.setZero(Qo.rows(), k + 1);
    Q << Qo.leftCols(k), Qo.col(m);

    H.setZero(k + 1, k);
    H << Ho(Eigen::seq(0, k - 1), Eigen::seq(0, k - 1)), Ho(m, Eigen::seq(0, k - 1));
}

// Compute the Schur decomposition of A and move its k eigenvalues of largest magnitude to the upper left block.
void SortSchur(ChMatrixDynamic<std::complex<double>>& US, ChMatrixDynamic<std::complex<double>>& TS, const ChMatrixDynamic<std::complex<double>>& A, const int k) {
    // Schur form A = U*T*U^H, with the eigenvalues of A on the diagonal of T, and their indices by decreasing magnitude
    Eigen::ComplexSchur<ChMatrixDynamic<std::complex<double>>> mschur(A, true);
    const ChMatrixDynamic<std::complex<double>>& U = mschur.matrixU();
    const ChMatrixDynamic<std::complex<double>>& T = mschur.matrixT();
    // TODO: maybe call computeFromHessenberg?

    ChVectorDynamic<std::complex<double>> es = T.diagonal();

    std::vector<int> ix(es.size());
    std::iota(ix.begin(), ix.end(), 0);
    std::sort(ix.begin(), ix.end(), [&](int a, int b) { return std::abs(es[a]) > std::abs(es[b]); });

    // Select the k eigenvalues of largest magnitude (change the selection to pick other eigenvalues)
    ChVectorDynamic<bool> select(es.size());
    select.setZero(es.size());
    for (int i = 0; i < k; ++i)
        select(ix[i]) = true;
    US = U;
    TS = T;
    ReorderSchur(US, TS, select);  // TODO: can US and TS be reordered in place?
}

// Expand the Krylov subspace by Arnoldi steps with two Gram-Schmidt passes.
// Build the columns sk+1, ..., ek of Q (column sk is only read) and the columns sk, ..., ek-1 of H.
void ExpandKrylov(ChMatrixDynamic<std::complex<double>>& Q,  // orthonormal basis, n x (k+1)
                  ChMatrixDynamic<std::complex<double>>& H,  // Rayleigh quotient over the residual row, (k+1) x k
                  ChKrylovSchurEig::Operator& op,            // operator A
                  int sk,                                    // start index
                  int ek                                     // end index
) {
    // TODO: could we avoid resizing?
    Q.conservativeResize(Eigen::NoChange, ek + 1);
    H.conservativeResizeLike(Eigen::MatrixXd::Zero(ek + 1, ek));

    for (int k = sk; k < ek; ++k) {
        ChVectorDynamic<std::complex<double>> v(Q.rows());
        // product with the last basis vector, orthogonalized against all basis vectors in two passes
        op.Apply(Q.col(k), v);
        ChVectorDynamic<std::complex<double>> w = Q.leftCols(k + 1).adjoint() * v;
        v = v - Q.leftCols(k + 1) * w;
        ChVectorDynamic<std::complex<double>> w2 = Q.leftCols(k + 1).adjoint() * v;
        v = v - Q.leftCols(k + 1) * w2;
        w = w + w2;
        double nv = v.norm();

        // next basis vector, and the new column of H: the projections w and the norm nv below them
        Q.col(k + 1) = v / nv;
        H(Eigen::seq(0, k), k) = w;
        H(k + 1, k) = nv;
    }
}

// Krylov-Schur iterations: find the invariant subspace of A for its k eigenvalues of largest magnitude.
// On return, Q and H hold a Krylov-Schur decomposition of order k whose first num_converged Ritz pairs have converged.
// Returns true if all k converged.
bool RunKrylovSchur(ChMatrixDynamic<std::complex<double>>& Q,         // orthonormal basis, n x (k+1)
                    ChMatrixDynamic<std::complex<double>>& H,         // Rayleigh quotient over the residual row, (k+1) x k
                    int& num_converged,                               // number of converged eigenvalues
                    int& num_iterations,                              // number of iterations
                    ChKrylovSchurEig::Operator& op,                   // operator A
                    const ChVectorDynamic<std::complex<double>>& v1,  // start vector
                    const int n,                                      // size of A
                    const int k,                                      // number of requested eigenvalues
                    const int m,                                      // largest dimension of the Krylov subspace
                    const int max_iterations,                         // maximum number of iterations
                    const double tol                                  // convergence tolerance
) {
    Q.setZero(n, m + 1);
    H.setZero(m + 1, m);
    Q.col(0) = v1.normalized();
    int p = 1;  // position (counted from 1) of the first Ritz pair not yet locked

    // initial decomposition of order k, built by Arnoldi steps from the start vector
    ExpandKrylov(Q, H, op, 0, k);

    // restarts
    int i = 0;
    while ((i < max_iterations) && (p <= k)) {
        i = i + 1;

        // expansion to order m
        ExpandKrylov(Q, H, op, k, m);

        // Schur form of the Rayleigh quotient without its locked part (rows and columns p to m, counted from 1), with
        // the wanted Ritz values first, and the decomposition transformed accordingly: the coupling block of the
        // locked part, the active basis vectors and the residual row are rotated by the Schur vectors U
        ChMatrixDynamic<std::complex<double>> U;
        ChMatrixDynamic<std::complex<double>> T;
        SortSchur(U, T, H(Eigen::seq(p - 1, m - 1), Eigen::seq(p - 1, m - 1)), k - p + 1);
        H(Eigen::seq(p - 1, m - 1), Eigen::seq(p - 1, m - 1)) = T;
        H(Eigen::seq(0, p - 1 - 1), Eigen::seq(p - 1, m - 1)) = H(Eigen::seq(0, p - 1 - 1), Eigen::seq(p - 1, m - 1)) * U;
        Q.middleCols(p - 1, m - p + 1) = Q.middleCols(p - 1, m - p + 1) * U;
        H.row(m)(Eigen::seq(p - 1, m - 1)) = H(m, m - 1) * U.bottomRows(1);

        // truncation to order k
        TruncateKrylov(Q, H, k, m);

        // deflation: lock the leading Ritz pairs that have converged, in order
        while (p <= k && TestConvergence(H, k, p, tol))
            p++;
    }

    num_iterations = i;
    num_converged = p - 1;
    return p > k;
}

}  // namespace

// -----------------------------------------------------------------------------

ChKrylovSchurEig::ChKrylovSchurEig() : m_max_iterations(500), m_tolerance(1e-6), m_num_converged(0), m_num_iterations(0) {}

bool ChKrylovSchurEig::Solve(Operator& op,
                             const ChVectorDynamic<std::complex<double>>& v0,
                             int num_eigs,
                             int subspace_size,
                             ChMatrixDynamic<std::complex<double>>& eigvects,
                             ChVectorDynamic<std::complex<double>>& eigvals) {
    // The basis of the Krylov subspace and the residual vector, subspace_size + 1 vectors in all, must be independent, and
    // each restart must have room beyond the wanted Ritz pairs.
    if (num_eigs < 1 || num_eigs >= subspace_size || subspace_size >= v0.size())
        throw std::invalid_argument("ChKrylovSchurEig: the sizes must satisfy 1 <= num_eigs < subspace_size < problem size");

    ChMatrixDynamic<std::complex<double>> Q;  // orthonormal basis of the Krylov subspace
    ChMatrixDynamic<std::complex<double>> H;  // Rayleigh quotient over the residual row
    bool converged = RunKrylovSchur(Q, H, m_num_converged, m_num_iterations, op, v0, (int)v0.size(), num_eigs, subspace_size, m_max_iterations, m_tolerance);

    // Converged eigenpairs of A, from those of the leading block of H. The block is upper triangular with the converged
    // eigenvalues first on its diagonal, so the eigenpairs of its leading nconv x nconv block are the converged ones.
    int nconv = m_num_converged;
    if (nconv == 0) {
        eigvals.resize(0);
        eigvects.resize(v0.size(), 0);
        return converged;
    }
    Eigen::ComplexEigenSolver<ChMatrixDynamic<std::complex<double>>> es(H.topLeftCorner(nconv, nconv), true);
    eigvals = es.eigenvalues();
    eigvects = Q.leftCols(nconv) * es.eigenvectors();

    return converged;
}

}  // end namespace chrono
