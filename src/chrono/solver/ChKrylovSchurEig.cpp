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
// Based on the Matlab code at https://github.com/dingxiong/KrylovSchur
// =============================================================================
// Authors: Alessandro Tasora
// =============================================================================

#include <algorithm>
#include <cmath>
#include <numeric>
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
    m_linear_solver->Setup();  // factorize
}

void ChKrylovSchurEig::ShiftInvertOperator::Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) {
    m_linear_solver->Solve(m_B * x);
    y = m_linear_solver->x();
}

// -----------------------------------------------------------------------------
// Implementation of the Krylov-Schur method, adapted from the Matlab code at https://github.com/dingxiong/KrylovSchur.
// The comments give the Matlab statements that the code implements.

namespace {

// Reorder the Schur decomposition U*T*U' so that the selected eigenvalues come first on the diagonal of T.
// Eigen has no equivalent of the Matlab function ordschur.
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

// Test the convergence of the i-th eigenvalue in the Krylov-Schur iteration.
// H is the Hessenberg matrix after truncation, and the test is |b_i| < max(||H||_F * epsilon, tol * |lambda_i|).
// For i < k, the test first decides whether the eigenvalue is real or part of a complex pair; for i = k, it is taken
// as real. Returns 1 if a real eigenvalue converged, 2 if a complex pair converged, and -1 otherwise.
int TestConvergence(const ChMatrixDynamic<std::complex<double>>& H, int k, int i, double tol) {
    int flag = -1;
    double delta;

    double epsilon = 2e-16;
    if (i < k) {
        // (H(i, i) - H(i+1, i+1))^2 + 4 * H(i+1, i) * H(i, i+1)
        delta = std::pow(H(i - 1, i - 1).real() - H(i, i).real(), 2) + 4 * H(i - 1, i - 1).imag() * H(i, i).imag();
    } else {
        delta = 1;
    }

    if (delta > 0) {  // real case
        if (std::abs(H(k, i - 1)) < std::max(H.norm() * epsilon, std::abs(H(i - 1, i - 1)) * tol)) {
            flag = 1;
        } else {
            flag = -1;
        }
    } else {  // complex case
        std::complex<double> lambda(H(i - 1, i - 1).real() + H(i, i).real(), std::sqrt(-delta));
        lambda *= 0.5;
        if (std::abs(H(k, i - 1)) < std::max(H.norm() * epsilon, std::abs(lambda) * tol)) {
            flag = 2;
        } else {
            flag = -1;
        }
    }
    return flag;
}

// Truncate the Krylov decomposition to its first k basis vectors and the residual vector.
void TruncateKrylov(ChMatrixDynamic<std::complex<double>>& Q, ChMatrixDynamic<std::complex<double>>& H, const int k, const int m) {
    auto Qo = Q;
    auto Ho = H;

    // Q = [Q(:, 1:k), Q(:, m+1)];
    Q.setZero(Qo.rows(), k + 1);
    Q << Qo.leftCols(k), Qo.col(m);

    // H = [H(1:k, 1:k); H(m+1, 1:k)];
    H.setZero(k + 1, k);
    H << Ho(Eigen::seq(0, k - 1), Eigen::seq(0, k - 1)), Ho(m, Eigen::seq(0, k - 1));
}

// Compute the Schur decomposition of A and move its k eigenvalues of largest magnitude to the upper left block.
// isC tells whether the k-th and (k+1)-th of these eigenvalues form a complex-conjugate pair.
void SortSchur(ChMatrixDynamic<std::complex<double>>& US, ChMatrixDynamic<std::complex<double>>& TS, bool& isC, const ChMatrixDynamic<std::complex<double>>& A, const int k) {
    // [U, T] = schur(A, 'real');
    // es = ordeig(T);
    // [esp, ix] = sort(abs(es), 'descend');
    Eigen::ComplexSchur<ChMatrixDynamic<std::complex<double>>> mschur(A, true);
    const ChMatrixDynamic<std::complex<double>>& U = mschur.matrixU();
    const ChMatrixDynamic<std::complex<double>>& T = mschur.matrixT();
    // TODO: maybe call computeFromHessenberg?

    ChVectorDynamic<std::complex<double>> es = T.diagonal();

    std::vector<int> ix(es.size());
    std::iota(ix.begin(), ix.end(), 0);
    std::sort(ix.begin(), ix.end(), [&](int a, int b) { return std::abs(es[a]) > std::abs(es[b]); });

    // Decide whether the k-th and (k+1)-th eigenvalues form a complex-conjugate pair. Use ix[k + 1] rather than
    // ix[k] + 1, which may be out of bounds. The complex Schur form has every eigenvalue on its diagonal (no 2x2
    // blocks as in the real Schur form of the Matlab code), so a pair is not expected here.
    int k1 = ix[k];
    int k2 = ix[k + 1];
    double delta = std::pow(T(k1, k1).real() - T(k2, k2).real(), 2) + 4 * T(k1, k1).imag() * T(k2, k2).imag();
    isC = (k2 - k1 == 1) && (delta < 0);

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
void ExpandKrylov(ChMatrixDynamic<std::complex<double>>& Q,  // orthonormal basis, n x (k+1) or n x (k+2)
                  ChMatrixDynamic<std::complex<double>>& H,  // Hessenberg matrix, (k+1) x k or (k+2) x (k+1)
                  ChKrylovSchurEig::Operator& op,            // operator A
                  int sk,                                    // start index
                  int ek                                     // end index
) {
    // TODO: could we avoid resizing?
    Q.conservativeResize(Eigen::NoChange, ek + 1);
    H.conservativeResizeLike(Eigen::MatrixXd::Zero(ek + 1, ek));

    for (int k = sk; k < ek; ++k) {
        ChVectorDynamic<std::complex<double>> v(Q.rows());
        op.Apply(Q.col(k), v);                                                       // v = Ax(Q(:, k));
        ChVectorDynamic<std::complex<double>> w = Q.leftCols(k + 1).adjoint() * v;   // w = Q(:, 1:k)' * v;
        v = v - Q.leftCols(k + 1) * w;                                               // v = v - Q(:, 1:k) * w;
        ChVectorDynamic<std::complex<double>> w2 = Q.leftCols(k + 1).adjoint() * v;  // w2 = Q(:, 1:k)' * v;
        v = v - Q.leftCols(k + 1) * w2;                                              // v = v - Q(:, 1:k) * w2;
        w = w + w2;
        double nv = v.norm();

        Q.col(k + 1) = v / nv;  // Q(:, k+1) = v / nv;

        H(Eigen::seq(0, k), k) = w;  // H(1:k+1, k) = [w; nv];
        H(k + 1, k) = nv;
    }
}

// Krylov-Schur iterations: find the invariant subspace of A for its k eigenvalues of largest magnitude.
// On return, A * Q(:, 1:k+isC) = Q(:, 1:k+isC) * H(1:k+isC, 1:k+isC). Returns true if the k eigenvalues converged.
bool RunKrylovSchur(ChMatrixDynamic<std::complex<double>>& Q,         // orthonormal basis, n x (k+1) or n x (k+2)
                    ChMatrixDynamic<std::complex<double>>& H,         // Hessenberg matrix, (k+1) x k or (k+2) x (k+1)
                    bool& isC,                                        // true if eigenvalues k and k+1 form a pair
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
    int p = 1;    // position of the convergence test
    isC = false;  // complex flag

    // initialize stage
    ExpandKrylov(Q, H, op, 0, k);

    // Matrix slicing in Eigen and its Matlab equivalent:
    //   P.block(i, j, rows, cols)              P(i+1:i+rows, j+1:j+cols)
    //   P.block(p-1, q-1, m-(p-1), n-(q-1))    P(p:m, q:n)
    //   P(seq(p-1, m-1), seq(q-1, n-1))        P(p:m, q:n)

    // iteration stage
    int i = 0;
    while ((i < max_iterations) && (p <= k)) {
        i = i + 1;

        // expand stage
        ExpandKrylov(Q, H, op, k + isC, m);
        ChMatrixDynamic<std::complex<double>> U;
        ChMatrixDynamic<std::complex<double>> T;
        SortSchur(U, T, isC, H(Eigen::seq(p - 1, m - 1), Eigen::seq(p - 1, m - 1)), k - p + 1);                             // H(p:m, p:m)
        H(Eigen::seq(p - 1, m - 1), Eigen::seq(p - 1, m - 1)) = T;                                                          // H(p:m, p:m) = T;
        H(Eigen::seq(0, p - 1 - 1), Eigen::seq(p - 1, m - 1)) = H(Eigen::seq(0, p - 1 - 1), Eigen::seq(p - 1, m - 1)) * U;  // H(1:p-1, p:m) = H(1:p-1, p:m) * U;
        Q.middleCols(p - 1, m - p + 1) = Q.middleCols(p - 1, m - p + 1) * U;  // Q(:, p:m) = Q(:, p:m) * U;
        H.row(m)(Eigen::seq(p - 1, m - 1)) = H(m, m - 1) * U.bottomRows(1);   // H(m+1, p:m) = H(m+1, m) * U(end, :);

        // truncate stage
        TruncateKrylov(Q, H, k + isC, m);

        // test convergence
        bool check = true;
        while (check) {
            int result = TestConvergence(H, k + isC, p, tol);
            if (result == 1 || result == 2) {
                p = p + result;
                if (p > k) {
                    check = false;
                }
            } else {
                check = false;
            }
        }
    }

    num_iterations = i;
    bool converged = (p > k);
    num_converged = converged ? k + isC : p - 1;
    return converged;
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
    ChMatrixDynamic<std::complex<double>> Q;  // orthonormal basis of the Krylov subspace
    ChMatrixDynamic<std::complex<double>> H;  // Hessenberg matrix
    bool isC;
    bool converged = RunKrylovSchur(Q, H, isC, m_num_converged, m_num_iterations, op, v0, (int)v0.size(), num_eigs, subspace_size, m_max_iterations, m_tolerance);

    // eigenpairs of A from those of the leading block of H
    int n_eigs = num_eigs + isC;
    Eigen::ComplexEigenSolver<ChMatrixDynamic<std::complex<double>>> es(H.topLeftCorner(n_eigs, n_eigs), true);
    eigvals = es.eigenvalues();
    eigvects = Q.leftCols(n_eigs) * es.eigenvectors();

    return converged;
}

}  // end namespace chrono
