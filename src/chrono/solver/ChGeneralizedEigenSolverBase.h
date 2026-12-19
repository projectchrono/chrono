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

#ifndef CHGENERALIZEDEIGENSOLVERBASE_H
#define CHGENERALIZEDEIGENSOLVERBASE_H

#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChTimer.h"
#include "chrono/solver/ChModeSearch.h"
#include "chrono/utils/ChConstants.h"

#include <Eigen/Core>

#include <algorithm>
#include <complex>
#include <functional>
#include <iostream>
#include <limits>
#include <list>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace chrono {

/// @addtogroup chrono_solver
/// @{

/// Solve a generalized eigenvalue problem for one or more requests, each a number of modes and a shift.
/// Each request contributes at most its number of modes, those with eigenvalues closest to its shift. With 'uniquify',
/// each mode is returned once:
/// - an eigenpair that is the same mode as one already kept (its eigenvalue is close to the kept ones and its
///   eigenvector lies in the span of their eigenvectors) is dropped, such as a mode found again by an overlapping
///   request; repeated eigenvalues keep all their modes, such as the rigid-body modes of a free structure;
/// - with complex eigenvalues (real problems solved by an unsymmetric solver), the conjugate of a kept eigenpair is
///   dropped, the pair being represented by its eigenvalue with positive imaginary part; twice the number of modes is
///   then requested from the solver, since both members of a pair are often found. An imaginary part of less than 1e-3 of
///   the distance from the shift counts as zero: rounding errors split repeated real eigenvalues into such pairs, and
///   both members are then kept.
/// Overlapping requests may therefore return fewer modes than requested in total. With 'eigvects_clipping_length' > 0,
/// only that many leading rows of the eigenvectors are returned (and compared).
/// Each returned mode must be accurate: its eigenvalue must match the Rayleigh quotient (v^H A v) / (v^H B v) of its
/// eigenvector to 100 times the tolerance of the solver, relative to the largest magnitude among the shifts and the
/// eigenvalues found. Otherwise std::runtime_error is thrown: the solver returned an inaccurate or spurious mode, as
/// when a shift is too close to a singular point of the problem.
template <typename EigSolverType>
int SolveEigenProblem(EigSolverType& eig_solver,
                      ChSparseMatrix& A,
                      ChSparseMatrix& B,
                      ChMatrixDynamic<typename EigSolverType::ScalarType>& eigvects,
                      ChVectorDynamic<typename EigSolverType::ScalarType>& eigvals,
                      const std::list<std::pair<int, typename EigSolverType::ScalarType>>& eig_requests,
                      bool uniquify = true,
                      int eigvects_clipping_length = 0);

/// Base interface class for generalized eigenvalue solvers A*x = lambda*B*x.
/// Currently it is implied that the derived eigensolvers are iterative.
template <typename ScalarT>
class ChGeneralizedEigenSolverBase {
  public:
    using ScalarType = ScalarT;

    ChGeneralizedEigenSolverBase() {}

    virtual ~ChGeneralizedEigenSolverBase() {};

    /// Set the tolerance of the iterative solver (default: 1e-6).
    void SetTolerance(double tolerance) { m_tolerance = tolerance; }

    /// Get the tolerance of the iterative solver.
    double GetTolerance() const { return m_tolerance; }

    /// Set the maximum number of iterations of the iterative solver (default: 500).
    /// If too low, the solver might not converge.
    void SetMaxIterations(int max_iterations) { m_max_iterations = max_iterations; }

    /// Get the maximum number of iterations of the iterative solver.
    int GetMaxIterations() const { return m_max_iterations; }

    /// Enable or disable diagnostic output (default: false).
    void SetVerbose(bool verbose) { m_verbose = verbose; }

    /// Return true if diagnostic output is enabled.
    bool IsVerbose() const { return m_verbose; }

    /// Enable or disable sorting the eigenpairs by increasing magnitude of the eigenvalues (default: true).
    void SetSortRitzPairs(bool sort) { m_sort_ritz_pairs = sort; }

    /// Sort the eigenvalues and eigenvectors in the order specified by the ordering function in-place.
    static void SortRitzPairs(
        ChVectorDynamic<ScalarType>& eigvals,
        ChMatrixDynamic<ScalarType>& eigvects,
        std::function<bool(const ChVectorDynamic<ScalarType>&, int, int)> ordering_fun =
            [](const ChVectorDynamic<std::complex<double>>& eigv, int a, int b) {
                return std::abs(eigv(a)) < std::abs(eigv(b));
            }) {
        // TODO: do the permutation only if not already ordered
        auto perm = GetPermutationMatrix(
            eigvals.rows(), std::bind(ordering_fun, eigvals, std::placeholders::_1, std::placeholders::_2));

        eigvects *= perm;
        eigvals = perm.transpose() * eigvals;
    }

    static double GetMaxResidual(const ChSparseMatrix& A,
                                 const ChSparseMatrix& B,
                                 const ChMatrixDynamic<ScalarType>& eigvects,
                                 const ChVectorDynamic<ScalarType>& eigvals) {
        double max_residual = -1;

        ChVectorDynamic<ScalarType> residuals_col;
        for (int i = 0; i < eigvects.cols(); i++) {
            residuals_col = A * eigvects.col(i) - eigvals(i) * B * eigvects.col(i);
            double cur_residual = residuals_col.template lpNorm<Eigen::Infinity>();
            max_residual = std::max(cur_residual, max_residual);
        }

        return max_residual;
    }

    static double GetMaxResidual(const ChSparseMatrix& K,
                                 const ChSparseMatrix& M,
                                 const ChSparseMatrix& Cq,
                                 const ChMatrixDynamic<ScalarType>& eigvects,
                                 const ChVectorDynamic<ScalarType>& eigvals) {
        int n = K.rows();
        int m = Cq.rows();
        double max_residual = 0;
        for (auto nv = 0; nv < eigvals.size(); nv++) {
            double cur_residual_state =
                (K * eigvects.col(nv).topRows(n) + Cq.transpose() * eigvects.col(nv).bottomRows(m) +
                 eigvals(nv) * M * eigvects.col(nv).topRows(n))
                    .template lpNorm<Eigen::Infinity>();
            double cur_residual_lambda = (Cq * eigvects.col(nv).topRows(n)).template lpNorm<Eigen::Infinity>();
            double cur_residual = std::max(cur_residual_state, cur_residual_lambda);
            if (cur_residual > max_residual) {
                max_residual = cur_residual;
            }
        }

        return max_residual;
    }

    static double GetMaxResidual(const ChSparseMatrix& K,
                                 const ChSparseMatrix& R,
                                 const ChSparseMatrix& M,
                                 const ChSparseMatrix& Cq,
                                 const ChMatrixDynamic<ScalarType>& eigvects,
                                 const ChVectorDynamic<ScalarType>& eigvals) {
        int n = K.rows();
        int m = Cq.rows();
        double max_residual = 0;
        for (auto nv = 0; nv < eigvals.size(); nv++) {
            double cur_residual_state_p = (eigvects.col(nv).segment(n, n) - eigvals(nv) * eigvects.col(nv).topRows(n))
                                              .template lpNorm<Eigen::Infinity>();

            double cur_residual_state_v =
                (K * eigvects.col(nv).topRows(n) + R * eigvects.col(nv).segment(n, n) +
                 Cq.transpose() * eigvects.col(nv).bottomRows(m) + eigvals(nv) * M * eigvects.col(nv).segment(n, n))
                    .template lpNorm<Eigen::Infinity>();
            double cur_residual_lambda = (Cq * eigvects.col(nv).topRows(n)).template lpNorm<Eigen::Infinity>();
            double cur_residual = std::max(std::max(cur_residual_state_p, cur_residual_state_v), cur_residual_lambda);
            if (cur_residual > max_residual) {
                max_residual = cur_residual;
            }
        }

        return max_residual;
    }

    /// Get cumulative time for matrix assembly.
    double GetTimeMatrixAssembly() const { return m_timer_matrix_assembly(); }

    /// Get cumulative time for the eigensolver setup.
    double GetTimeEigenSetup() const { return m_timer_eigen_setup(); }

    /// Get cumulative time for the eigensolver solution.
    double GetTimeEigenSolver() const { return m_timer_eigen_solver(); }

    /// Get cumulative time for post-solver solution postprocessing.
    double GetTimeSolutionPostProcessing() const { return m_timer_solution_postprocessing(); }

    /// Build the quadratic eigenvalue problem matrix for the undamped case.
    /// The optional scaling of the Cq matrix improves the conditioning of the eigenvalue problem.
    /// If enabled, the user must take care of rescaling back the eigenvectors;
    /// e.g. eigvects.bottomRows(Cq.rows()) *= scaling
    /// The scaling value is returned by the function.
    static double BuildUndampedSystem(const ChSparseMatrix& M,
                                      const ChSparseMatrix& K,
                                      const ChSparseMatrix& Cq,
                                      ChSparseMatrix& A,
                                      ChSparseMatrix& B,
                                      bool scaleCq) {
        int n_vars = M.rows();
        int n_constr = Cq.rows();

        // Scale constraints matrix
        double scaling = 1.0;
        if (scaleCq) {
            scaling = K.diagonal().mean();
        }

        // Preallocate the A matrix (a call to setZero() after reserve() would discard the space reserved in each row)
        A.resize(n_vars + n_constr, n_vars + n_constr);
        Eigen::VectorXi A_resSize;
        A_resSize.resize(A.rows());
        A_resSize.setZero();

        CountNonZerosForEachRow(K, A_resSize, 0);
        CountNonZerosForEachRowTransposed(Cq, A_resSize, 0);
        CountNonZerosForEachRow(Cq, A_resSize, n_vars);
        A.reserve(A_resSize);

        // A  =  [ -K   -Cq' ]
        //       [ -Cq    0  ]
        PlaceMatrix(A, K, 0, 0, -1.0);
        PlaceMatrix(A, Cq.transpose(), 0, n_vars, -scaling);
        PlaceMatrix(A, Cq, n_vars, 0, -scaling);
        A.makeCompressed();

        // Preallocate the B matrix
        B.resize(n_vars + n_constr, n_vars + n_constr);
        Eigen::VectorXi B_resSize;
        B_resSize.resize(B.rows());
        B_resSize.setZero();
        CountNonZerosForEachRow(M, B_resSize, 0);
        B.reserve(B_resSize);

        // B  =  [  M     0  ]
        //       [  0     0  ]
        PlaceMatrix(B, M, 0, 0);
        B.makeCompressed();

        return scaling;
    }

    /// Build the quadratic eigenvalue problem matrix for the damped case.
    /// The optional scaling of the Cq matrix improves the conditioning of the eigenvalue problem.
    /// If enabled, the user must take care of rescaling back the eigenvectors;
    /// e.g. eigvects.bottomRows(Cq.rows()) *= scaling
    /// The scaling value is returned by the function.
    static double BuildDampedSystem(const ChSparseMatrix& M,
                                    const ChSparseMatrix& R,
                                    const ChSparseMatrix& K,
                                    const ChSparseMatrix& Cq,
                                    ChSparseMatrix& A,
                                    ChSparseMatrix& B,
                                    bool scaleCq) {
        // Generate the A and B in state space
        int n_vars = M.rows();
        int n_constr = Cq.rows();

        // Scale constraints matrix
        double scaling = 1.0;
        if (scaleCq) {
            // std::cout << "Scaling Cq" << std::endl;
            scaling = K.diagonal().mean();
        }

        A.resize(2 * n_vars + n_constr, 2 * n_vars + n_constr);
        B.resize(2 * n_vars + n_constr, 2 * n_vars + n_constr);
        ChSparseMatrix identity_n_vars(n_vars, n_vars);
        identity_n_vars.setIdentity();

        // Preallocate the A matrix (a call to setZero() after reserve() would discard the space reserved in each row)
        Eigen::VectorXi A_nnz_rows;
        A_nnz_rows.resize(A.rows());
        A_nnz_rows.setZero();

        A_nnz_rows.segment(0, n_vars) = ChVectorDynamic<int>::Ones(n_vars);

        CountNonZerosForEachRow(K, A_nnz_rows, n_vars);
        CountNonZerosForEachRow(R, A_nnz_rows, n_vars);
        CountNonZerosForEachRow(Cq, A_nnz_rows, 2 * n_vars);
        CountNonZerosForEachRowTransposed(Cq, A_nnz_rows, n_vars);

        A.reserve(A_nnz_rows);

        // A  =  [  0     I     0 ]
        //       [ -K    -R  -Cq' ]
        //       [ -Cq    0     0 ]
        PlaceMatrix(A, -K, n_vars, 0);
        PlaceMatrix(A, -scaling * Cq, 2 * n_vars, 0);
        PlaceMatrix(A, identity_n_vars, 0, n_vars);
        PlaceMatrix(A, -R, n_vars, n_vars);
        PlaceMatrix(A, -scaling * Cq.transpose(), n_vars, 2 * n_vars);
        A.makeCompressed();

        // Preallocate the B matrix
        Eigen::VectorXi B_nnz_rows;
        B_nnz_rows.resize(B.rows());
        B_nnz_rows.setZero();
        B_nnz_rows.segment(0, n_vars) = ChVectorDynamic<int>::Ones(n_vars);
        CountNonZerosForEachRow(M, B_nnz_rows, n_vars);

        B.reserve(B_nnz_rows);

        // B  =  [  I     0     0 ]
        //       [  0     M     0 ]
        //       [  0     0     0 ]
        PlaceMatrix(B, identity_n_vars, 0, 0);
        PlaceMatrix(B, M, n_vars, n_vars);
        B.makeCompressed();

        return scaling;
    }

  protected:
    /// Find the modes of a system with the given search, and return them as eigenpairs.
    /// Each request is a number of modes and an angular frequency. The eigenpairs are sorted if this solver is set to. Returns
    /// the number of modes.
    int SolveModes(ChModeSearch<ScalarType>& search,
                   const std::list<std::pair<int, double>>& requests,
                   bool positions_only,
                   ChMatrixDynamic<ScalarType>& eigvects,
                   ChVectorDynamic<ScalarType>& eigvals) const {
        // Stops the timers when the function exits, also when an exception is thrown
        struct TimerGuard {
            ChTimer& setup;
            ChTimer& solver;
            ChTimer& postprocessing;
            ~TimerGuard() {
                setup.stop();
                solver.stop();
                postprocessing.stop();
            }
        } guard{m_timer_eigen_setup, m_timer_eigen_solver, m_timer_solution_postprocessing};

        m_timer_eigen_setup.start();
        search.Setup();
        m_timer_eigen_setup.stop();

        m_timer_eigen_solver.start();
        const std::vector<ChScaledMode<ScalarType>> modes = search.FindModes(requests, !positions_only, m_verbose);
        m_timer_eigen_solver.stop();

        m_timer_solution_postprocessing.start();
        const int num_modes = static_cast<int>(modes.size());
        eigvals.resize(num_modes);
        eigvects.resize(search.GetEigenvectorSize(positions_only), num_modes);
        for (int i = 0; i < num_modes; i++) {
            eigvals(i) = modes[i].lambda;
            eigvects.col(i) = search.GetEigenvector(modes[i], positions_only);
        }
        if (m_sort_ritz_pairs)
            SortRitzPairs(eigvals, eigvects, [](const ChVectorDynamic<ScalarType>& eigv, int a, int b) { return std::abs(eigv(a)) < std::abs(eigv(b)); });

        if (m_verbose) {
            const ChRigidBodyModes& rigid_body = search.GetRigidBodyModes();
            std::cout << num_modes << " modes found. The system has " << rigid_body.GetNumModes() << " rigid-body modes; its first elastic frequency is about "
                      << rigid_body.GetFirstElasticFrequency() / CH_2PI << "." << std::endl;
            for (int i = 0; i < num_modes; i++)
                std::cout << "   Eig " << i << "= " << eigvals(i) << std::endl;
        }
        return num_modes;
    }

    /// Find the modes of an undamped system with a solver of the generalized eigenvalue problem.
    /// The solver finds eigenpairs around the eigenvalue of each base frequency, for the positions and the Lagrange multipliers
    /// together (see SolveEigenProblem). The base frequencies of a system with rigid-body modes must be well above zero.
    template <typename EigSolverType>
    static int SolveUndampedGeneralized(const EigSolverType& eig_solver,
                                        const ChSparseMatrix& M,
                                        const ChSparseMatrix& K,
                                        const ChSparseMatrix& Cq,
                                        ChMatrixDynamic<ScalarType>& eigvects,
                                        ChVectorDynamic<ScalarType>& eigvals,
                                        const std::list<std::pair<int, double>>& requests,
                                        bool scaleCq,
                                        bool positions_only) {
        ChSparseMatrix A;
        ChSparseMatrix B;
        const double scaling = BuildUndampedSystem(M, K, Cq, A, B, scaleCq);
        std::list<std::pair<int, ScalarType>> eig_requests;
        for (const auto& request : requests)
            eig_requests.push_back({request.first, ScalarType(-request.second * request.second)});
        const int num_modes = SolveEigenProblem(eig_solver, A, B, eigvects, eigvals, eig_requests, true, positions_only ? static_cast<int>(M.rows()) : 0);
        if (!positions_only)
            eigvects.bottomRows(Cq.rows()) *= scaling;
        return num_modes;
    }

    /// Add the number of nonzeros in each row of Q to nonZerosPerRow, starting at index offset.
    static void CountNonZerosForEachRow(const ChSparseMatrix& Q, Eigen::VectorXi& nonZerosPerRow, int offset) {
        for (auto row_i = 0; row_i < Q.outerSize(); row_i++) {
            nonZerosPerRow[row_i + offset] += Q.isCompressed() ? Q.outerIndexPtr()[row_i + 1] - Q.outerIndexPtr()[row_i] : Q.innerNonZeroPtr()[row_i];
        }
    }

    /// Add the number of nonzeros in each row of the transpose of Q_transp to nonZerosPerRow, starting at index offset.
    static void CountNonZerosForEachRowTransposed(const ChSparseMatrix& Q_transp, Eigen::VectorXi& nonZerosPerRow, int offset) {
        for (auto k = 0; k < Q_transp.outerSize(); ++k)
            for (ChSparseMatrix::InnerIterator it(Q_transp, k); it; ++it)
                nonZerosPerRow[it.col() + offset]++;
    }

    /// Write H, multiplied by scale, into HCQ with its top-left corner at (row_start, col_start).
    static void PlaceMatrix(ChSparseMatrix& HCQ, const ChSparseMatrix& H, int row_start, int col_start, double scale = 1.0) {
        for (int k = 0; k < H.outerSize(); ++k)
            for (ChSparseMatrix::InnerIterator it(H, k); it; ++it) {
                HCQ.coeffRef(it.row() + row_start, it.col() + col_start) = scale * it.value();
            }
    }

    /// Returns the permutation matrix to sort the given elements based on the ordering function.
    static Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic> GetPermutationMatrix(
        int num_elements,
        std::function<bool(int, int)> ordering_fun) {
        std::vector<int> order(num_elements);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), ordering_fun);
        Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic> perm;
        perm.indices() = Eigen::Map<Eigen::ArrayXi>(order.data(), order.size());
        return perm;
    }

    double m_tolerance = 1e-6;              ///< tolerance of the iterative solver
    int m_max_iterations = 500;             ///< maximum number of iterations of the iterative solver
    bool m_verbose = false;                 ///< if true, print diagnostic output
    mutable bool m_sort_ritz_pairs = true;  ///< if true, sort the eigenpairs by increasing magnitude of the eigenvalues

    mutable ChTimer m_timer_matrix_assembly;          ///< timer for matrix assembly
    mutable ChTimer m_timer_eigen_setup;              ///< timer for eigensolver setup
    mutable ChTimer m_timer_eigen_solver;             ///< timer for eigensolver solution
    mutable ChTimer m_timer_solution_postprocessing;  ///< timer for conversion of eigensolver solution

    const int m_min_subspace_size = 30;

    template <typename EigSolverType>
    friend int SolveEigenProblem(EigSolverType& eig_solver,
                                 ChSparseMatrix& A,
                                 ChSparseMatrix& B,
                                 ChMatrixDynamic<typename EigSolverType::ScalarType>& eigvects,
                                 ChVectorDynamic<typename EigSolverType::ScalarType>& eigvals,
                                 const std::list<std::pair<int, typename EigSolverType::ScalarType>>& eig_requests,
                                 bool uniquify,
                                 int eigvects_clipping_length);
};

template <typename EigSolverType>
int SolveEigenProblem(EigSolverType& eig_solver,
                      ChSparseMatrix& A,
                      ChSparseMatrix& B,
                      ChMatrixDynamic<typename EigSolverType::ScalarType>& eigvects,
                      ChVectorDynamic<typename EigSolverType::ScalarType>& eigvals,
                      const std::list<std::pair<int, typename EigSolverType::ScalarType>>& eig_requests,
                      bool uniquify,
                      int eigvects_clipping_length) {
    using ScalarType = typename EigSolverType::ScalarType;

    bool eigvects_clipping = eigvects_clipping_length > 0;

    int num_modes_total = 0;
    for (const auto& eig_req : eig_requests) {
        num_modes_total += eig_req.first;
    }

    eigvals.resize(num_modes_total);
    int found_eigs = 0;

    if (eig_requests.size() == 0)
        return 0;

    // The solver does not sort the eigenpairs of the requests: they are merged first, and sorted at the end if the solver
    // is set to. The guard restores that setting and stops the timers when the function exits, also when the eigenvalue
    // solver throws.
    struct SolverStateGuard {
        bool& sort_ritz_pairs;
        const bool sort_ritz_pairs_saved;
        ChTimer& timer_eigen_solver;
        ChTimer& timer_solution_postprocessing;
        ~SolverStateGuard() {
            sort_ritz_pairs = sort_ritz_pairs_saved;
            timer_eigen_solver.stop();
            timer_solution_postprocessing.stop();
        }
    } guard{eig_solver.m_sort_ritz_pairs, eig_solver.m_sort_ritz_pairs, eig_solver.m_timer_eigen_solver, eig_solver.m_timer_solution_postprocessing};
    eig_solver.m_sort_ritz_pairs = false;

    // Check that a returned mode (lambda, v), v with all rows, is accurate: lambda must match the Rayleigh quotient of v.
    // The mismatch is measured on the scale of the shifts and eigenvalues found, which also covers the near-zero
    // eigenvalues of rigid-body modes. For an exact eigenpair the two are equal; for a converged one the mismatch is of
    // the order of the solver tolerance at most (of its square for symmetric problems), whereas a spurious mode, a mixture
    // of modes, has a Rayleigh quotient between their eigenvalues.
    const double mismatch_tol = 100 * eig_solver.m_tolerance;
    auto check_mode = [&A, &B, mismatch_tol](const ScalarType& lambda, const ChVectorDynamic<ScalarType>& v, const ScalarType& shift, double eigval_scale) {
        ChVectorDynamic<ScalarType> Av = A * v;
        ChVectorDynamic<ScalarType> Bv = B * v;
        ScalarType vBv = v.dot(Bv);  // conjugates v for complex scalars
        double mismatch = std::numeric_limits<double>::infinity();
        if (vBv != ScalarType(0))
            mismatch = std::abs(v.dot(Av) / vBv - lambda) / (std::abs(lambda) + eigval_scale);
        if (mismatch > mismatch_tol) {
            std::ostringstream msg;
            msg << "SolveEigenProblem: inaccurate mode with eigenvalue " << lambda << ", found around the shift " << shift
                << ": its eigenvalue and the Rayleigh quotient of its eigenvector differ by " << mismatch << " of the eigenvalue scale, more than " << mismatch_tol
                << ". The shift may be too close to a singular point of the problem (in a modal analysis of a free "
                   "structure, use a base frequency of at least about a hundredth of the first elastic frequency)"
                << (Eigen::NumTraits<ScalarType>::IsComplex ? "." : ", or the matrices may not be symmetric, as this eigenvalue solver requires.");
            throw std::runtime_error(msg.str());
        }
    };

    if (eig_requests.size() == 1 && !uniquify) {
        // if only one request we can skip allocating on eigvects|eitvals_singlespan but we can directly allocate on
        // eigvects|eitvals; not sure about the real performance improvement

        eigvects.resize(A.rows(), num_modes_total);

        eig_solver.m_timer_eigen_solver.start();

        int converged_eigs = eig_solver.Solve(A, B, eigvects, eigvals, num_modes_total, eig_requests.begin()->second);

        found_eigs = std::min(num_modes_total, converged_eigs);

        eig_solver.m_timer_eigen_solver.stop();

        eig_solver.m_timer_solution_postprocessing.start();

        double check_scale = std::abs(eig_requests.begin()->second);
        for (int i = 0; i < found_eigs; i++)
            check_scale = std::max(check_scale, std::abs(eigvals(i)));
        for (int i = 0; i < found_eigs; i++)
            check_mode(eigvals(i), eigvects.col(i), eig_requests.begin()->second, check_scale);

        // these cases must not be handled by ternary if (the NoChange will be wrongly cast to a normal number = 0)
        if (eigvects_clipping) {
            if (found_eigs == num_modes_total)
                eigvects.conservativeResize(eigvects_clipping_length, Eigen::NoChange_t::NoChange);
            else
                eigvects.conservativeResize(eigvects_clipping_length, found_eigs);
        } else if (found_eigs != num_modes_total)
            eigvects.conservativeResize(Eigen::NoChange_t::NoChange, found_eigs);

    } else {
        // static, so the lambdas below use it without capturing it (MSVC rejects a captured constexpr in if constexpr)
        static constexpr bool is_complex = Eigen::NumTraits<ScalarType>::IsComplex;
        const int num_rows = eigvects_clipping ? eigvects_clipping_length : static_cast<int>(A.rows());

        // Solve all requests first: the comparison of eigenvalues below uses the magnitude of all those found, and the
        // check of the returned modes the magnitude of those to be returned, the closest to the shift of each request.
        struct Request {
            int num_modes;
            ScalarType shift;
            int num_converged;
            ChMatrixDynamic<ScalarType> eigvects;
            ChVectorDynamic<ScalarType> eigvals;
            std::vector<int> order;  // indices of the eigenpairs, closest to the shift first
        };
        std::vector<Request> requests;
        double eigval_scale = 0;
        double check_scale = 0;
        for (const auto& eig_req : eig_requests) {
            Request req;
            req.num_modes = eig_req.first;
            req.shift = eig_req.second;
            int num_solve = (uniquify && is_complex) ? 2 * req.num_modes : req.num_modes;
            eig_solver.m_timer_eigen_solver.start();
            int converged_eigs = eig_solver.Solve(A, B, req.eigvects, req.eigvals, num_solve, req.shift);
            eig_solver.m_timer_eigen_solver.stop();
            req.num_converged = std::min(num_solve, converged_eigs);
            eigval_scale = std::max(eigval_scale, std::abs(req.shift));
            for (int i = 0; i < req.num_converged; i++)
                eigval_scale = std::max(eigval_scale, std::abs(req.eigvals(i)));
            req.order.resize(req.num_converged);
            std::iota(req.order.begin(), req.order.end(), 0);
            std::sort(req.order.begin(), req.order.end(), [&req](int a, int b) { return std::abs(req.eigvals(a) - req.shift) < std::abs(req.eigvals(b) - req.shift); });
            check_scale = std::max(check_scale, std::abs(req.shift));
            for (int k = 0; k < std::min(req.num_modes, req.num_converged); k++)
                check_scale = std::max(check_scale, std::abs(req.eigvals(req.order[k])));
            requests.push_back(std::move(req));
        }

        eig_solver.m_timer_solution_postprocessing.start();

        eigvects.resize(num_rows, num_modes_total);

        // Two eigenpairs may be the same mode if their eigenvalues have nearly the same magnitude, or are nearly equal on
        // the scale of all eigenvalues found (which groups the near-zero eigenvalues of rigid-body modes, mere roundoff);
        // the tolerance is loose, since eigenvalues far from the shift are less accurate. They are the same mode if, in
        // addition, the eigenvector of one lies in the span of the eigenvectors of the others.
        const double eigval_tol = 1e-3;
        const double eigvect_tol = 1e-3;

        // Indices of the kept eigenpairs whose eigenvalues are close to lambda.
        auto close_eigvals = [&](const ScalarType& lambda) {
            std::vector<int> indices;
            for (int j = 0; j < found_eigs; j++) {
                double mag = std::abs(lambda);
                double mag_j = std::abs(eigvals(j));
                if (std::abs(mag - mag_j) <= eigval_tol * std::max(mag, mag_j) || std::abs(lambda - eigvals(j)) <= eigval_tol * eigval_scale)
                    indices.push_back(j);
            }
            return indices;
        };

        // True if v lies in the span of the kept eigenvectors with the given indices.
        auto in_span = [&](const ChVectorDynamic<ScalarType>& v, const std::vector<int>& indices) {
            if (indices.empty())
                return false;
            ChMatrixDynamic<ScalarType> Q(num_rows, static_cast<int>(indices.size()));
            for (size_t k = 0; k < indices.size(); k++)
                Q.col(k) = eigvects.col(indices[k]);
            ChVectorDynamic<ScalarType> coeffs = Q.colPivHouseholderQr().solve(v);
            return (Q * coeffs - v).norm() <= eigvect_tol * v.norm();
        };

        // True if lambda is complex, so that its eigenpair and the conjugate one are the same mode. A small imaginary part is an
        // error: rounding errors split a repeated real eigenvalue, such as zero for the rigid-body modes of a free structure,
        // into conjugate pairs, and the two eigenvectors of such a pair are different modes.
        auto has_conjugate = [&](const ScalarType& lambda, const ScalarType& shift) { return std::abs(std::imag(lambda)) > eigval_tol * std::abs(lambda - shift); };

        // If (lambda, v) has positive imaginary part and its conjugate is among the kept eigenpairs with the given indices
        // (those with eigenvalues close to lambda or to its conjugate), keep (lambda, v) in its place, so that a complex
        // pair is always represented by its member with positive imaginary part.
        auto keep_positive_member = [&](const ScalarType& lambda, const ChVectorDynamic<ScalarType>& v, const std::vector<int>& indices) {
            if constexpr (is_complex) {
                if (std::imag(lambda) <= 0)
                    return;
                ChVectorDynamic<ScalarType> v_conj = v.conjugate();
                for (int j : indices) {
                    if (std::imag(eigvals(j)) < 0 && in_span(v_conj, {j})) {
                        eigvals(j) = lambda;
                        eigvects.col(j) = v;
                        return;
                    }
                }
            }
        };

        for (auto& req : requests) {
            // the eigenpairs of this request, closest to its shift first
            int num_added = 0;
            for (int i : req.order) {
                if (num_added == req.num_modes)
                    break;
                ScalarType lambda = req.eigvals(i);
                ChVectorDynamic<ScalarType> v = req.eigvects.col(i).topRows(num_rows);
                if (uniquify) {
                    const bool complex_pair = has_conjugate(lambda, req.shift);
                    // the same mode as a kept eigenpair (found again by an overlapping request, or returned twice for a
                    // defective eigenvalue, such as zero for a rigid-body mode in the damped problem)
                    auto indices = close_eigvals(lambda);
                    if (in_span(v, indices)) {
                        if (complex_pair)
                            keep_positive_member(lambda, v, indices);
                        continue;
                    }
                    // the conjugate of a kept eigenpair
                    if constexpr (is_complex) {
                        if (complex_pair) {
                            auto indices_conj = close_eigvals(std::conj(lambda));
                            if (in_span(v.conjugate(), indices_conj)) {
                                keep_positive_member(lambda, v, indices_conj);
                                continue;
                            }
                        }
                    }
                }
                check_mode(lambda, req.eigvects.col(i), req.shift, check_scale);
                eigvals(found_eigs) = lambda;
                eigvects.col(found_eigs) = v;
                found_eigs++;
                num_added++;
            }
        }

        if (found_eigs != num_modes_total)
            eigvects.conservativeResize(Eigen::NoChange_t::NoChange, found_eigs);
    }

    if (found_eigs != num_modes_total)
        eigvals.conservativeResize(found_eigs);

    if (guard.sort_ritz_pairs_saved)
        eig_solver.SortRitzPairs(eigvals, eigvects);

    return found_eigs;
}

/// @} chrono_solver

}  // end namespace chrono

#endif
