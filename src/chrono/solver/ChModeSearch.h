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
// Authors: Radu Serban
// =============================================================================

#ifndef CH_MODE_SEARCH_H
#define CH_MODE_SEARCH_H

#include <algorithm>
#include <cmath>
#include <iostream>
#include <list>
#include <random>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "chrono/core/ChMatrix.h"
#include "chrono/solver/ChModalProblem.h"
#include "chrono/solver/ChRigidBodyModes.h"
#include "chrono/utils/ChConstants.h"

namespace chrono {

/// @addtogroup chrono_solver
/// @{

/// Mode of a linear system with constraints, in the scaled coordinates of a ChModalProblem.
template <typename ScalarT>
struct ChScaledMode {
    ScalarT lambda;               ///< eigenvalue
    double distance;              ///< distance of the eigenvalue from that of a mode with the base frequency
    int rigid_body_mode;          ///< index of a rigid-body mode, or -1 for another mode
    ChVectorDynamic<ScalarT> u;   ///< positions
    ChVectorDynamic<ScalarT> mu;  ///< Lagrange multipliers (empty if not requested)
};

/// Search for the modes of a linear system with constraints.
/// This is the base class of the searches with which the eigenvalue solvers answer the requests of a modal analysis. Each
/// request is a number of modes and an angular frequency w, the base frequency: wanted are the modes with the eigenvalues
/// closest to that of a mode with the frequency w. This class finds the rigid-body modes, once for all requests, and combines
/// the modes found for several requests. A derived class finds the modes for one request.
template <typename ScalarT>
class ChModeSearch {
  public:
    using Mode = ChScaledMode<ScalarT>;

    /// Create a search for the modes of the system with the given mass matrix, stiffness matrix, and constraint Jacobian.
    ChModeSearch(const ChSparseMatrix& M, const ChSparseMatrix& K, const ChSparseMatrix& Cq, bool scale_constraints, double tolerance, int max_iterations)
        : m_problem(M, K, Cq, scale_constraints), m_tolerance(tolerance), m_max_iterations(max_iterations) {}

    virtual ~ChModeSearch() {}

    /// Prepare the search for all requests. This finds the rigid-body modes.
    virtual void Setup() { m_rigid_body.Find(m_problem); }

    /// Find the modes for all requests, each of them once.
    std::vector<Mode> FindModes(std::list<std::pair<int, double>> requests, bool with_multipliers, bool verbose) {
        requests.sort([](const std::pair<int, double>& a, const std::pair<int, double>& b) { return std::abs(a.second) < std::abs(b.second); });
        std::vector<std::vector<Mode>> found;
        for (const auto& request : requests) {
            if (request.first < 1)
                continue;
            m_status = Status();
            found.push_back(FindClosestModes(request.first, std::abs(request.second)));
            if (with_multipliers) {
                for (auto& mode : found.back())
                    mode.mu = GetMultipliers(mode);
            }
            if (verbose) {
                std::cout << "Search for modes around the frequency " << std::abs(request.second) / CH_2PI << (m_status.converged ? ": successful." : ": FAILED (not converged).")
                          << std::endl;
                std::cout << " nmodes  = " << found.back().size() << " of " << request.first << std::endl;
                std::cout << " shift   = " << m_status.shift << std::endl;
                std::cout << " niter   = " << m_status.num_iterations << std::endl;
                std::cout << " missed  = " << m_status.num_missed << " (found by the check for repeated eigenvalues)" << std::endl;
            }
        }
        return MergeModes(found);
    }

    /// Get the rigid-body modes.
    const ChRigidBodyModes& GetRigidBodyModes() const { return m_rigid_body; }

    /// Get the size of the eigenvectors in the original coordinates.
    virtual int GetEigenvectorSize(bool positions_only) const { return m_problem.GetNumCoordinates() + (positions_only ? 0 : m_problem.GetNumConstraints()); }

    /// Get the eigenvector of a mode in the original coordinates: the positions u or, if positions_only is false, [u; mu].
    virtual ChVectorDynamic<ScalarT> GetEigenvector(const Mode& mode, bool positions_only) const {
        ChVectorDynamic<ScalarT> x(GetEigenvectorSize(positions_only));
        x.head(mode.u.size()) = m_problem.GetCoordinateScales().cwiseProduct(mode.u);
        if (!positions_only)
            x.tail(mode.mu.size()) = m_problem.GetConstraintScales().cwiseProduct(mode.mu);
        return x;
    }

  protected:
    /// Data of the iteration for the last request, for diagnostic output.
    struct Status {
        bool converged = true;   ///< false if the iteration did not converge
        ScalarT shift = 0;       ///< eigenvalue around which the iteration finds others
        int num_iterations = 0;  ///< number of iterations
        int num_missed = 0;      ///< number of modes with repeated eigenvalues that the first iteration missed
    };

    /// Find the num_modes modes closest to the angular frequency w, the rigid-body modes included.
    /// Fewer are returned if the system has no more, or if the iteration does not converge.
    virtual std::vector<Mode> FindClosestModes(int num_modes, double w) = 0;

    /// Compute the Lagrange multipliers of a mode that the last call to FindClosestModes() returned.
    virtual ChVectorDynamic<ScalarT> GetMultipliers(const Mode& mode) = 0;

    /// Keep the num_modes modes closest to the base frequency, by increasing distance.
    static void KeepClosest(std::vector<Mode>& modes, int num_modes) {
        std::stable_sort(modes.begin(), modes.end(), [](const Mode& a, const Mode& b) { return a.distance < b.distance; });
        if (static_cast<int>(modes.size()) > num_modes)
            modes.erase(modes.begin() + num_modes, modes.end());
    }

    /// Return true if the eigenvalues of two modes are equal, up to their errors.
    bool AreClose(const Mode& a, const Mode& b) const { return std::abs(a.lambda - b.lambda) <= 10 * m_tolerance * std::max({a.distance, b.distance, std::abs(a.lambda)}); }

    ChModalProblem m_problem;       ///< matrices of the system
    ChRigidBodyModes m_rigid_body;  ///< rigid-body modes
    double m_tolerance;             ///< convergence tolerance
    int m_max_iterations;           ///< maximum number of iterations
    Status m_status;                ///< data of the iteration for the last request

  private:
    /// Collect the modes found for all requests, each of them once.
    /// Modes with nearly equal eigenvalues are the same one or copies of a repeated mode, of which a request may have found only
    /// some, the last ones it needed. Of such a group, those of the request that found the most are kept.
    std::vector<Mode> MergeModes(const std::vector<std::vector<Mode>>& found) const {
        struct Item {
            const Mode* mode;
            int request;
            bool grouped;
        };
        std::vector<Item> items;
        std::vector<Mode> modes;
        int num_rigid = 0;
        for (size_t k = 0; k < found.size(); k++) {
            for (const auto& mode : found[k]) {
                if (mode.rigid_body_mode < 0) {
                    items.push_back({&mode, static_cast<int>(k), false});
                } else if (mode.rigid_body_mode == num_rigid) {  // a request has the first ones, by increasing index
                    modes.push_back(mode);
                    num_rigid++;
                }
            }
        }

        for (size_t i = 0; i < items.size(); i++) {
            if (items[i].grouped)
                continue;
            // the group of this mode: those with nearly the same eigenvalue, those with nearly the same eigenvalue as one of
            // them, and so on
            std::vector<size_t> members = {i};
            std::vector<int> count(found.size(), 0);
            items[i].grouped = true;
            for (size_t a = 0; a < members.size(); a++) {
                const Mode& mode_a = *items[members[a]].mode;
                count[items[members[a]].request]++;
                for (size_t b = i + 1; b < items.size(); b++) {
                    if (!items[b].grouped && AreClose(mode_a, *items[b].mode)) {
                        items[b].grouped = true;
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
};

/// Search for the modes of an undamped linear system with constraints.
/// The modes are eigenpairs of (K + lambda*M)*u + Cq'*mu = 0 with Cq*u = 0. The eigenvalue of a mode with the angular frequency w
/// is lambda = -w^2, zero for a rigid-body mode. This base class chooses the shift of a shift-and-invert method, such that the
/// base frequency of a request can have any value. A derived class finds the modes other than the rigid-body modes with such
/// a method: it factorizes the matrix K - shift*M with the constraints, and leaves the rigid-body modes out of its iteration.
template <typename ScalarT>
class ChUndampedModeSearch : public ChModeSearch<ScalarT> {
  public:
    using Mode = ChScaledMode<ScalarT>;
    using ChModeSearch<ScalarT>::ChModeSearch;

    virtual void Setup() override {
        ChModeSearch<ScalarT>::Setup();
        m_rigid_body_modes = m_rigid_body.GetScaledModes();
        for (int pass = 0; pass < 2 && m_rigid_body_modes.cols() > 0; pass++) {
            const Eigen::MatrixXd modal_mass = m_rigid_body_modes.transpose() * (m_problem.GetMassMatrix() * m_rigid_body_modes);
            const Eigen::MatrixXd L = modal_mass.llt().matrixL();
            const Eigen::MatrixXd P = m_rigid_body_modes.transpose();
            m_rigid_body_modes = L.triangularView<Eigen::Lower>().solve(P).transpose();
        }
    }

  protected:
    using ChModeSearch<ScalarT>::m_problem;
    using ChModeSearch<ScalarT>::m_rigid_body;
    using ChModeSearch<ScalarT>::m_tolerance;

    /// Get the shift for the modes of lowest frequency: a negative value close to zero.
    virtual double GetLowShift() const = 0;

    /// Set up the shift-and-invert operator (K - shift*M)^-1 * M for the given shift, the square of an angular frequency.
    /// Throws std::invalid_argument if the factorization fails.
    virtual void SetupOperator(double shift) = 0;

    /// Apply the current shift-and-invert operator.
    virtual ChVectorDynamic<ScalarT> ApplyOperator(const ChVectorDynamic<ScalarT>& x) = 0;

    /// Find the modes other than the rigid-body modes that are closest to the square w2 of the base frequency.
    /// They are added to 'modes', which holds the rigid-body modes when this function is called, as many as necessary for the
    /// num_modes modes closest to w2 to be among all these. At least num_elastic are necessary. The operator is set up.
    virtual void FindElasticModes(int num_modes, int num_elastic, double w2, std::vector<Mode>& modes) = 0;

    virtual std::vector<Mode> FindClosestModes(int num_modes, double w) override {
        const double w2 = w * w;
        const int num_rigid = m_rigid_body.GetNumModes();
        const double first = std::pow(m_rigid_body.GetFirstElasticFrequency(), 2);

        std::vector<Mode> modes;
        for (int i = 0; i < num_rigid; i++)
            modes.push_back({ScalarT(0), w2, i, m_rigid_body_modes.col(i).template cast<ScalarT>(), {}});

        if (first > 0 && w2 < 0.9 * first) {
            // Below the first elastic frequency, known to a few percent, the elastic modes are wanted by increasing frequency: one
            // shift serves all such base frequencies, also zero. If w is low enough, all rigid-body modes are closer to it
            const int num_elastic = w2 < 0.4 * first ? num_modes - num_rigid : num_modes;
            if (num_elastic > 0) {
                SetupOperator(GetLowShift());
                FindElasticModes(num_modes, num_elastic, w2, modes);
            }
        } else if (first > 0) {
            SetupOperatorAround(w2);
            FindElasticModes(num_modes, num_modes, w2, modes);
        }

        this->KeepClosest(modes, num_modes);
        for (const auto& mode : modes) {
            if (mode.rigid_body_mode < 0 && !IsAccurate(mode)) {
                std::ostringstream msg;
                msg << "ChUndampedModeSearch: inaccurate mode with eigenvalue " << mode.lambda << ", found around the angular frequency " << w
                    << (Eigen::NumTraits<ScalarT>::IsComplex ? "" : " (this eigenvalue solver requires symmetric mass and stiffness matrices)");
                throw std::runtime_error(msg.str());
            }
        }
        return modes;
    }

    /// Compute the norm of a vector in the mass matrix.
    double GetMassNorm(const ChVectorDynamic<ScalarT>& x) const { return std::sqrt(std::abs(x.dot(m_problem.GetMassMatrix() * x))); }

    ChMatrixDynamic<> m_rigid_body_modes;  ///< rigid-body modes, as columns that are orthonormal in the mass matrix

  private:
    /// Set up the operator for the modes around the square w2 of an angular frequency, not below the first elastic one.
    /// The shift is w2, unless that is so close to the square of a natural frequency that the rounding errors of the operator spoil
    /// the other modes. Some natural frequencies are known. Closeness to another one shows in the growth of a vector to which
    /// the operator is applied; the shift is then moved and the operator set up again.
    void SetupOperatorAround(double w2) {
        const double distance = std::min(std::max(1e6 * m_rigid_body.GetRoundingError(), 1e-5 * w2), 0.01 * w2);
        double shift = m_rigid_body.GetShift(w2);
        const int max_attempts = 4;
        for (int attempt = 1;; attempt++) {
            try {
                SetupOperator(shift);
                std::mt19937 generator(5);
                ChVectorDynamic<ScalarT> x(m_problem.GetNumCoordinates());
                for (int i = 0; i < x.size(); i++)
                    x(i) = 2.0 * generator() / generator.max() - 1;
                double growth = 0;
                for (int i = 0; i < 2; i++) {
                    x = ApplyOperator(x / GetMassNorm(x));
                    growth = GetMassNorm(x);
                }
                if (growth * distance < 1 || attempt == max_attempts)
                    return;
            } catch (const std::invalid_argument&) {  // the factorization failed
                if (attempt == max_attempts)
                    throw;
            }
            shift += 3 * distance;
        }
    }

    /// Return true if a mode satisfies the equations of the system, projected on the mode.
    /// The terms of u^H*(K + lambda*M)*u cancel up to the error of the eigenvalue and the rounding errors of the strain energy.
    bool IsAccurate(const Mode& mode) const {
        const ScalarT mass = mode.u.dot(m_problem.GetMassMatrix() * mode.u);
        const ScalarT stiffness = mode.u.dot(m_problem.GetStiffnessMatrix() * mode.u);
        return std::abs(stiffness + mode.lambda * mass) <= (100 * m_tolerance * (std::abs(mode.lambda) + mode.distance) + 10 * m_rigid_body.GetRoundingError()) * std::abs(mass);
    }
};

/// @} chrono_solver

}  // end namespace chrono

#endif
