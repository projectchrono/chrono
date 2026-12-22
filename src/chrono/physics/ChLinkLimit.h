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

#ifndef CHLINKLIMIT_H
#define CHLINKLIMIT_H

#include "chrono/core/ChFrame.h"
#include "chrono/functions/ChFunction.h"
#include "chrono/solver/ChConstraintTwoBodies.h"

namespace chrono {

class ChCheckpointWriter;
class ChCheckpointReader;

/// Class for limits in ChLinkLock joints.
/// The lower and upper limits are rigid stops, each a unilateral constraint; optional cushions apply a spring-damper
/// force as the joint coordinate approaches a stop. The VI solvers (ChSolverVI: PSOR, APGD, BB, ADMM and the others)
/// solve the unilateral constraints within each step. The linear solvers (ChSolverLS: the direct and the Krylov solvers)
/// solve equalities only. With them, each stop is either closed (the joint coordinate is held at the limit) or open for
/// a whole step, as decided at the start of the step: it closes when the joint coordinate would reach the limit within
/// the step at its current rate, and it opens again when its reaction pulled in the last two steps. A change then lags
/// by one or two steps.
class ChApi ChLinkLimit {
  public:
    ChConstraintTwoBodies constr_upper;
    ChConstraintTwoBodies constr_lower;

    ChLinkLimit();
    ChLinkLimit(const ChLinkLimit& other);
    ~ChLinkLimit() {}

    ChLinkLimit* Clone() const { return new ChLinkLimit(*this); }

    bool IsActive() const { return m_active; }
    void SetActive(bool val);

    bool IsPenalty() const { return m_penalty_only; }
    void SetPenalty(bool val) { m_penalty_only = val; }

    double GetMax() const { return m_max; }
    double GetMin() const { return m_min; }
    double GetMaxCushion() const { return m_maxCushion; }
    double GetMinCushion() const { return m_minCushion; }
    double GetSpringCoefficientMax() const { return m_Kmax; }
    double GetSpringCoefficientMin() const { return m_Kmin; }
    double GetDampingCoefficientMax() const { return m_Rmax; }
    double GetDampingCoefficientMin() const { return m_Rmin; }
    double GetPolarAngleMax(double pol_ang) const;

    void SetMax(double val);
    void SetMin(double val);
    void SetMaxCushion(double val);
    void SetMinCushion(double val);
    void SetSpringCoefficientMax(double val) { m_Kmax = val; }
    void SetSpringCoefficientMin(double val) { m_Kmin = val; }
    void SetDampingCoefficientMax(double val) { m_Rmax = val; }
    void SetDampingCoefficientMin(double val) { m_Rmin = val; }

    void SetSpringModulationMax(std::shared_ptr<ChFunction> funct) { m_Kmax_modul = funct; }
    void SetSpringModulationMin(std::shared_ptr<ChFunction> funct) { m_Kmin_modul = funct; }
    void SetDamperModulationMax(std::shared_ptr<ChFunction> funct) { m_Rmax_modul = funct; }
    void SetDamperModulationMin(std::shared_ptr<ChFunction> funct) { m_Rmin_modul = funct; }
    void SetPolarAngleModulationMax(std::shared_ptr<ChFunction> funct) { m_polarMax_funct = funct; }

    std::shared_ptr<ChFunction> GetSpringModulationMax() const { return m_Kmax_modul; }
    std::shared_ptr<ChFunction> GetSpringModulationMin() const { return m_Kmin_modul; }
    std::shared_ptr<ChFunction> GetDamperModulationMax() const { return m_Rmax_modul; }
    std::shared_ptr<ChFunction> GetDamperModulationMin() const { return m_Rmin_modul; }
    std::shared_ptr<ChFunction> GetPolarAngleModulationMax() const { return m_polarMax_funct; }

    /// Return negative violation when x<min, or positive if x>max
    double GetViolation(double x) const;

    double GetForceTorque(double x, double x_dt) const;
    double GetPolarForce(double x, double x_dt, double pol_ang) const;

    /// Method to allow serialization of transient data to archives.
    void ArchiveOut(ChArchiveOut& archive_out);

    /// Method to allow deserialization of transient data from archives.
    void ArchiveIn(ChArchiveIn& archive_in);

  private:
    friend class ChLinkLock;
    friend class ChLinkDistance;

    /// State of a rigid stop with a linear solver.
    struct Stop {
        bool restart = false;      ///< decide from the gap alone (the limit changed since the last step)
        bool closed = false;       ///< closed in the current step
        bool pulled = false;       ///< the reaction pulled in the last closed step
        bool prev_closed = false;  ///< closed in the previous step
        bool prev_pulled = false;  ///< value of 'pulled' in the previous step
        double prev_reaction = 0;  ///< reaction in the previous step
        double reaction = 0;       ///< last reaction (multiplier of the constraint, with any solver)

        /// Decide whether the stop is closed in the step that starts, given its gap and the rate of the gap.
        void Decide(bool new_step, double gap, double gap_dt, double step);

        /// Save this state to a checkpoint.
        void Save(ChCheckpointWriter& writer) const;

        /// Load this state from a checkpoint.
        void Load(ChCheckpointReader& reader);
    };

    /// Save the state of the two stops to a checkpoint.
    void SaveInternalState(ChCheckpointWriter& writer) const;

    /// Load the state of the two stops from a checkpoint.
    void LoadInternalState(ChCheckpointReader& reader);

    Stop m_lower;   ///< stop at the lower limit
    Stop m_upper;   ///< stop at the upper limit
    bool m_linear;  ///< the solver of the system is a linear solver

    /// Have the next decision on the stops ignore their previous state, after a change of the limits.
    void RestartStops();

    /// Return true if the given stop is open with a linear solver, its constraint row then being inert.
    bool IsOpen(const Stop& stop) const { return m_linear && !stop.closed; }

    bool m_active;
    bool m_penalty_only;

    double m_max;
    double m_min;
    double m_maxCushion;
    double m_minCushion;
    double m_Kmax;
    double m_Kmin;
    double m_Rmax;
    double m_Rmin;

    std::shared_ptr<ChFunction> m_Kmax_modul;
    std::shared_ptr<ChFunction> m_Kmin_modul;
    std::shared_ptr<ChFunction> m_Rmax_modul;
    std::shared_ptr<ChFunction> m_Rmin_modul;
    std::shared_ptr<ChFunction> m_polarMax_funct;
};

CH_CLASS_VERSION(ChLinkLimit, 0)

}  // end namespace chrono

#endif
