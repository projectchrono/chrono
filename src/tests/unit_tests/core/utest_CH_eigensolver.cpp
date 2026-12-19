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
// Author: Dario Mangoni
// =============================================================================

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChBeamSectionEuler.h"
#include "chrono/fea/ChBuilderBeam.h"

#include "chrono/input_output/ChWriterCSV.h"
#include "chrono/utils/ChValidation.h"

#include "chrono/fea/ChMesh.h"

#include "chrono/solver/ChGeneralizedEigenSolver.h"
#include "chrono/solver/ChGeneralizedEigenSolverSym.h"
#include "chrono/solver/ChGeneralizedEigenSolverBase.h"
#include "chrono/solver/ChKrylovSchurEig.h"
#include "chrono/solver/ChRigidBodyModes.h"
#include "chrono/physics/ChModalAnalysisUndamped.h"
#include "chrono/physics/ChModalAnalysisDamped.h"

#include "chrono/solver/ChDirectSolverLScomplex.h"

#include "chrono_thirdparty/fast_matrix_market/app/Eigen.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <functional>
#include <iomanip>
#include <list>
#include <numeric>
#include <set>
#include <stdexcept>

#include "gtest/gtest.h"

using namespace chrono;
using namespace chrono::fea;

static const std::string val_dir = "../RESULTS/";
static const std::string out_dir = val_dir + "eigensolver/";
static const std::string ref_dir = "testing/eigensolver/";

static const double tolerance = 1e-3;

double GetEigenvaluesMaxDiff(const ChVectorDynamic<double>& eig1, const ChVectorDynamic<double>& eig2) {
    return (eig1 - eig2).lpNorm<Eigen::Infinity>();
}

double GetEigenvaluesMaxDiff(const ChVectorDynamic<std::complex<double>>& eig1,
                             const ChVectorDynamic<std::complex<double>>& eig2) {
    return std::max((eig1.real() - eig2.real()).lpNorm<Eigen::Infinity>(),
                    (eig1.imag().cwiseAbs() - eig2.imag().cwiseAbs()).lpNorm<Eigen::Infinity>());
}

void prepare_folders(std::string testname) {
    // Create output directory (if it does not already exist)
    if (!CreateOutputDirectory(std::filesystem::path(val_dir))) {
        std::cerr << "Error creating directory " << val_dir << std::endl;
        throw std::invalid_argument("Error creating directory " + val_dir);
    }
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cerr << "Error creating directory " << out_dir << std::endl;
        throw std::invalid_argument("Error creating directory " + out_dir);
    }
    if (!CreateOutputDirectory(std::filesystem::path(out_dir + testname))) {
        std::cerr << "Error creating directory " << out_dir + testname << std::endl;
        throw std::invalid_argument("Error creating directory " + out_dir + testname);
    }
}

std::shared_ptr<ChAssembly> BuildBeamFixBody(ChSystem& sys) {
    /*
     * Beam with end body
     *
     *   (fixed node)----()----()----()----()<--link-->[body]
     *
     */

    sys.Clear();

    auto assembly = chrono_types::make_shared<ChAssembly>();

    sys.Add(assembly);

    double beam_Young = 100.e6;
    double beam_density = 1000;
    double beam_wz = 0.3;
    double beam_wy = 0.05;
    double beam_L = 6;

    double body_end_xwidth = 0.5;

    // beam
    auto mesh = chrono_types::make_shared<ChMesh>();
    assembly->Add(mesh);

    mesh->SetAutomaticGravity(false);

    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();

    section->SetDensity(beam_density);
    section->SetYoungModulus(beam_Young);
    section->SetShearModulusFromPoisson(0.31);
    section->SetRayleighDampingBeta(0.00001);
    section->SetRayleighDampingAlpha(0.001);
    section->SetAsRectangularSection(beam_wy, beam_wz);

    ChBuilderBeamEuler builder;

    builder.BuildBeam(mesh,                      // the mesh where to put the created nodes and elements
                      section,                   // the ChBeamSectionEuler to use for the ChElementBeamEuler elements
                      4,                         // the number of ChElementBeamEuler to create
                      ChVector3d(0, 0, 0),       // the 'A' point in space (beginning of beam)
                      ChVector3d(beam_L, 0, 0),  // the 'B' point in space (end of beam)
                      ChVector3d(0, 1, 0)        // the 'Y' up direction of the section for the beam
    );

    builder.GetLastBeamNodes().front()->SetFixed(true);

    auto body_end = chrono_types::make_shared<ChBodyEasyBox>(body_end_xwidth, 1, 1, 200);
    body_end->SetPos(ChVector3d(beam_L + body_end_xwidth / 2.0, 0, 0));
    assembly->Add(body_end);

    auto link_beamend_body = chrono_types::make_shared<ChLinkMateFix>();
    link_beamend_body->Initialize(builder.GetLastBeamNodes().back(), body_end,
                                  ChFrame<>(ChVector3d(beam_L, 0, 0), QUNIT));
    assembly->Add(link_beamend_body);

    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    return assembly;
}

void generateKRMCqFromAssembly(std::shared_ptr<ChAssembly> assembly,
                               ChSparseMatrix& K,
                               ChSparseMatrix& R,
                               ChSparseMatrix& M,
                               ChSparseMatrix& Cq) {
    ChSystemNSC sys;
    sys.SetGravityY();

    assembly->Setup();
    assembly->Update(0.0, UpdateFlags::UPDATE_ALL_NO_VISUAL);

    ChSystemDescriptor temp_descriptor;

    temp_descriptor.BeginInsertion();
    assembly->InjectVariables(temp_descriptor);
    assembly->InjectKRMMatrices(temp_descriptor);
    assembly->InjectConstraints(temp_descriptor);
    temp_descriptor.EndInsertion();

    // Generate the A and B in state space
    int n_vars = temp_descriptor.CountActiveVariables();
    int n_constr = temp_descriptor.CountActiveConstraints();
    M.resize(n_vars, n_vars);
    K.resize(n_vars, n_vars);
    R.resize(n_vars, n_vars);
    Cq.resize(n_constr, n_vars);

    // Stiffness matrix
    assembly->LoadKRMMatrices(1.0, 0.0, 0.0);
    temp_descriptor.SetMassFactor(0.0);
    temp_descriptor.PasteMassKRMMatrixInto(K, 0, 0);

    // Damping matrix
    assembly->LoadKRMMatrices(0.0, 1.0, 0.0);
    temp_descriptor.SetMassFactor(0.0);
    temp_descriptor.PasteMassKRMMatrixInto(R, 0, 0);

    // Mass matrix
    assembly->LoadKRMMatrices(0.0, 0.0, 1.0);
    temp_descriptor.SetMassFactor(1.0);
    temp_descriptor.PasteMassKRMMatrixInto(M, 0, 0);

    // Constraint Jacobian
    assembly->LoadConstraintJacobians();
    temp_descriptor.PasteConstraintsJacobianMatrixInto(Cq, 0, 0);
}

void dumpKRMMatricesFromAssembly(std::shared_ptr<ChAssembly> assembly, std::string refname) {
    ChSparseMatrix K, R, M, Cq;

    generateKRMCqFromAssembly(assembly, K, R, M, Cq);

    std::ofstream stream_K(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_K.txt"));
    std::ofstream stream_R(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_R.txt"));
    std::ofstream stream_M(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_M.txt"));
    std::ofstream stream_Cq(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Cq.txt"));

    if (stream_M.fail() || stream_K.fail() || stream_R.fail() || stream_Cq.fail()) {
        std::cerr << "Error opening file for writing in " << ref_dir + refname << " folder" << std::endl;
        return;
    }

    fast_matrix_market::write_matrix_market_eigen(stream_M, M);
    fast_matrix_market::write_matrix_market_eigen(stream_K, K);
    fast_matrix_market::write_matrix_market_eigen(stream_R, R);
    fast_matrix_market::write_matrix_market_eigen(stream_Cq, Cq);
}

template <typename EigenSolverType, typename ScalarType>
void ExecuteEigenSolverCallAB(EigenSolverType eigen_solver, std::string refname) {
    ChSparseMatrix A;
    ChSparseMatrix B;
    ChMatrixDynamic<ScalarType> sigma_mat;
    ChMatrixDynamic<int> reqeigs_mat;
    ChMatrixDynamic<ScalarType> eigvects_MATLAB;
    ChVectorDynamic<ScalarType> eigvals_MATLAB;

    ChMatrixDynamic<ScalarType> eigvects_CHRONO;
    ChVectorDynamic<ScalarType> eigvals_CHRONO;

    std::ifstream stream_A(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_A.txt"));
    std::ifstream stream_B(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_B.txt"));
    std::ifstream stream_sigma(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_sigma.txt"));
    std::ifstream stream_reqeigs(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_reqeigs.txt"));
    std::ifstream stream_eigvals_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvals_MATLAB.txt"));
    std::ifstream stream_eigvects_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvects_MATLAB.txt"));

    fast_matrix_market::read_matrix_market_eigen(stream_A, A);
    fast_matrix_market::read_matrix_market_eigen(stream_B, B);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_sigma, sigma_mat);
    ScalarType sigma = sigma_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_reqeigs, reqeigs_mat);
    int reqeigs = reqeigs_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvals_MATLAB, eigvals_MATLAB);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvects_MATLAB, eigvects_MATLAB);

    eigen_solver.Solve(A, B, eigvects_CHRONO, eigvals_CHRONO, reqeigs, sigma);

    eigen_solver.SortRitzPairs(eigvals_MATLAB, eigvects_MATLAB);

    // std::ofstream stream_eigvals_CHRONO(
    //     utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvals_CHRONO.txt"));
    // std::ofstream stream_eigvects_CHRONO(
    //     utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvects_CHRONO.txt"));
    // fast_matrix_market::write_matrix_market_eigen_dense(stream_eigvals_CHRONO, eigvals_CHRONO);
    // fast_matrix_market::write_matrix_market_eigen_dense(stream_eigvects_CHRONO, eigvects_CHRONO);

    double max_delta_eigvals = GetEigenvaluesMaxDiff(eigvals_CHRONO, eigvals_MATLAB);
    ASSERT_NEAR(max_delta_eigvals, 0, tolerance) << "Eigenvalues not matching.\n"
                                                 << "MATLAB:\n"
                                                 << eigvals_MATLAB << "\nCHRONO:\n"
                                                 << eigvals_CHRONO << std::endl;

    double max_residual_CHRONO = eigen_solver.GetMaxResidual(A, B, eigvects_CHRONO, eigvals_CHRONO);

    ASSERT_NEAR(max_residual_CHRONO, 0, tolerance) << "Residuals exceeding threshold" << std::endl;
}

void ExecuteEigenSolverCallKMCq(ChGeneralizedEigenSolverSym& eigen_solver, std::string refname) {
    ChSparseMatrix M;
    ChSparseMatrix K;
    ChSparseMatrix Cq;
    ChMatrixDynamic<double> sigma_mat;
    ChMatrixDynamic<int> reqeigs_mat;
    ChMatrixDynamic<double> eigvects_MATLAB;
    ChVectorDynamic<double> eigvals_MATLAB;

    ChMatrixDynamic<double> eigvects_CHRONO;
    ChVectorDynamic<double> eigvals_CHRONO;

    std::ifstream stream_M(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_M.txt"));
    std::ifstream stream_K(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_K.txt"));
    std::ifstream stream_Cq(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Cq.txt"));
    std::ifstream stream_sigma(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_sigma.txt"));
    std::ifstream stream_reqeigs(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_reqeigs.txt"));
    std::ifstream stream_eigvals_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvals_MATLAB.txt"));
    std::ifstream stream_eigvects_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvects_MATLAB.txt"));

    fast_matrix_market::read_matrix_market_eigen(stream_M, M);
    fast_matrix_market::read_matrix_market_eigen(stream_K, K);
    fast_matrix_market::read_matrix_market_eigen(stream_Cq, Cq);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_sigma, sigma_mat);
    double sigma = sigma_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_reqeigs, reqeigs_mat);
    int reqeigs = reqeigs_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvals_MATLAB, eigvals_MATLAB);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvects_MATLAB, eigvects_MATLAB);

    eigen_solver.SortRitzPairs(eigvals_MATLAB, eigvects_MATLAB);

    const bool scaleCq = true;

    ChSparseMatrix A, B;
    double scaling = ChGeneralizedEigenSolverBase<double>::BuildUndampedSystem(M, K, Cq, A, B, scaleCq);

    // eigen_solver.sort_ritz_pairs = false;
    eigen_solver.Solve(A, B, eigvects_CHRONO, eigvals_CHRONO, reqeigs, sigma);

    double max_residual_CHRONO_AB = eigen_solver.GetMaxResidual(A, B, eigvects_CHRONO, eigvals_CHRONO);

    eigvects_CHRONO.bottomRows(Cq.rows()) *= scaling;

    // instead of doing a simple difference, consider the imaginary part to be the same if positive or negative
    double max_delta_eigvals = GetEigenvaluesMaxDiff(eigvals_CHRONO, eigvals_MATLAB);

    ASSERT_NEAR(max_delta_eigvals, 0, tolerance) << "Eigenvalues not matching.\n"
                                                 << "MATLAB:\n"
                                                 << eigvals_MATLAB << "\nCHRONO:\n"
                                                 << eigvals_CHRONO << std::endl;

    double max_residual_CHRONO = eigen_solver.GetMaxResidual(K, M, Cq, eigvects_CHRONO, eigvals_CHRONO);

    ASSERT_NEAR(max_residual_CHRONO, max_residual_CHRONO_AB, tolerance)
        << "Test developer error: residuals calculated on A,B are different from those calculated on K,M,Cq"
        << std::endl;

    ASSERT_NEAR(max_residual_CHRONO, 0, tolerance) << "Residuals exceeding threshold" << std::endl;
}

void ExecuteEigenSolverCallUnsymKMCq(std::string refname) {
    ChSparseMatrix M;
    ChSparseMatrix K;
    ChSparseMatrix Cq;
    ChMatrixDynamic<std::complex<double>> sigma_mat;
    ChMatrixDynamic<int> reqeigs_mat;
    ChMatrixDynamic<std::complex<double>> eigvects_MATLAB;
    ChVectorDynamic<std::complex<double>> eigvals_MATLAB;

    ChMatrixDynamic<std::complex<double>> eigvects_CHRONO;
    ChVectorDynamic<std::complex<double>> eigvals_CHRONO;

    std::ifstream stream_M(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_M.txt"));
    std::ifstream stream_K(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_K.txt"));
    std::ifstream stream_Cq(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Cq.txt"));
    std::ifstream stream_sigma(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_sigma.txt"));
    std::ifstream stream_reqeigs(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_reqeigs.txt"));
    std::ifstream stream_eigvals_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvals_MATLAB.txt"));
    std::ifstream stream_eigvects_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvects_MATLAB.txt"));

    fast_matrix_market::read_matrix_market_eigen(stream_M, M);
    fast_matrix_market::read_matrix_market_eigen(stream_K, K);
    fast_matrix_market::read_matrix_market_eigen(stream_Cq, Cq);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_sigma, sigma_mat);
    std::complex<double> sigma = sigma_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_reqeigs, reqeigs_mat);
    int reqeigs = reqeigs_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvals_MATLAB, eigvals_MATLAB);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvects_MATLAB, eigvects_MATLAB);

    ChGeneralizedEigenSolverKrylovSchur eigen_solver(chrono_types::make_shared<ChSolverSparseComplexLU>());

    eigen_solver.SortRitzPairs(eigvals_MATLAB, eigvects_MATLAB);

    const bool scaleCq = true;

    ChSparseMatrix A, B;
    double scaling = ChGeneralizedEigenSolverBase<std::complex<double>>::BuildUndampedSystem(M, K, Cq, A, B, scaleCq);

    // eigen_solver.sort_ritz_pairs = false;
    eigen_solver.Solve(A, B, eigvects_CHRONO, eigvals_CHRONO, reqeigs, sigma);
    double max_residual_CHRONO_AB = eigen_solver.GetMaxResidual(A, B, eigvects_CHRONO, eigvals_CHRONO);

    eigvects_CHRONO.bottomRows(Cq.rows()) *= scaling;

    // instead of doing a simple difference, consider the imaginary part to be the same if positive or negative
    double max_delta_eigvals = GetEigenvaluesMaxDiff(eigvals_CHRONO, eigvals_MATLAB);

    ASSERT_NEAR(max_delta_eigvals, 0, tolerance) << "Eigenvalues not matching.\n"
                                                 << "MATLAB:\n"
                                                 << eigvals_MATLAB << "\nCHRONO:\n"
                                                 << eigvals_CHRONO << std::endl;

    double max_residual_CHRONO = eigen_solver.GetMaxResidual(K, M, Cq, eigvects_CHRONO, eigvals_CHRONO);

    ASSERT_NEAR(max_residual_CHRONO, max_residual_CHRONO_AB, tolerance)
        << "Test developer error: residuals calculated on A,B are different from those calculated on K,M,Cq"
        << std::endl;

    ASSERT_NEAR(max_residual_CHRONO, 0, tolerance) << "Residuals exceeding threshold" << std::endl;
}

void ExecuteEigenSolverCallKRMCq(std::string refname) {
    ChSparseMatrix M;
    ChSparseMatrix K;
    ChSparseMatrix R;
    ChSparseMatrix Cq;
    ChMatrixDynamic<std::complex<double>> sigma_mat;
    ChMatrixDynamic<int> reqeigs_mat;
    ChMatrixDynamic<std::complex<double>> eigvects_MATLAB;
    ChVectorDynamic<std::complex<double>> eigvals_MATLAB;

    ChMatrixDynamic<std::complex<double>> eigvects_CHRONO;
    ChVectorDynamic<std::complex<double>> eigvals_CHRONO;

    std::ifstream stream_M(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_M.txt"));
    std::ifstream stream_R(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_R.txt"));
    std::ifstream stream_K(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_K.txt"));
    std::ifstream stream_Cq(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Cq.txt"));
    std::ifstream stream_sigma(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_sigma.txt"));
    std::ifstream stream_reqeigs(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_reqeigs.txt"));
    std::ifstream stream_eigvals_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvals_MATLAB.txt"));
    std::ifstream stream_eigvects_MATLAB(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvects_MATLAB.txt"));

    fast_matrix_market::read_matrix_market_eigen(stream_M, M);
    fast_matrix_market::read_matrix_market_eigen(stream_K, K);
    fast_matrix_market::read_matrix_market_eigen(stream_R, R);
    fast_matrix_market::read_matrix_market_eigen(stream_Cq, Cq);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_sigma, sigma_mat);
    std::complex<double> sigma = sigma_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_reqeigs, reqeigs_mat);
    int reqeigs = reqeigs_mat(0, 0);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvals_MATLAB, eigvals_MATLAB);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvects_MATLAB, eigvects_MATLAB);

    ChGeneralizedEigenSolverKrylovSchur eigen_solver(chrono_types::make_shared<ChSolverSparseComplexLU>());
    eigen_solver.SortRitzPairs(eigvals_MATLAB, eigvects_MATLAB);

    const bool scaleCq = true;
    ChSparseMatrix A, B;
    double scaling = eigen_solver.BuildDampedSystem(M, R, K, Cq, A, B, scaleCq);

    eigen_solver.Solve(A, B, eigvects_CHRONO, eigvals_CHRONO, reqeigs, sigma);

    double max_residual_CHRONO_AB = eigen_solver.GetMaxResidual(A, B, eigvects_CHRONO, eigvals_CHRONO);

    eigvects_CHRONO.bottomRows(Cq.rows()) *= scaling;

    // instead of doing a simple difference, consider the imaginary part to be the same if positive or negative
    double max_delta_eigvals = GetEigenvaluesMaxDiff(eigvals_CHRONO, eigvals_MATLAB);

    ASSERT_NEAR(max_delta_eigvals, 0, tolerance) << "Eigenvalues not matching.\n"
                                                 << "MATLAB:\n"
                                                 << eigvals_MATLAB << "\nCHRONO:\n"
                                                 << eigvals_CHRONO << std::endl;
    double max_residual_CHRONO = eigen_solver.GetMaxResidual(K, R, M, Cq, eigvects_CHRONO, eigvals_CHRONO);

    ASSERT_NEAR(max_residual_CHRONO, max_residual_CHRONO_AB, tolerance)
        << "Test developer error: residuals calculated on A,B are different from those calculated on K,R,M,Cq"
        << std::endl;

    ASSERT_NEAR(max_residual_CHRONO, 0, tolerance) << "Residuals exceeding threshold" << std::endl;
}

// Access to the protected nonzero counters of the eigensolver base class
class NonZeroCounters : public ChGeneralizedEigenSolverBase<double> {
  public:
    using ChGeneralizedEigenSolverBase<double>::CountNonZerosForEachRow;
    using ChGeneralizedEigenSolverBase<double>::CountNonZerosForEachRowTransposed;
};

TEST(CountNonZerosForEachRow, Count) {
    std::string refname = "CountNonZeros";

    ChSparseMatrix Q;
    Eigen::VectorXi Q_nnz_rows_MATLAB;
    Eigen::VectorXi Q_nnz_cols_MATLAB;

    std::ifstream stream_Q(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Q.txt"));
    std::ifstream stream_Q_nnz_rows(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Q_nnz_rows.txt"));
    std::ifstream stream_Q_nnz_cols(
        utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Q_nnz_cols.txt"));
    fast_matrix_market::read_matrix_market_eigen(stream_Q, Q);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_Q_nnz_rows, Q_nnz_rows_MATLAB);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_Q_nnz_cols, Q_nnz_cols_MATLAB);

    Eigen::VectorXi Q_nnz_rows_CHRONO(Q.rows());
    Q_nnz_rows_CHRONO.setZero();
    Eigen::VectorXi Q_nnz_cols_CHRONO(Q.cols());
    Q_nnz_cols_CHRONO.setZero();

    NonZeroCounters::CountNonZerosForEachRow(Q, Q_nnz_rows_CHRONO, 0);
    NonZeroCounters::CountNonZerosForEachRowTransposed(Q, Q_nnz_cols_CHRONO, 0);

    ASSERT_EQ(Q_nnz_rows_CHRONO, Q_nnz_rows_MATLAB);
    ASSERT_EQ(Q_nnz_cols_CHRONO, Q_nnz_cols_MATLAB);
}

TEST(ChGeneralizedEigenSolverLanczos, SymAB) {
    ExecuteEigenSolverCallAB<ChGeneralizedEigenSolverLanczos, double>(ChGeneralizedEigenSolverLanczos(), "SymAB");
}

TEST(ChGeneralizedEigenSolverLanczos, SymKMCq) {
    ChGeneralizedEigenSolverLanczos eigen_solver;
    ExecuteEigenSolverCallKMCq(eigen_solver, "SymKMCq");
}

TEST(ChGeneralizedEigenSolverLanczos, SymKMCqChrono_AB) {
    ExecuteEigenSolverCallAB<ChGeneralizedEigenSolverLanczos, double>(ChGeneralizedEigenSolverLanczos(), "SymKMCqChrono");
}

TEST(ChGeneralizedEigenSolverLanczos, SymKMCqChrono) {
    ChGeneralizedEigenSolverLanczos eigen_solver;
    ExecuteEigenSolverCallKMCq(eigen_solver, "SymKMCqChrono");
}

TEST(ChGeneralizedEigenSolverKrylovSchur, UnsymAB) {
    ExecuteEigenSolverCallAB<ChGeneralizedEigenSolverKrylovSchur, std::complex<double>>(ChGeneralizedEigenSolverKrylovSchur(chrono_types::make_shared<ChSolverSparseComplexLU>()),
                                                                                        "UnsymAB");
}

TEST(ChGeneralizedEigenSolverKrylovSchur, UnsymKMCq) {
    ExecuteEigenSolverCallUnsymKMCq("UnsymKMCq");
}

TEST(ChGeneralizedEigenSolverKrylovSchur, UnsymKRMCq) {
    ExecuteEigenSolverCallKRMCq("UnsymKRMCq");
}

// ---- Two requests at different shifts ----

// The two requests (number of eigenvalues and shift) of the MATLAB eigs calls that produced a reference.
template <typename ScalarType>
std::list<std::pair<int, ScalarType>> ReadTwoRequests(const std::string& refname) {
    std::list<std::pair<int, ScalarType>> requests;
    for (std::string k : {"1", "2"}) {
        std::ifstream stream_sigma(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_sigma_" + k + ".txt"));
        std::ifstream stream_reqeigs(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_reqeigs_" + k + ".txt"));
        ChMatrixDynamic<ScalarType> sigma_mat;
        ChMatrixDynamic<int> reqeigs_mat;
        fast_matrix_market::read_matrix_market_eigen_dense(stream_sigma, sigma_mat);
        fast_matrix_market::read_matrix_market_eigen_dense(stream_reqeigs, reqeigs_mat);
        requests.push_back({reqeigs_mat(0, 0), sigma_mat(0, 0)});
    }
    return requests;
}

// Number of modes among the num_eigvals eigenvalues closest to the shift, counting both members of a complex pair as
// eigenvalues. The reference lists each mode once, a complex pair by one of its members.
int NumModesClosestToShift(const ChVectorDynamic<std::complex<double>>& ref_eigvals, int num_eigvals, std::complex<double> shift) {
    std::vector<std::pair<double, int>> eigvals;  // distance to the shift and mode of each eigenvalue
    for (int i = 0; i < ref_eigvals.size(); i++) {
        eigvals.push_back({std::abs(ref_eigvals(i) - shift), i});
        if (ref_eigvals(i).imag() != 0)
            eigvals.push_back({std::abs(std::conj(ref_eigvals(i)) - shift), i});
    }
    std::sort(eigvals.begin(), eigvals.end());
    std::set<int> modes;
    for (int k = 0; k < num_eigvals && k < static_cast<int>(eigvals.size()); k++)
        modes.insert(eigvals[k].second);
    return static_cast<int>(modes.size());
}

TEST(ChGeneralizedEigenSolverLanczos, SymKMCq_multifreq) {
    // The reference lists the modes found by two overlapping MATLAB requests: the 5 eigenvalues closest to -0.1 are
    // among the 12 closest to -0.2. Merged by SolveEigenProblem, the same requests must return these 12 modes, each once.
    std::string refname = "SymKMCq_multifreq";

    ChSparseMatrix M;
    ChSparseMatrix K;
    ChSparseMatrix Cq;
    ChMatrixDynamic<double> eigvects_MATLAB;
    ChVectorDynamic<double> eigvals_MATLAB;

    ChMatrixDynamic<double> eigvects_CHRONO;
    ChVectorDynamic<double> eigvals_CHRONO;

    std::ifstream stream_M(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_M.txt"));
    std::ifstream stream_K(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_K.txt"));
    std::ifstream stream_Cq(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Cq.txt"));
    std::ifstream stream_eigvals_MATLAB(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvals_MATLAB.txt"));
    std::ifstream stream_eigvects_MATLAB(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvects_MATLAB.txt"));

    fast_matrix_market::read_matrix_market_eigen(stream_M, M);
    fast_matrix_market::read_matrix_market_eigen(stream_K, K);
    fast_matrix_market::read_matrix_market_eigen(stream_Cq, Cq);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvals_MATLAB, eigvals_MATLAB);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvects_MATLAB, eigvects_MATLAB);

    // the eigenvalues of a symmetric problem are real, so MATLAB and SolveEigenProblem count a request the same way
    std::list<std::pair<int, double>> eig_requests = ReadTwoRequests<double>(refname);

    ChGeneralizedEigenSolverLanczos eigen_solver;
    eigen_solver.SortRitzPairs(eigvals_MATLAB, eigvects_MATLAB);

    const bool scaleCq = true;
    ChSparseMatrix A, B;
    double scaling = ChGeneralizedEigenSolverBase<double>::BuildUndampedSystem(M, K, Cq, A, B, scaleCq);

    SolveEigenProblem(eigen_solver, A, B, eigvects_CHRONO, eigvals_CHRONO, eig_requests);

    ASSERT_EQ(eigvals_CHRONO.size(), eigvals_MATLAB.size()) << "Different number of eigenvalues found.\n"
                                                            << "MATLAB:\n"
                                                            << eigvals_MATLAB << "\nCHRONO:\n"
                                                            << eigvals_CHRONO << std::endl;

    double max_residual_CHRONO_AB = eigen_solver.GetMaxResidual(A, B, eigvects_CHRONO, eigvals_CHRONO);

    eigvects_CHRONO.bottomRows(Cq.rows()) *= scaling;

    double max_delta_eigvals = GetEigenvaluesMaxDiff(eigvals_CHRONO, eigvals_MATLAB);

    ASSERT_NEAR(max_delta_eigvals, 0, tolerance) << "Eigenvalues not matching.\n"
                                                 << "MATLAB:\n"
                                                 << eigvals_MATLAB << "\nCHRONO:\n"
                                                 << eigvals_CHRONO << std::endl;

    double max_residual_CHRONO = eigen_solver.GetMaxResidual(K, M, Cq, eigvects_CHRONO, eigvals_CHRONO);

    ASSERT_NEAR(max_residual_CHRONO, max_residual_CHRONO_AB, tolerance)
        << "Test developer error: residuals calculated on A,B are different from those calculated on K,M,Cq" << std::endl;

    ASSERT_NEAR(max_residual_CHRONO, 0, tolerance) << "Residuals exceeding threshold" << std::endl;
}

TEST(ChGeneralizedEigenSolverKrylovSchur, UnsymKRMCq_multifreq) {
    // The reference lists the modes found by two MATLAB requests, each mode once (a complex pair by one member). MATLAB
    // counts the eigenvalues of a request, both members of a complex pair, while SolveEigenProblem counts modes: the 5
    // eigenvalues closest to 0.1 are 3 modes and the 12 closest to 0.9 are 7. Merged by SolveEigenProblem, requests of
    // these numbers of modes must return the 10 modes of the reference, each once.
    std::string refname = "UnsymKRMCq_multifreq";

    ChSparseMatrix M;
    ChSparseMatrix K;
    ChSparseMatrix R;
    ChSparseMatrix Cq;
    ChMatrixDynamic<std::complex<double>> eigvects_MATLAB;
    ChVectorDynamic<std::complex<double>> eigvals_MATLAB;

    ChMatrixDynamic<std::complex<double>> eigvects_CHRONO;
    ChVectorDynamic<std::complex<double>> eigvals_CHRONO;

    std::ifstream stream_M(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_M.txt"));
    std::ifstream stream_R(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_R.txt"));
    std::ifstream stream_K(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_K.txt"));
    std::ifstream stream_Cq(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Cq.txt"));
    std::ifstream stream_eigvals_MATLAB(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvals_MATLAB.txt"));
    std::ifstream stream_eigvects_MATLAB(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_eigvects_MATLAB.txt"));

    fast_matrix_market::read_matrix_market_eigen(stream_M, M);
    fast_matrix_market::read_matrix_market_eigen(stream_K, K);
    fast_matrix_market::read_matrix_market_eigen(stream_R, R);
    fast_matrix_market::read_matrix_market_eigen(stream_Cq, Cq);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvals_MATLAB, eigvals_MATLAB);
    fast_matrix_market::read_matrix_market_eigen_dense(stream_eigvects_MATLAB, eigvects_MATLAB);

    std::list<std::pair<int, std::complex<double>>> eig_requests;
    for (const auto& request : ReadTwoRequests<std::complex<double>>(refname))
        eig_requests.push_back({NumModesClosestToShift(eigvals_MATLAB, request.first, request.second), request.second});

    ChGeneralizedEigenSolverKrylovSchur eigen_solver(chrono_types::make_shared<ChSolverSparseComplexLU>());
    eigen_solver.SortRitzPairs(eigvals_MATLAB, eigvects_MATLAB);

    const bool scaleCq = true;
    ChSparseMatrix A, B;
    double scaling = eigen_solver.BuildDampedSystem(M, R, K, Cq, A, B, scaleCq);

    SolveEigenProblem(eigen_solver, A, B, eigvects_CHRONO, eigvals_CHRONO, eig_requests);

    ASSERT_EQ(eigvals_CHRONO.size(), eigvals_MATLAB.size()) << "Different number of eigenvalues found.\n"
                                                            << "MATLAB:\n"
                                                            << eigvals_MATLAB << "\nCHRONO:\n"
                                                            << eigvals_CHRONO << std::endl;

    double max_residual_CHRONO_AB = eigen_solver.GetMaxResidual(A, B, eigvects_CHRONO, eigvals_CHRONO);

    eigvects_CHRONO.bottomRows(Cq.rows()) *= scaling;

    // instead of doing a simple difference, consider the imaginary part to be the same if positive or negative
    double max_delta_eigvals = GetEigenvaluesMaxDiff(eigvals_CHRONO, eigvals_MATLAB);

    ASSERT_NEAR(max_delta_eigvals, 0, tolerance) << "Eigenvalues not matching.\n"
                                                 << "MATLAB:\n"
                                                 << eigvals_MATLAB << "\nCHRONO:\n"
                                                 << eigvals_CHRONO << std::endl;

    double max_residual_CHRONO = eigen_solver.GetMaxResidual(K, R, M, Cq, eigvects_CHRONO, eigvals_CHRONO);

    ASSERT_NEAR(max_residual_CHRONO, max_residual_CHRONO_AB, tolerance)
        << "Test developer error: residuals calculated on A,B are different from those calculated on K,R,M,Cq" << std::endl;

    ASSERT_NEAR(max_residual_CHRONO, 0, tolerance) << "Residuals exceeding threshold" << std::endl;
}

// ---- Unconverged solves ----

TEST(ChGeneralizedEigenSolverKrylovSchur, unconverged_solve_returns_converged_pairs) {
    // Stopped after one restart, a Krylov-Schur solve for the 14 eigenvalues of the UnsymKRMCq_multifreq problem closest
    // to 0.9 has converged only some of them. It must return those only, as many as it reports, so that SolveEigenProblem
    // keeps accurate modes only. Over many start vectors, the largest residual of a solve stays below 2e-7 with converged
    // eigenpairs only, and exceeds 1e-4 when unconverged ones are mixed in.
    std::string refname = "UnsymKRMCq_multifreq";

    ChSparseMatrix M;
    ChSparseMatrix K;
    ChSparseMatrix R;
    ChSparseMatrix Cq;

    std::ifstream stream_M(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_M.txt"));
    std::ifstream stream_R(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_R.txt"));
    std::ifstream stream_K(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_K.txt"));
    std::ifstream stream_Cq(utils::GetValidationDataFile(ref_dir + refname + "/" + refname + "_Cq.txt"));

    fast_matrix_market::read_matrix_market_eigen(stream_M, M);
    fast_matrix_market::read_matrix_market_eigen(stream_K, K);
    fast_matrix_market::read_matrix_market_eigen(stream_R, R);
    fast_matrix_market::read_matrix_market_eigen(stream_Cq, Cq);

    ChSparseMatrix A, B;
    ChGeneralizedEigenSolverBase<std::complex<double>>::BuildDampedSystem(M, R, K, Cq, A, B, true);

    const double residual_tolerance = 1e-5;

    ChGeneralizedEigenSolverKrylovSchur eigen_solver;
    eigen_solver.SetMaxIterations(1);

    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    int num_converged = eigen_solver.Solve(A, B, eigvects, eigvals, 14, std::complex<double>(0.9, 0));
    ASSERT_LT(num_converged, 14) << "The solve converged in one restart, so it does not test an unconverged solve.";
    ASSERT_EQ(eigvals.size(), num_converged);
    ASSERT_EQ(eigvects.cols(), num_converged);
    EXPECT_LT(eigen_solver.GetMaxResidual(A, B, eigvects, eigvals), residual_tolerance);

    std::list<std::pair<int, std::complex<double>>> eig_requests = {{3, std::complex<double>(0.1, 0)}, {7, std::complex<double>(0.9, 0)}};
    SolveEigenProblem(eigen_solver, A, B, eigvects, eigvals, eig_requests);
    EXPECT_LT(eigen_solver.GetMaxResidual(A, B, eigvects, eigvals), residual_tolerance);

    // without any restart, nothing has converged and nothing is returned
    eigen_solver.SetMaxIterations(0);
    EXPECT_EQ(eigen_solver.Solve(A, B, eigvects, eigvals, 14, std::complex<double>(0.9, 0)), 0);
    EXPECT_EQ(eigvals.size(), 0);
    EXPECT_EQ(eigvects.cols(), 0);
}

template <typename EigsolverType>
void ExecuteModalAnalysisUndamped() {
    ChSystemNSC sys;
    sys.SetGravityY();

    auto assembly = BuildBeamFixBody(sys);

    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);

    auto eigen_solver = chrono_types::make_shared<EigsolverType>();
    int num_modes = 10;

    ChModalAnalysisUndamped<EigsolverType> modal_solver(num_modes, 1e-5, true, false, eigen_solver);
    modal_solver.SetClipPositionCoords(false);
    ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects_assembly;
    ChVectorDynamic<typename EigsolverType::ScalarType> eigvals_assembly;
    ChVectorDynamic<double> freq_assembly;
    modal_solver.Solve(*assembly, eigvects_assembly, eigvals_assembly, freq_assembly);

    ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects_KMCq;
    ChVectorDynamic<typename EigsolverType::ScalarType> eigvals_KMCq;
    ChVectorDynamic<double> freq_KMCq;
    modal_solver.Solve(K, M, Cq, eigvects_KMCq, eigvals_KMCq, freq_KMCq);

    double eigvals_diff = GetEigenvaluesMaxDiff(eigvals_assembly, eigvals_KMCq);

    double res_CHRONO_KMCq = eigen_solver->GetMaxResidual(K, M, Cq, eigvects_KMCq, eigvals_KMCq);

    double res_CHRONO_assembly = eigen_solver->GetMaxResidual(K, M, Cq, eigvects_assembly, eigvals_assembly);

    ASSERT_NEAR(eigvals_diff, 0, tolerance)
        << "Eigvals difference: " << eigvals_diff << " above threshold: " << tolerance << std::endl;

    ASSERT_NEAR(res_CHRONO_KMCq, 0, tolerance)
        << "Residuals (KMCq mode): " << res_CHRONO_KMCq << " above threshold: " << tolerance << std::endl;

    ASSERT_NEAR(res_CHRONO_assembly, 0, tolerance)
        << "Residuals (assembly mode): " << res_CHRONO_assembly << " above threshold: " << tolerance << std::endl;
}

TEST(ChModalAnalysisUndamped, ChGeneralizedEigenSolverKrylovSchur) {
    // WARNING: the test is not actually generating unsymmetric matrices!
    ExecuteModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur>();
}

TEST(ChModalAnalysisUndamped, ChGeneralizedEigenSolverLanczos) {
    ExecuteModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisDamped, ChGeneralizedEigenSolverKrylovSchur) {
    ChSystemNSC sys;
    sys.SetGravityY();

    auto assembly = BuildBeamFixBody(sys);

    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);

    auto eigen_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
    int num_modes = 10;

    ChModalAnalysisDamped modal_solver(num_modes, 1e-5, true, false, eigen_solver);
    modal_solver.SetClipPositionCoords(false);
    ChMatrixDynamic<typename ChGeneralizedEigenSolverKrylovSchur::ScalarType> eigvects_assembly;
    ChVectorDynamic<typename ChGeneralizedEigenSolverKrylovSchur::ScalarType> eigvals_assembly;
    ChVectorDynamic<double> freq_assembly;
    ChVectorDynamic<double> damping_ratios_assembly;
    modal_solver.Solve(*assembly, eigvects_assembly, eigvals_assembly, freq_assembly, damping_ratios_assembly);

    ChMatrixDynamic<typename ChGeneralizedEigenSolverKrylovSchur::ScalarType> eigvects_KRMCq;
    ChVectorDynamic<typename ChGeneralizedEigenSolverKrylovSchur::ScalarType> eigvals_KRMCq;
    ChVectorDynamic<double> freq_KRMCq;
    ChVectorDynamic<double> damping_ratios_KRMCq;
    modal_solver.Solve(K, R, M, Cq, eigvects_KRMCq, eigvals_KRMCq, freq_KRMCq, damping_ratios_KRMCq);

    double eigvals_diff = GetEigenvaluesMaxDiff(eigvals_assembly, eigvals_KRMCq);

    double res_CHRONO_KRMCq = eigen_solver->GetMaxResidual(K, R, M, Cq, eigvects_KRMCq, eigvals_KRMCq);

    double res_CHRONO_assembly = eigen_solver->GetMaxResidual(K, R, M, Cq, eigvects_assembly, eigvals_assembly);

    ASSERT_NEAR(eigvals_diff, 0, tolerance)
        << "Eigvals difference: " << eigvals_diff << " above threshold: " << tolerance << std::endl;

    ASSERT_NEAR(res_CHRONO_KRMCq, 0, tolerance)
        << "Residuals (KRMCq mode): " << res_CHRONO_KRMCq << " above threshold: " << tolerance << std::endl;

    ASSERT_NEAR(res_CHRONO_assembly, 0, tolerance)
        << "Residuals (assembly mode): " << res_CHRONO_assembly << " above threshold: " << tolerance << std::endl;
}

// ---- Rigid-body modes, repeated modes and overlapping requests ----

// A free steel Euler beam along x (10 elements, length 1), turned by the given rotation, with a section of widths wy and
// wz and no damping. Its first six modes are rigid-body modes; with a square section, each bending frequency belongs to
// two modes, one per plane.
std::shared_ptr<ChAssembly> BuildFreeBeam(ChSystem& sys, double wy, double wz, const ChQuaternion<>& rotation = QUNIT) {
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(wy, wz, 2e11, 8e10, 7800);
    section->SetRayleighDamping(0);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, 10, ChVector3d(0, 0, 0), rotation.GetAxisX(), rotation.GetAxisY());
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    return assembly;
}

// Number of linearly independent eigenvectors (columns).
template <typename ScalarType>
int NumIndependentModes(const ChMatrixDynamic<ScalarType>& eigvects) {
    ChMatrixDynamic<ScalarType> normalized = eigvects.colwise().normalized();
    Eigen::ColPivHouseholderQR<ChMatrixDynamic<ScalarType>> qr(normalized);
    qr.setThreshold(1e-6);
    return static_cast<int>(qr.rank());
}

template <typename EigsolverType>
void CheckFreeBeamUndamped() {
    // The lowest ten modes of the free beam with a square section are its six rigid-body modes and two pairs of bending
    // modes. All must be returned, with the frequencies sqrt(|eigenvalue|) / (2 pi) of the undamped problem.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02);
    ChModalAnalysisUndamped<EigsolverType> modal_solver(10, 1.0);
    ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
    ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
    ChVectorDynamic<double> freq;
    int num_modes = modal_solver.Solve(*assembly, eigvects, eigvals, freq);
    std::cout << "free beam, undamped, frequencies:";
    for (int i = 0; i < num_modes; i++)
        std::cout << " " << freq(i);
    std::cout << std::endl;

    ASSERT_EQ(num_modes, 10);
    for (int i = 0; i < 6; i++)
        EXPECT_LT(freq(i), 1e-3 * freq(6));         // rigid-body modes
    EXPECT_NEAR(freq(7), freq(6), 1e-6 * freq(6));  // first bending frequency, in both planes
    EXPECT_NEAR(freq(9), freq(8), 1e-6 * freq(8));  // second bending frequency, in both planes
    EXPECT_GT(freq(8), 2 * freq(6));
    EXPECT_NEAR(freq(6), std::sqrt(std::abs(eigvals(6))) / CH_2PI, 1e-9 * freq(6));
    EXPECT_EQ(NumIndependentModes(eigvects), 10);
}

TEST(ChModalAnalysisUndamped, free_beam_ChGeneralizedEigenSolverLanczos) {
    CheckFreeBeamUndamped<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, free_beam_ChGeneralizedEigenSolverKrylovSchur) {
    CheckFreeBeamUndamped<ChGeneralizedEigenSolverKrylovSchur>();
}

TEST(ChModalAnalysisUndamped, overlapping_requests_return_each_mode_once) {
    // Requests of eight modes around 1 and around 150 both find the rigid-body modes and the first pair of bending modes
    // (about 97): each mode must be returned once, so fewer than the 16 modes requested come back.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02);
    std::vector<ChModalAnalysis::ChFreqSpan> spans = {{8, 1.0}, {8, 150.0}};
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> modal_solver(spans);
    ChMatrixDynamic<double> eigvects;
    ChVectorDynamic<double> eigvals;
    ChVectorDynamic<double> freq;
    int num_modes = modal_solver.Solve(*assembly, eigvects, eigvals, freq);
    int num_rigid = 0;
    std::cout << "free beam, two overlapping requests, frequencies:";
    for (int i = 0; i < num_modes; i++) {
        std::cout << " " << freq(i);
        if (freq(i) < 1.0)
            num_rigid++;
    }
    std::cout << std::endl;

    EXPECT_EQ(num_rigid, 6);
    EXPECT_LT(num_modes, 16);
    EXPECT_EQ(NumIndependentModes(eigvects), num_modes);
}

TEST(ChModalAnalysisDamped, free_beam_returns_requested_modes) {
    // Without damping, the damped analysis must return the ten modes of the undamped one: each oscillating mode once, by
    // its eigenvalue with positive imaginary part; each rigid-body mode once, although zero is a defective eigenvalue of
    // the damped problem that the eigenvalue solver returns twice; and both modes of each repeated bending frequency.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02);

    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> undamped_solver(10, 1.0);
    ChMatrixDynamic<double> eigvects_undamped;
    ChVectorDynamic<double> eigvals_undamped;
    ChVectorDynamic<double> freq_undamped;
    ASSERT_EQ(undamped_solver.Solve(*assembly, eigvects_undamped, eigvals_undamped, freq_undamped), 10);

    ChModalAnalysisDamped modal_solver(10, 1.0);
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    ChVectorDynamic<double> freq;
    ChVectorDynamic<double> damping_ratios;
    int num_modes = modal_solver.Solve(*assembly, eigvects, eigvals, freq, damping_ratios);
    std::cout << "free beam, damped analysis without damping, eigenvalues / (2 pi):";
    for (int i = 0; i < num_modes; i++)
        std::cout << " " << eigvals(i) / CH_2PI;
    std::cout << std::endl;

    ASSERT_EQ(num_modes, 10);
    for (int i = 0; i < 6; i++)
        EXPECT_LT(freq(i), 1e-3 * freq(6));  // rigid-body modes
    for (int i = 6; i < 10; i++) {
        EXPECT_NEAR(freq(i), freq_undamped(i), 1e-6 * freq_undamped(i));
        EXPECT_GT(eigvals(i).imag(), 0);
        EXPECT_NEAR(damping_ratios(i), 0, 1e-6);
    }
    EXPECT_EQ(NumIndependentModes(eigvects), 10);
}

// ---- Small problems ----

// A steel Euler beam along x (5 elements, length 1) clamped at both ends, with a section of widths 0.01 and 0.02 and no
// damping: 24 coordinates, as many as the fixed-interface problem of a small Craig-Bampton part.
std::shared_ptr<ChAssembly> BuildClampedBeam(ChSystem& sys) {
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.01, 0.02, 2e11, 8e10, 7800);
    section->SetRayleighDamping(0);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, 5, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0));
    builder.GetLastBeamNodes().front()->SetFixed(true);
    builder.GetLastBeamNodes().back()->SetFixed(true);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    return assembly;
}

// Natural frequencies of an assembly, by increasing value, from a dense solve of K v = w^2 M v on the null space of the
// constraint Jacobian.
ChVectorDynamic<double> DenseFrequencies(std::shared_ptr<ChAssembly> assembly) {
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    Eigen::MatrixXd K_dense(K);
    Eigen::MatrixXd M_dense(M);
    if (Cq.rows() > 0) {
        Eigen::MatrixXd Cq_dense(Cq);
        Eigen::MatrixXd Z = Cq_dense.fullPivLu().kernel();
        K_dense = (Z.transpose() * K_dense * Z).eval();
        M_dense = (Z.transpose() * M_dense * Z).eval();
    }
    Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> dense_solver(K_dense, M_dense);
    return dense_solver.eigenvalues().cwiseSqrt() / CH_2PI;
}

template <typename EigsolverType>
void CheckSmallProblem() {
    // Twelve modes of the clamped beam, which has 24 coordinates: the iteration needs all or almost all of the space. The twelve
    // lowest modes must come back with the frequencies of a dense solve.
    ChSystemNSC sys;
    auto assembly = BuildClampedBeam(sys);
    ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
    ASSERT_EQ(freq_ref.size(), 24);

    ChModalAnalysisUndamped<EigsolverType> modal_solver(12);
    ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
    ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
    ChVectorDynamic<double> freq;
    ASSERT_EQ(modal_solver.Solve(*assembly, eigvects, eigvals, freq), 12);
    for (int i = 0; i < 12; i++)
        EXPECT_NEAR(freq(i), freq_ref(i), 1e-6 * freq_ref(i)) << "mode " << i;
}

TEST(ChModalAnalysisUndamped, small_problem_ChGeneralizedEigenSolverLanczos) {
    CheckSmallProblem<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, small_problem_ChGeneralizedEigenSolverKrylovSchur) {
    CheckSmallProblem<ChGeneralizedEigenSolverKrylovSchur>();
}

// A steel Euler beam along x (length 1, square section of width 0.01), clamped to the ground by num_links links, the first
// one at its first node and the second one at its last node or, if 'redundant', at the same node.
std::shared_ptr<ChAssembly> BuildBeamWithLinks(ChSystem& sys, int num_elements, int num_links, bool redundant = false) {
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.01, 0.01, 2e11, 8e10, 7800);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, num_elements, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0));
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    assembly->Add(ground);
    for (int i = 0; i < num_links; i++) {
        auto link = chrono_types::make_shared<ChLinkMateFix>();
        link->Initialize(i == 0 || redundant ? builder.GetLastBeamNodes().front() : builder.GetLastBeamNodes().back(), ground);
        assembly->Add(link);
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    return assembly;
}

template <typename EigsolverType>
void CheckSmallProblemWithConstraints() {
    // Steel Euler beams along x (length 1, square section of width 0.01) clamped to the ground by links at one or both ends.
    // With few elements, the constraints are a large part of the problem, and the mass matrix limits the size of the Krylov
    // subspace. Every number of modes must give the lowest ones, with the frequencies of a dense solve; a request of more
    // modes than the beam has must give all of them.
    for (int num_elements : {2, 3, 5, 8}) {
        for (int num_links : {1, 2}) {
            ChSystemNSC sys;
            auto assembly = BuildBeamWithLinks(sys, num_elements, num_links);
            ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
            const int num_modes = static_cast<int>(freq_ref.size());
            ASSERT_EQ(num_modes, 6 * (num_elements + 1 - num_links));
            for (int num_requested = 1; num_requested <= num_modes + 4; num_requested++) {
                SCOPED_TRACE(std::to_string(num_elements) + " elements, " + std::to_string(num_links) + " links, " + std::to_string(num_requested) + " modes requested");
                ChModalAnalysisUndamped<EigsolverType> modal_solver(num_requested);
                ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
                ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
                ChVectorDynamic<double> freq;
                int num_found = 0;
                EXPECT_NO_THROW(num_found = modal_solver.Solve(*assembly, eigvects, eigvals, freq));
                EXPECT_EQ(num_found, std::min(num_requested, num_modes));
                int num_wrong = 0;
                for (int i = 0; i < std::min(num_found, num_modes); i++)
                    if (!(std::abs(freq(i) - freq_ref(i)) <= 1e-6 * freq_ref(i)))
                        num_wrong++;
                EXPECT_EQ(num_wrong, 0);
            }
        }
    }
}

TEST(ChModalAnalysisUndamped, small_problem_with_constraints_ChGeneralizedEigenSolverLanczos) {
    CheckSmallProblemWithConstraints<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, small_problem_with_constraints_ChGeneralizedEigenSolverKrylovSchur) {
    CheckSmallProblemWithConstraints<ChGeneralizedEigenSolverKrylovSchur>();
}

TEST(ChModalAnalysisUndamped, unsymmetric_matrices_throw_ChGeneralizedEigenSolverLanczos) {
    // The Lanczos iteration is for symmetric matrices. With an unsymmetric stiffness matrix, the modes that it finds do not
    // satisfy the equations of the system, and the analysis must throw and name the cause.
    ChSystemNSC sys;
    auto assembly = BuildClampedBeam(sys);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    K.coeffRef(1, 5) += 0.5 * K.coeff(1, 1);  // forces due to a rotation, without the moments due to a displacement
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> modal_solver(6);
    ChMatrixDynamic<double> eigvects;
    ChVectorDynamic<double> eigvals;
    ChVectorDynamic<double> freq;
    try {
        modal_solver.Solve(K, M, Cq, eigvects, eigvals, freq);
        FAIL() << "No exception";
    } catch (const std::runtime_error& error) {
        EXPECT_NE(std::string(error.what()).find("symmetric"), std::string::npos) << error.what();
    }
}

template <typename EigsolverType>
void CheckSingleMode() {
    // A body of mass 2 on a prismatic joint, held by a bushing of stiffness 8: one mode, with the angular frequency 2. A
    // request of more modes must return this one only.
    ChSystemNSC sys;
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.Add(ground);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2);
    sys.Add(body);
    auto joint = chrono_types::make_shared<ChLinkMatePrismatic>();
    joint->Initialize(body, ground, ChFrame<>());
    sys.Add(joint);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    loads->Add(chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(body, ground, ChFrame<>(), ChVector3d(8, 8, 8), ChVector3d(0, 0, 0)));
    sys.Add(loads);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    for (int num_requested = 1; num_requested <= 8; num_requested++) {
        SCOPED_TRACE(std::to_string(num_requested) + " modes requested");
        ChModalAnalysisUndamped<EigsolverType> modal_solver(num_requested);
        ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
        ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
        ChVectorDynamic<double> freq;
        int num_found = 0;
        EXPECT_NO_THROW(num_found = modal_solver.Solve(sys.GetAssembly(), eigvects, eigvals, freq));
        ASSERT_EQ(num_found, 1);
        EXPECT_NEAR(CH_2PI * freq(0), 2, 1e-6);
    }
}

TEST(ChModalAnalysisUndamped, single_mode_ChGeneralizedEigenSolverLanczos) {
    CheckSingleMode<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, single_mode_ChGeneralizedEigenSolverKrylovSchur) {
    CheckSingleMode<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckIdenticalParts() {
    // Four identical steel Euler beams along x (5 elements, length 1, square section of width 0.02), each clamped at one
    // end: each torsional or axial frequency belongs to four modes and each bending frequency to eight. A Krylov method
    // finds further modes of the same frequency only through roundoff, and may stop before. For every number of modes,
    // around a base frequency of nearly zero or in the middle of the spectrum, the analysis must return the modes closest
    // to the base frequency, none missing.
    ChSystemNSC sys;
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.02, 0.02, 2e11, 8e10, 7800);
    for (int i = 0; i < 4; i++) {
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 5, ChVector3d(0, i, 0), ChVector3d(1, i, 0), ChVector3d(0, 1, 0));
        builder.GetLastBeamNodes().front()->SetFixed(true);
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
    ASSERT_EQ(freq_ref.size(), 120);
    EXPECT_NEAR(freq_ref(7), freq_ref(0), 1e-6 * freq_ref(0));  // first bending frequency, eight modes

    for (double base_freq : {1e-5, 1.1 * freq_ref(20)}) {
        // the frequencies of the dense solve, by increasing distance from the base frequency on the scale of the eigenvalues
        std::vector<double> closest(freq_ref.data(), freq_ref.data() + freq_ref.size());
        std::sort(closest.begin(), closest.end(), [base_freq](double a, double b) { return std::abs(a * a - base_freq * base_freq) < std::abs(b * b - base_freq * base_freq); });
        for (int num_modes = 1; num_modes <= 40; num_modes++) {
            SCOPED_TRACE(std::to_string(num_modes) + " modes around " + std::to_string(base_freq));
            std::vector<double> expected(closest.begin(), closest.begin() + num_modes);
            std::sort(expected.begin(), expected.end());
            ChModalAnalysisUndamped<EigsolverType> modal_solver(num_modes, base_freq);
            ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
            ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
            ChVectorDynamic<double> freq;
            ASSERT_EQ(modal_solver.Solve(*assembly, eigvects, eigvals, freq), num_modes);
            int num_wrong = 0;
            for (int i = 0; i < num_modes; i++)
                if (!(std::abs(freq(i) - expected[i]) <= 1e-5 * expected[i]))
                    num_wrong++;
            EXPECT_EQ(num_wrong, 0);
            EXPECT_EQ(NumIndependentModes(eigvects), num_modes);
        }
    }
}

TEST(ChModalAnalysisUndamped, identical_parts_ChGeneralizedEigenSolverLanczos) {
    CheckIdenticalParts<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, identical_parts_ChGeneralizedEigenSolverKrylovSchur) {
    CheckIdenticalParts<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckHighFrequencies() {
    // A steel Euler beam of microscopic size (10 elements, length 1e-4, section of widths 2e-6 and 3e-6), clamped at one
    // end: the lowest frequency is above 1e5 and the eigenvalues are 1e12 and more. The analysis must not depend on the
    // magnitude of the eigenvalues, and thus on the units: for every number of modes, it must give the lowest ones.
    ChSystemNSC sys;
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(2e-6, 3e-6, 2e11, 8e10, 7800);
    section->SetArtificialJyyJzzFactor(1e-8 / 500);  // a squared length: the default is for a beam of length 1
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, 10, ChVector3d(0, 0, 0), ChVector3d(1e-4, 0, 0), ChVector3d(0, 1, 0));
    builder.GetLastBeamNodes().front()->SetFixed(true);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);

    ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
    ASSERT_EQ(freq_ref.size(), 60);
    EXPECT_GT(freq_ref(0), 1e5);
    for (int num_modes = 1; num_modes <= 20; num_modes++) {
        SCOPED_TRACE(std::to_string(num_modes) + " modes requested");
        ChModalAnalysisUndamped<EigsolverType> modal_solver(num_modes);
        ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
        ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
        ChVectorDynamic<double> freq;
        int num_found = 0;
        EXPECT_NO_THROW(num_found = modal_solver.Solve(*assembly, eigvects, eigvals, freq));
        ASSERT_EQ(num_found, num_modes);
        int num_wrong = 0;
        for (int i = 0; i < num_modes; i++)
            if (!(std::abs(freq(i) - freq_ref(i)) <= 1e-6 * freq_ref(i)))
                num_wrong++;
        EXPECT_EQ(num_wrong, 0);
    }
}

TEST(ChModalAnalysisUndamped, high_frequencies_ChGeneralizedEigenSolverLanczos) {
    CheckHighFrequencies<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, high_frequencies_ChGeneralizedEigenSolverKrylovSchur) {
    CheckHighFrequencies<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckFreeBeamOrientations() {
    // The natural frequencies of a free beam do not depend on its orientation, but the rounding errors do. They can split a
    // repeated eigenvalue, such as zero for the six rigid-body modes, into conjugate complex pairs; the two eigenvectors of
    // such a pair are two modes. In every orientation, also at base frequencies well below the first elastic frequency, the
    // analysis must return the six rigid-body modes and the lowest elastic modes, with the frequencies of a dense solve.
    for (double wz : {0.02, 0.03}) {
        for (int k = 0; k < 10; k++) {
            ChSystemNSC sys;
            auto assembly = BuildFreeBeam(sys, 0.02, wz, QuatFromAngleZ(0.3 + 0.7 * k) * QuatFromAngleY(0.2 + 0.4 * k) * QuatFromAngleX(0.5 * k));
            ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
            for (double ratio : {0.02, 0.1}) {
                SCOPED_TRACE("section width " + std::to_string(wz) + ", orientation " + std::to_string(k) + ", base frequency " + std::to_string(ratio) +
                             " of the first elastic one");
                ChModalAnalysisUndamped<EigsolverType> modal_solver(12, ratio * freq_ref(6));
                ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
                ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
                ChVectorDynamic<double> freq;
                ASSERT_EQ(modal_solver.Solve(*assembly, eigvects, eigvals, freq), 12);
                int num_rigid = 0;
                for (int i = 0; i < 12; i++)
                    if (freq(i) < 1e-3 * freq_ref(6))
                        num_rigid++;
                EXPECT_EQ(num_rigid, 6);
                int num_wrong = 0;
                for (int i = 6; i < 12; i++)
                    if (!(std::abs(freq(i) - freq_ref(i)) <= 1e-6 * freq_ref(i)))
                        num_wrong++;
                EXPECT_EQ(num_wrong, 0);
                EXPECT_EQ(NumIndependentModes(eigvects), 12);
            }
        }
    }
}

TEST(ChModalAnalysisUndamped, free_beam_orientations_ChGeneralizedEigenSolverLanczos) {
    CheckFreeBeamOrientations<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, free_beam_orientations_ChGeneralizedEigenSolverKrylovSchur) {
    CheckFreeBeamOrientations<ChGeneralizedEigenSolverKrylovSchur>();
}

// Four rigid bodies and a free beam without connections, except for a revolute joint between two of the bodies: 25 rigid-body
// modes.
std::shared_ptr<ChAssembly> BuildFreeParts(ChSystem& sys) {
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (int i = 0; i < 4; i++) {
        auto body = chrono_types::make_shared<ChBodyEasyBox>(1, 0.5, 0.2, 1000);
        body->SetPos(ChVector3d(2 * i, 1, 0.3 * i));
        body->SetRot(QuatFromAngleZ(0.5 * i) * QuatFromAngleX(0.3 * i));
        assembly->Add(body);
        bodies.push_back(body);
    }
    auto joint = chrono_types::make_shared<ChLinkMateRevolute>();
    joint->Initialize(bodies[0], bodies[1], ChFrame<>(ChVector3d(1, 1, 0.15), QuatFromAngleX(0.4)));
    assembly->Add(joint);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.02, 0.03, 2e11, 8e10, 7800);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, 10, ChVector3d(0, 0, 0), ChVector3d(0.9, 0.3, 0.3), ChVector3d(0, 1, 0));
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    return assembly;
}

// Two free steel Euler beams (6 and 4 elements) at an angle, joined at their ends by two equal links: 12 constraints, 6 of them
// redundant.
std::shared_ptr<ChAssembly> BuildJoinedBeams(ChSystem& sys) {
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.02, 0.03, 2e11, 8e10, 7800);
    ChBuilderBeamEuler builder_A;
    builder_A.BuildBeam(mesh, section, 6, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0));
    ChBuilderBeamEuler builder_B;
    builder_B.BuildBeam(mesh, section, 4, ChVector3d(1, 0, 0), ChVector3d(1, 0.5, 0.2), ChVector3d(1, 0, 0));
    for (int i = 0; i < 2; i++) {
        auto link = chrono_types::make_shared<ChLinkMateFix>();
        link->Initialize(builder_A.GetLastBeamNodes().back(), builder_B.GetLastBeamNodes().front());
        assembly->Add(link);
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    return assembly;
}

// ---- Undamped analysis at any base frequency ----

// Solve an undamped analysis given by its matrices, and check its modes against the frequencies of all modes of the system,
// zero for the rigid-body modes: they must be the closest ones to the base frequency on the scale of the eigenvalues,
// -(2 pi f)^2 (all of them if the system has fewer), each of them once and with independent mode shapes.
template <typename EigsolverType>
void CheckUndampedAnalysis(const ChModalAnalysisUndamped<EigsolverType>& modal_solver,
                           const ChSparseMatrix& K,
                           const ChSparseMatrix& M,
                           const ChSparseMatrix& Cq,
                           std::vector<double> all_freq) {
    ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
    ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
    ChVectorDynamic<double> freq;
    int num_modes = -1;
    try {
        num_modes = modal_solver.Solve(K, M, Cq, eigvects, eigvals, freq);
    } catch (const std::exception& error) {
        ADD_FAILURE() << "exception: " << error.what();
        return;
    }
    const int num_requested = modal_solver.GetFrequencySpans()[0].num_modes;
    const double base_freq = modal_solver.GetFrequencySpans()[0].freq;
    ASSERT_EQ(num_modes, std::min(num_requested, static_cast<int>(all_freq.size())));
    ASSERT_EQ(eigvals.size(), num_modes);
    ASSERT_EQ(eigvects.cols(), num_modes);
    ASSERT_EQ(freq.size(), num_modes);
    auto distance = [base_freq](double f) { return std::abs(f * f - base_freq * base_freq); };
    auto closer = [distance](double a, double b) { return distance(a) < distance(b); };
    std::vector<double> found(freq.data(), freq.data() + freq.size());
    std::sort(found.begin(), found.end(), closer);
    std::sort(all_freq.begin(), all_freq.end(), closer);
    std::vector<double> remaining = all_freq;
    int num_wrong = 0;
    for (int i = 0; i < num_modes; i++) {
        const double tol = 3e-6 * (std::pow(all_freq[i], 2) + std::pow(base_freq, 2));
        auto closest = std::min_element(remaining.begin(), remaining.end(), [&](double a, double b) { return std::abs(a - found[i]) < std::abs(b - found[i]); });
        if (!(std::abs(std::pow(*closest, 2) - std::pow(found[i], 2)) <= tol) || !(std::abs(distance(found[i]) - distance(all_freq[i])) <= tol) || (*closest == 0 && found[i] != 0))
            num_wrong++;
        remaining.erase(closest);
    }
    EXPECT_EQ(num_wrong, 0);
    if (num_modes > 0)
        EXPECT_EQ(NumIndependentModes(eigvects), num_modes);
}

// Frequencies of all modes of an assembly from a dense solve, zero for the num_rigid rigid-body modes.
std::vector<double> AllFrequencies(std::shared_ptr<ChAssembly> assembly, int num_rigid) {
    const ChVectorDynamic<double> freq = DenseFrequencies(assembly);
    std::vector<double> all_freq(freq.data(), freq.data() + freq.size());
    std::fill(all_freq.begin(), all_freq.begin() + num_rigid, 0.0);
    return all_freq;
}

template <typename EigsolverType>
void CheckAnyBaseFrequency() {
    // The base frequency may have any value, also where the matrix of the eigenvalue problem is singular or nearly so: at zero
    // and close to it for a free structure, such as at the default of the analysis, and at the natural frequencies.
    for (bool free : {true, false}) {
        ChSystemNSC sys;
        auto assembly = free ? BuildFreeBeam(sys, 0.02, 0.02, QuatFromAngleZ(0.3) * QuatFromAngleY(0.2)) : BuildClampedBeam(sys);
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        const int num_rigid = free ? 6 : 0;
        const std::vector<double> all_freq = AllFrequencies(assembly, num_rigid);
        for (int num_modes : {1, 5, 10}) {
            SCOPED_TRACE((free ? "free beam, " : "clamped beam, ") + std::to_string(num_modes) + " modes");
            CheckUndampedAnalysis(ChModalAnalysisUndamped<EigsolverType>(num_modes), K, M, Cq, all_freq);
            for (int at : {0, 1, 3, 7}) {  // at and next to an elastic mode, and far below and above it
                for (double ratio : {0.0, 1e-9, 1e-6, 1e-4, 1e-2, 0.7, 1.0, 1 + 1e-12, 1 + 1e-9, 1 + 1e-6, 1.1}) {
                    SCOPED_TRACE("base frequency " + std::to_string(ratio) + " of that of elastic mode " + std::to_string(at));
                    CheckUndampedAnalysis(ChModalAnalysisUndamped<EigsolverType>(num_modes, ratio * all_freq[num_rigid + at]), K, M, Cq, all_freq);
                }
            }
        }
    }
}

TEST(ChModalAnalysisUndamped, any_base_frequency_ChGeneralizedEigenSolverLanczos) {
    CheckAnyBaseFrequency<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, any_base_frequency_ChGeneralizedEigenSolverKrylovSchur) {
    CheckAnyBaseFrequency<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckManyRigidBodyModes() {
    // All 25 rigid-body modes of a system of free parts must be found, and the elastic modes of the beam among them; and so
    // must the 19 modes of its four bodies alone, which have no stiffness.
    ChSystemNSC sys;
    auto assembly = BuildFreeParts(sys);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const std::vector<double> all_freq = AllFrequencies(assembly, 25);
    for (double ratio : {0.0, 0.1, 0.6, 0.9, 1.5}) {
        for (int num_modes : {10, 25, 30, 45}) {
            SCOPED_TRACE("base frequency " + std::to_string(ratio) + " of the first elastic one, " + std::to_string(num_modes) + " modes");
            CheckUndampedAnalysis(ChModalAnalysisUndamped<EigsolverType>(num_modes, ratio * all_freq[25]), K, M, Cq, all_freq);
        }
    }
    ChSparseMatrix K_bodies(24, 24);
    const ChSparseMatrix M_bodies = M.topLeftCorner(24, 24);
    const ChSparseMatrix Cq_bodies = Cq.leftCols(24);
    for (double base_freq : {0.0, 1.0}) {
        for (int num_modes : {5, 19, 40}) {
            SCOPED_TRACE("no stiffness, base frequency " + std::to_string(base_freq) + ", " + std::to_string(num_modes) + " modes");
            CheckUndampedAnalysis(ChModalAnalysisUndamped<EigsolverType>(num_modes, base_freq), K_bodies, M_bodies, Cq_bodies, std::vector<double>(19, 0.0));
        }
    }
}

TEST(ChModalAnalysisUndamped, many_rigid_body_modes_ChGeneralizedEigenSolverLanczos) {
    CheckManyRigidBodyModes<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, many_rigid_body_modes_ChGeneralizedEigenSolverKrylovSchur) {
    CheckManyRigidBodyModes<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckAllModes() {
    // A request of as many modes as the system has coordinates, or more, must return all of them: of a free beam (66
    // coordinates), of a clamped one (24), and of a clamped one whose rotations about the transverse axes have no mass, so that
    // it has 16 modes only.
    for (int model = 0; model < 3; model++) {
        ChSystemNSC sys;
        auto assembly = model == 0 ? BuildFreeBeam(sys, 0.02, 0.03) : BuildClampedBeam(sys);
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        const int num_rigid = model == 0 ? 6 : 0;
        std::vector<double> all_freq = AllFrequencies(assembly, num_rigid);
        if (model == 2) {
            for (int i = 0; i < M.rows(); i++) {
                if (i % 6 > 3)
                    M.coeffRef(i, i) = 0;
            }
            // K*v = w^2*M*v, with the massless coordinates eliminated: M*v = t*K*v with t = 1 / w^2
            const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> dense(Eigen::MatrixXd(M), Eigen::MatrixXd(K), Eigen::EigenvaluesOnly);
            all_freq.clear();
            for (int i = 23; i >= 8; i--)
                all_freq.push_back(1 / std::sqrt(dense.eigenvalues()(i)) / CH_2PI);
        }
        const int num_all = static_cast<int>(all_freq.size());
        for (int num_modes : {num_all - num_rigid - 1, num_all - 1, num_all, num_all + 5}) {
            for (double base_freq : {0.0, 1.5 * all_freq[num_rigid]}) {
                SCOPED_TRACE("model " + std::to_string(model) + ", " + std::to_string(num_modes) + " modes around " + std::to_string(base_freq));
                CheckUndampedAnalysis(ChModalAnalysisUndamped<EigsolverType>(num_modes, base_freq), K, M, Cq, all_freq);
            }
        }
    }
}

TEST(ChModalAnalysisUndamped, all_modes_ChGeneralizedEigenSolverLanczos) {
    CheckAllModes<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, all_modes_ChGeneralizedEigenSolverKrylovSchur) {
    CheckAllModes<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckTimeUnits() {
    // Other units of time change the magnitude of the stiffness matrix, and the frequencies: the modes found must be the same.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02, QuatFromAngleZ(0.3) * QuatFromAngleY(0.2));
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const std::vector<double> all_freq = AllFrequencies(assembly, 6);
    for (double unit : {1e-6, 1e-3, 1.0, 1e3, 1e6}) {
        const ChSparseMatrix K_unit = K * (unit * unit);
        std::vector<double> all_freq_unit;
        for (double f : all_freq)
            all_freq_unit.push_back(f * unit);
        for (double ratio : {0.0, 0.1, 1.2}) {
            for (int num_modes : {8, 14}) {
                SCOPED_TRACE("time unit " + std::to_string(unit) + ", base frequency " + std::to_string(ratio) + " of the first elastic one, " + std::to_string(num_modes) +
                             " modes");
                CheckUndampedAnalysis(ChModalAnalysisUndamped<EigsolverType>(num_modes, ratio * all_freq_unit[6]), K_unit, M, Cq, all_freq_unit);
            }
        }
    }
}

TEST(ChModalAnalysisUndamped, time_units_ChGeneralizedEigenSolverLanczos) {
    CheckTimeUnits<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, time_units_ChGeneralizedEigenSolverKrylovSchur) {
    CheckTimeUnits<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckOverlappingRequests() {
    // Around zero, seven modes of the free beam with a square section are its six rigid-body modes and one of the two bending
    // modes of the first frequency (about 97). Around 180, the closest four modes are both modes of the first two bending
    // frequencies. Together, these are ten modes, and each must be returned once, by increasing frequency.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02);
    const std::vector<double> all_freq = AllFrequencies(assembly, 6);
    for (bool reverse : {false, true}) {
        std::vector<ChModalAnalysis::ChFreqSpan> spans = {{7, 0.0}, {4, 180.0}};
        if (reverse)
            std::swap(spans[0], spans[1]);
        ChModalAnalysisUndamped<EigsolverType> modal_solver(spans);
        ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
        ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
        ChVectorDynamic<double> freq;
        int num_modes = 0;
        EXPECT_NO_THROW(num_modes = modal_solver.Solve(*assembly, eigvects, eigvals, freq));
        ASSERT_EQ(num_modes, 10);
        for (int i = 0; i < 10; i++)
            EXPECT_NEAR(freq(i), all_freq[i], 1e-6 * all_freq[i]) << "mode " << i;
        EXPECT_EQ(NumIndependentModes(eigvects), 10);
    }
}

TEST(ChModalAnalysisUndamped, overlapping_requests_ChGeneralizedEigenSolverLanczos) {
    CheckOverlappingRequests<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, overlapping_requests_ChGeneralizedEigenSolverKrylovSchur) {
    CheckOverlappingRequests<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckMultipliers() {
    // The complete eigenvectors [u; mu] of the modes of two free beams joined by a link, with the redundant constraints of a
    // second link, must satisfy the equations (K + lambda*M)*u + Cq'*mu = 0 and Cq*u = 0, for low and high base frequencies,
    // whether the constraints are scaled or not.
    ChSystemNSC sys;
    auto assembly = BuildJoinedBeams(sys);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const int n = static_cast<int>(K.rows());
    const int m = static_cast<int>(Cq.rows());
    const double f1 = DenseFrequencies(assembly)(6);
    for (double base_freq : {1e-5, 1.2 * f1}) {
        for (bool scale : {true, false}) {
            SCOPED_TRACE("base frequency " + std::to_string(base_freq) + (scale ? ", constraints scaled" : ""));
            ChModalAnalysisUndamped<EigsolverType> modal_solver(14, base_freq, scale);
            modal_solver.SetClipPositionCoords(false);
            ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
            ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
            ChVectorDynamic<double> freq;
            int num_modes = 0;
            EXPECT_NO_THROW(num_modes = modal_solver.Solve(K, M, Cq, eigvects, eigvals, freq));
            ASSERT_EQ(num_modes, 14);
            ASSERT_EQ(eigvects.rows(), n + m);
            for (int i = 0; i < num_modes; i++) {
                SCOPED_TRACE("mode " + std::to_string(i));
                const ChVectorDynamic<typename EigsolverType::ScalarType> u = eigvects.col(i).head(n);
                const ChVectorDynamic<typename EigsolverType::ScalarType> mu = eigvects.col(i).tail(m);
                EXPECT_LT((Cq * u).norm(), 1e-9 * u.norm());
                EXPECT_LT((K * u + eigvals(i) * (M * u) + Cq.transpose() * mu).norm(), 1e-6 * K.norm() * u.norm());
            }
        }
    }
}

TEST(ChModalAnalysisUndamped, multipliers_ChGeneralizedEigenSolverLanczos) {
    CheckMultipliers<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, multipliers_ChGeneralizedEigenSolverKrylovSchur) {
    CheckMultipliers<ChGeneralizedEigenSolverKrylovSchur>();
}

template <typename EigsolverType>
void CheckNoMotion() {
    // Neither a system without moving parts nor a body fixed to the ground by a link has modes.
    ChSystemNSC sys;
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.Add(ground);
    ChModalAnalysisUndamped<EigsolverType> modal_solver(5, 1.0);
    ChMatrixDynamic<typename EigsolverType::ScalarType> eigvects;
    ChVectorDynamic<typename EigsolverType::ScalarType> eigvals;
    ChVectorDynamic<double> freq;
    for (bool with_body : {false, true}) {
        if (with_body) {
            auto body = chrono_types::make_shared<ChBody>();
            sys.Add(body);
            auto link = chrono_types::make_shared<ChLinkMateFix>();
            link->Initialize(body, ground);
            sys.Add(link);
        }
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL);
        EXPECT_EQ(modal_solver.Solve(sys.GetAssembly(), eigvects, eigvals, freq), 0);
        EXPECT_EQ(eigvals.size(), 0);
        EXPECT_EQ(freq.size(), 0);
    }
}

TEST(ChModalAnalysisUndamped, no_motion_ChGeneralizedEigenSolverLanczos) {
    CheckNoMotion<ChGeneralizedEigenSolverLanczos>();
}

TEST(ChModalAnalysisUndamped, no_motion_ChGeneralizedEigenSolverKrylovSchur) {
    CheckNoMotion<ChGeneralizedEigenSolverKrylovSchur>();
}

TEST(ChModalAnalysisUndamped, real_mode_shapes_ChGeneralizedEigenSolverKrylovSchur) {
    // The modes of real eigenvalues have real shapes. The Krylov-Schur iteration finds complex multiples of them and, for a
    // repeated frequency, complex combinations, whose real parts may be nearly parallel. The analysis must return real shapes,
    // orthogonal in the mass matrix: here for the system of free parts with its 25 rigid-body modes, and for a beam with a
    // square section, whose bending frequencies belong to two modes each.
    for (bool parts : {true, false}) {
        ChSystemNSC sys;
        auto assembly = parts ? BuildFreeParts(sys) : BuildFreeBeam(sys, 0.02, 0.02, QuatFromAngleZ(0.3) * QuatFromAngleY(0.2));
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        for (double base_freq : {0.0, 120.0}) {
            SCOPED_TRACE((parts ? "free parts" : "beam") + std::string(", base frequency ") + std::to_string(base_freq));
            ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_solver(parts ? 35 : 20, base_freq);
            ChMatrixDynamic<std::complex<double>> eigvects;
            ChVectorDynamic<std::complex<double>> eigvals;
            ChVectorDynamic<double> freq;
            EXPECT_NO_THROW(modal_solver.Solve(K, M, Cq, eigvects, eigvals, freq));
            ASSERT_EQ(eigvects.cols(), parts ? 35 : 20);
            EXPECT_EQ(eigvects.imag().cwiseAbs().maxCoeff(), 0);
            EXPECT_EQ(eigvals.imag().cwiseAbs().maxCoeff(), 0);
            ChMatrixDynamic<double> shapes = eigvects.real();
            for (int i = 0; i < shapes.cols(); i++)
                shapes.col(i) /= std::sqrt(shapes.col(i).dot(M * shapes.col(i)));
            const ChMatrixDynamic<double> modal_mass = shapes.transpose() * (M * shapes);
            EXPECT_LT((modal_mass - ChMatrixDynamic<double>::Identity(shapes.cols(), shapes.cols())).cwiseAbs().maxCoeff(), 1e-5);
        }
    }
}

TEST(ChModalAnalysisUndamped, complex_pairs_ChGeneralizedEigenSolverKrylovSchur) {
    // Masses on springs with w^2 = 10, 11, ..., 27, and two more that unsymmetric forces couple: w^2 = 2 +- d i, as in a system
    // close to flutter. The conjugate pair is one mode, represented by its eigenvalue -w^2 with positive imaginary part; but if d
    // is as small as an error of the solver, it stands for two modes of equal frequency.
    const int n = 20;
    for (double d : {1.0, 1e-2, 1e-5}) {
        ChSparseMatrix K(n, n);
        ChSparseMatrix M(n, n);
        for (int i = 0; i < n; i++) {
            K.insert(i, i) = i < 2 ? 2 : 8 + i;
            M.insert(i, i) = 1;
        }
        K.insert(0, 1) = d;
        K.insert(1, 0) = -d;
        K.makeCompressed();
        M.makeCompressed();
        for (double w : {0.0, 1.2, 1.8}) {
            SCOPED_TRACE("imaginary part " + std::to_string(d) + ", base angular frequency " + std::to_string(w));
            ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal_solver(3, w / CH_2PI);
            ChMatrixDynamic<std::complex<double>> eigvects;
            ChVectorDynamic<std::complex<double>> eigvals;
            ChVectorDynamic<double> freq;
            ASSERT_EQ(modal_solver.Solve(K, M, ChSparseMatrix(0, n), eigvects, eigvals, freq), 3);
            const int num_pair = d > 1e-3 ? 1 : 2;
            EXPECT_LT(std::abs(eigvals(0) - std::complex<double>(-2, num_pair == 1 ? d : 0)), 2e-5);
            if (num_pair == 2)
                EXPECT_LT(std::abs(eigvals(1) + 2.0), 2e-5);
            for (int i = num_pair; i < 3; i++)
                EXPECT_LT(std::abs(eigvals(i) + (10.0 + i - num_pair)), 1e-5);
            EXPECT_EQ(NumIndependentModes(eigvects), 3);
        }
    }
}

// An eigenvalue solver of a user, which only solves the generalized eigenvalue problem.
class UserEigenSolver : public ChGeneralizedEigenSolverSym {
  public:
    virtual int Solve(const ChSparseMatrix& A, const ChSparseMatrix& B, ChMatrixDynamic<double>& eigvects, ChVectorDynamic<double>& eigvals, int num_modes, double shift)
        const override {
        ChGeneralizedEigenSolverLanczos solver;
        return solver.Solve(A, B, eigvects, eigvals, num_modes, shift);
    }
};

TEST(ChModalAnalysisUndamped, user_defined_eigenvalue_solver) {
    // An eigenvalue solver that does not know about modes must work in an undamped analysis, here of a beam clamped by a link.
    ChSystemNSC sys;
    auto assembly = BuildBeamWithLinks(sys, 6, 1);
    const std::vector<double> all_freq = AllFrequencies(assembly, 0);
    for (bool clip : {true, false}) {
        ChModalAnalysisUndamped<UserEigenSolver> modal_solver(8);
        modal_solver.SetClipPositionCoords(clip);
        ChMatrixDynamic<double> eigvects;
        ChVectorDynamic<double> eigvals;
        ChVectorDynamic<double> freq;
        ASSERT_EQ(modal_solver.Solve(*assembly, eigvects, eigvals, freq), 8);
        EXPECT_EQ(eigvects.rows(), clip ? 42 : 48);
        for (int i = 0; i < 8; i++)
            EXPECT_NEAR(freq(i), all_freq[i], 1e-6 * all_freq[i]) << "mode " << i;
    }
}

TEST(ChModalAnalysisUndamped, failed_solve_keeps_the_solver_settings) {
    // A solve that throws must leave the eigenvalue solver as it was, here sorting the modes by increasing frequency. The
    // Lanczos solver throws for an unsymmetric stiffness matrix. After that, two requests with the higher frequencies first must
    // still return the ten modes of the free beam sorted.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    auto solver = chrono_types::make_shared<ChGeneralizedEigenSolverLanczos>();
    ChMatrixDynamic<double> eigvects;
    ChVectorDynamic<double> eigvals;
    ChVectorDynamic<double> freq;

    ChSparseMatrix K_unsymmetric = K;
    K_unsymmetric.coeffRef(1, 5) += 0.5 * K.coeff(1, 1);
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> failing_solver(10, 1.0, true, true, solver);
    testing::internal::CaptureStdout();
    EXPECT_THROW(failing_solver.Solve(K_unsymmetric, M, Cq, eigvects, eigvals, freq), std::runtime_error);
    testing::internal::GetCapturedStdout();

    // four modes around 300 (the two pairs of bending modes) and six around 1 (the rigid-body modes)
    std::vector<ChModalAnalysis::ChFreqSpan> spans = {{4, 300.0}, {6, 1.0}};
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos> modal_solver(spans, true, false, solver);
    testing::internal::CaptureStdout();
    int num_modes = modal_solver.Solve(K, M, Cq, eigvects, eigvals, freq);
    EXPECT_EQ(testing::internal::GetCapturedStdout(), "");
    ASSERT_EQ(num_modes, 10);
    for (int i = 1; i < num_modes; i++)
        EXPECT_LE(freq(i - 1), freq(i)) << "modes " << i - 1 << " and " << i << " out of order";
}

TEST(ChModalAnalysis, verbose) {
    // The 'verbose' argument of an analysis switches the diagnostic output of its eigenvalue solver on, for this analysis only.
    ChSystemNSC sys;
    auto assembly = BuildClampedBeam(sys);
    auto lanczos = chrono_types::make_shared<ChGeneralizedEigenSolverLanczos>();
    auto krylov_schur = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
    ChMatrixDynamic<double> eigvects;
    ChVectorDynamic<double> eigvals;
    ChMatrixDynamic<std::complex<double>> eigvects_complex;
    ChVectorDynamic<std::complex<double>> eigvals_complex;
    ChVectorDynamic<double> freq;
    ChVectorDynamic<double> damping_ratios;
    for (bool verbose : {true, false}) {
        testing::internal::CaptureStdout();
        ChModalAnalysisUndamped<ChGeneralizedEigenSolverLanczos>(5, 0.0, true, verbose, lanczos).Solve(*assembly, eigvects, eigvals, freq);
        EXPECT_EQ(testing::internal::GetCapturedStdout().empty(), !verbose);
        testing::internal::CaptureStdout();
        ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur>(5, 0.0, true, verbose, krylov_schur).Solve(*assembly, eigvects_complex, eigvals_complex, freq);
        EXPECT_EQ(testing::internal::GetCapturedStdout().empty(), !verbose);
        testing::internal::CaptureStdout();
        ChModalAnalysisDamped(5, 0.0, true, verbose, krylov_schur).Solve(*assembly, eigvects_complex, eigvals_complex, freq, damping_ratios);
        EXPECT_EQ(testing::internal::GetCapturedStdout().empty(), !verbose);
    }
}

// ---- Damped analysis ----

// Eigenvalues of all modes of a damped system, one for each conjugate pair, from a dense solve in the modal coordinates of
// the system without damping and on the null space of the constraint Jacobian. The first num_rigid ones, zero, are those of
// the rigid-body modes.
std::vector<std::complex<double>> DenseDampedModes(const ChSparseMatrix& K, const ChSparseMatrix& R, const ChSparseMatrix& M, const ChSparseMatrix& Cq, int num_rigid) {
    Eigen::MatrixXd Z = Eigen::MatrixXd::Identity(K.rows(), K.rows());
    if (Cq.rows() > 0)
        Z = Eigen::MatrixXd(Cq).fullPivLu().kernel();
    Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> undamped(Z.transpose() * (K * Z), Z.transpose() * (M * Z));
    const Eigen::MatrixXd V = Z * undamped.eigenvectors();
    const int n = static_cast<int>(V.cols());

    // first-order form for the modal coordinates q, with the states [s*q; q'], where s is the frequency of each mode
    const double w1 = std::sqrt(undamped.eigenvalues()(num_rigid));
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(2 * n, 2 * n);
    for (int i = 0; i < n; i++) {
        const double w = i < num_rigid ? 0 : std::sqrt(undamped.eigenvalues()(i));
        const double s = std::max(w, 0.1 * w1);
        A(i, n + i) = s;
        A(n + i, i) = -w * w / s;
    }
    A.bottomRightCorner(n, n) = -V.transpose() * (R * V);
    const Eigen::VectorXcd eigvals = Eigen::EigenSolver<Eigen::MatrixXd>(A, false).eigenvalues();

    // rounding errors can split a repeated real eigenvalue into a conjugate pair; both members are then modes
    std::vector<std::complex<double>> modes(num_rigid, 0.0);
    for (int i = 0; i < eigvals.size(); i++) {
        if (std::abs(eigvals(i)) > 1e-5 * w1 && eigvals(i).imag() > -1e-7 * w1)
            modes.push_back(eigvals(i));
    }
    return modes;
}

// Check the eigenvalues found by a damped analysis around a base frequency against those of all modes of the system: they
// must be the num_requested ones closest to the base frequency (all of them if the system has fewer), each of them once.
void CheckClosestModes(const ChVectorDynamic<std::complex<double>>& eigvals, std::vector<std::complex<double>> all_modes, int num_requested, double base_freq) {
    const std::complex<double> base(0, CH_2PI * base_freq);
    auto closer = [base](std::complex<double> a, std::complex<double> b) { return std::abs(a - base) < std::abs(b - base); };
    std::vector<std::complex<double>> found(eigvals.data(), eigvals.data() + eigvals.size());
    std::sort(found.begin(), found.end(), closer);
    std::sort(all_modes.begin(), all_modes.end(), closer);
    ASSERT_EQ(found.size(), std::min<size_t>(num_requested, all_modes.size()));
    std::vector<std::complex<double>> remaining = all_modes;
    int num_wrong = 0;
    for (size_t i = 0; i < found.size(); i++) {
        const double tol = 3e-6 * (std::abs(all_modes[i]) + std::abs(all_modes[i] - base));
        auto closest =
            std::min_element(remaining.begin(), remaining.end(), [&](std::complex<double> a, std::complex<double> b) { return std::abs(a - found[i]) < std::abs(b - found[i]); });
        if (!(std::abs(*closest - found[i]) <= tol) || !(std::abs(std::abs(found[i] - base) - std::abs(all_modes[i] - base)) <= tol))
            num_wrong++;
        remaining.erase(closest);
    }
    EXPECT_EQ(num_wrong, 0);
}

// Solve a damped analysis given by its matrices, and check its modes against those of a dense solve.
void CheckDampedAnalysis(const ChModalAnalysisDamped& modal_solver,
                         const ChSparseMatrix& K,
                         const ChSparseMatrix& R,
                         const ChSparseMatrix& M,
                         const ChSparseMatrix& Cq,
                         const std::vector<std::complex<double>>& all_modes) {
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    ChVectorDynamic<double> freq;
    ChVectorDynamic<double> damping_ratios;
    int num_modes = -1;
    try {
        num_modes = modal_solver.Solve(K, R, M, Cq, eigvects, eigvals, freq, damping_ratios);
    } catch (const std::exception& error) {
        ADD_FAILURE() << "exception: " << error.what();
        return;
    }
    ASSERT_EQ(eigvals.size(), num_modes);
    ASSERT_EQ(eigvects.cols(), num_modes);
    ASSERT_EQ(freq.size(), num_modes);
    ASSERT_EQ(damping_ratios.size(), num_modes);
    CheckClosestModes(eigvals, all_modes, modal_solver.GetFrequencySpans()[0].num_modes, modal_solver.GetFrequencySpans()[0].freq);
    for (int i = 0; i < num_modes; i++) {
        EXPECT_DOUBLE_EQ(freq(i), std::abs(eigvals(i)) / CH_2PI);
        EXPECT_NEAR(damping_ratios(i) * std::abs(eigvals(i)), -eigvals(i).real(), 1e-12 * std::abs(eigvals(i)));
        EXPECT_LE(damping_ratios(i), 1.0 + 1e-12);
        EXPECT_NEAR(eigvects.col(i).norm(), 1, 1e-12);
    }
}

// Kinds of damping for a system whose first elastic angular frequency is w1: none, proportional to the stiffness, also
// proportional to the mass (so that rigid-body motion is damped), and dampers between four coordinates and the ground.
const int num_damping_kinds = 4;
ChSparseMatrix DampingMatrix(int kind, const ChSparseMatrix& K, const ChSparseMatrix& M, double w1) {
    const int n = static_cast<int>(K.rows());
    ChSparseMatrix R(n, n);
    if (kind == 1)
        R = K * (0.04 / w1);
    if (kind == 2)
        R = K * (0.02 / w1) + M * (0.02 * w1);
    if (kind == 3) {
        for (int i = 0; i < 4; i++)
            R.insert((i * n) / 4 + i % 3, (i * n) / 4 + i % 3) = 0.3 * (i + 1) * w1 * M.diagonal().sum() / n;
        R.makeCompressed();
    }
    return R;
}

TEST(ChModalAnalysisDamped, free_structures) {
    // Zero is a repeated eigenvalue of a free structure, and a defective one if the damping does not resist rigid-body motion:
    // the worst case for a Krylov method. In every orientation, with every kind of damping, the analysis of a free beam must
    // return the modes closest to the base frequency. Among them are the six rigid-body modes and, for a square section, both
    // modes of a bending frequency.
    for (double wz : {0.02, 0.03}) {
        for (int k = 0; k < 3; k++) {
            ChSystemNSC sys;
            auto assembly = BuildFreeBeam(sys, 0.02, wz, QuatFromAngleZ(0.3 + 0.7 * k) * QuatFromAngleY(0.2 + 0.4 * k) * QuatFromAngleX(0.5 * k));
            ChSparseMatrix K, R, M, Cq;
            generateKRMCqFromAssembly(assembly, K, R, M, Cq);
            const double f1 = DenseFrequencies(assembly)(6);
            for (int kind = 0; kind < num_damping_kinds; kind++) {
                R = DampingMatrix(kind, K, M, CH_2PI * f1);
                const auto all_modes = DenseDampedModes(K, R, M, Cq, 6);
                for (double ratio : {0.02, 0.5}) {
                    for (int num_modes : {6, 12, 20}) {
                        SCOPED_TRACE("section width " + std::to_string(wz) + ", orientation " + std::to_string(k) + ", damping " + std::to_string(kind) + ", base frequency " +
                                     std::to_string(ratio) + " of the first elastic one, " + std::to_string(num_modes) + " modes");
                        CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, ratio * f1), K, R, M, Cq, all_modes);
                    }
                }
            }
        }
    }
}

TEST(ChModalAnalysisDamped, any_base_frequency) {
    // The base frequency may have any value, also where the matrix of the eigenvalue problem is singular: at zero for a free
    // structure, and at a natural frequency without damping.
    for (bool free : {true, false}) {
        ChSystemNSC sys;
        auto assembly = free ? BuildFreeBeam(sys, 0.02, 0.03, QuatFromAngleZ(0.3) * QuatFromAngleY(0.2)) : BuildClampedBeam(sys);
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        const int num_rigid = free ? 6 : 0;
        const ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
        const double f1 = freq_ref(num_rigid);
        const double f4 = freq_ref(num_rigid + 3);
        for (int kind : {0, 2}) {
            R = DampingMatrix(kind, K, M, CH_2PI * f1);
            const auto all_modes = DenseDampedModes(K, R, M, Cq, num_rigid);
            for (double base_freq : {0.0, 1e-12 * f1, 1e-6 * f1, 1e-4 * f1, 1e-2 * f1, f1, (1 + 1e-12) * f1, (1 + 1e-6) * f1, f4, (1 + 1e-9) * f4, 20 * f1}) {
                for (int num_modes : {1, 5, 10}) {
                    SCOPED_TRACE((free ? "free beam" : "clamped beam") + std::string(", damping ") + std::to_string(kind) + ", base frequency " + std::to_string(base_freq / f1) +
                                 " of the first elastic one, " + std::to_string(num_modes) + " modes");
                    CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, base_freq), K, R, M, Cq, all_modes);
                }
            }
        }
    }
}

TEST(ChModalAnalysisDamped, small_problem_with_constraints) {
    // Short beams clamped by links: the constraints are a large part of the problem. Every number of modes must give those
    // closest to the base frequency; a request of more modes than the beam has must give all of them, and no others.
    for (int num_elements : {2, 3, 6}) {
        for (int num_links : {1, 2}) {
            ChSystemNSC sys;
            auto assembly = BuildBeamWithLinks(sys, num_elements, num_links);
            ChSparseMatrix K, R, M, Cq;
            generateKRMCqFromAssembly(assembly, K, R, M, Cq);
            const double f1 = DenseFrequencies(assembly)(0);
            for (int kind = 0; kind < num_damping_kinds; kind++) {
                R = DampingMatrix(kind, K, M, CH_2PI * f1);
                const auto all_modes = DenseDampedModes(K, R, M, Cq, 0);
                for (int num_modes = 1; num_modes <= static_cast<int>(all_modes.size()) + 3; num_modes++) {
                    SCOPED_TRACE(std::to_string(num_elements) + " elements, " + std::to_string(num_links) + " links, damping " + std::to_string(kind) + ", " +
                                 std::to_string(num_modes) + " modes");
                    CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, 0.5 * f1), K, R, M, Cq, all_modes);
                }
            }
        }
    }
}

TEST(ChModalAnalysisDamped, redundant_constraints) {
    // A beam clamped twice at the same end, by two equal links, has the modes of the beam clamped once. The direct solver of
    // the eigenvalue solver may be an LU or a QR factorization. The Lagrange multipliers are not unique, but they must satisfy
    // the equations of the system.
    ChSystemNSC sys_single;
    auto assembly_single = BuildBeamWithLinks(sys_single, 8, 1);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly_single, K, R, M, Cq);
    const double f1 = DenseFrequencies(assembly_single)(0);
    const auto all_modes = DenseDampedModes(K, DampingMatrix(1, K, M, CH_2PI * f1), M, Cq, 0);

    ChSystemNSC sys;
    auto assembly = BuildBeamWithLinks(sys, 8, 2, true);
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    R = DampingMatrix(1, K, M, CH_2PI * f1);
    std::vector<std::shared_ptr<ChDirectSolverLScomplex>> linear_solvers = {chrono_types::make_shared<ChSolverSparseComplexLU>(),
                                                                            chrono_types::make_shared<ChSolverSparseComplexQR>()};
    for (const auto& linear_solver : linear_solvers) {
        for (int num_modes : {1, 4, 10, 30}) {
            SCOPED_TRACE(std::to_string(num_modes) + " modes, " + (linear_solver == linear_solvers[0] ? "LU" : "QR"));
            ChModalAnalysisDamped modal_solver(num_modes, 0.5 * f1, true, false, chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>(linear_solver));
            CheckDampedAnalysis(modal_solver, K, R, M, Cq, all_modes);
        }
    }
}

TEST(ChModalAnalysisDamped, eigenvectors_with_velocities_and_multipliers) {
    // Two free beams joined by a link, 12 constraints in all with the redundant ones of a second link. The complete eigenvectors
    // [u; lambda*u; mu] of all modes found, the six rigid-body modes included, must have unit norm and satisfy the equations
    // (lambda^2*M + lambda*R + K)*u + Cq'*mu = 0 and Cq*u = 0, whether the constraints are scaled or not.
    ChSystemNSC sys;
    auto assembly = BuildJoinedBeams(sys);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const int n = static_cast<int>(K.rows());
    const int m = static_cast<int>(Cq.rows());
    ASSERT_EQ(m, 12);
    const double f1 = DenseFrequencies(assembly)(6);
    R = DampingMatrix(2, K, M, CH_2PI * f1);
    for (bool scale : {true, false}) {
        ChModalAnalysisDamped modal_solver(20, 0.1 * f1, scale);
        modal_solver.SetClipPositionCoords(false);
        ChMatrixDynamic<std::complex<double>> eigvects;
        ChVectorDynamic<std::complex<double>> eigvals;
        ChVectorDynamic<double> freq;
        ChVectorDynamic<double> damping_ratios;
        ASSERT_EQ(modal_solver.Solve(K, R, M, Cq, eigvects, eigvals, freq, damping_ratios), 20);
        ASSERT_EQ(eigvects.rows(), 2 * n + m);
        CheckClosestModes(eigvals, DenseDampedModes(K, R, M, Cq, 6), 20, 0.1 * f1);
        for (int i = 0; i < 20; i++) {
            SCOPED_TRACE("mode " + std::to_string(i));
            const ChVectorDynamic<std::complex<double>> u = eigvects.col(i).head(n);
            const ChVectorDynamic<std::complex<double>> v = eigvects.col(i).segment(n, n);
            const ChVectorDynamic<std::complex<double>> mu = eigvects.col(i).tail(m);
            EXPECT_NEAR(eigvects.col(i).norm(), 1, 1e-12);
            EXPECT_LT((v - eigvals(i) * u).norm(), 1e-12 * (v.norm() + u.norm()));
            EXPECT_LT((Cq * u).norm(), 1e-9 * u.norm());
            EXPECT_LT((K * u + R * v + eigvals(i) * (M * v) + Cq.transpose() * mu).norm(), 1e-6 * K.norm() * u.norm());
        }
    }
}

TEST(ChModalAnalysisDamped, time_units) {
    // Other units of time change the magnitudes of the matrices, and the eigenvalues by the same factor: the modes found must
    // be the same.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02, QuatFromAngleZ(0.3) * QuatFromAngleY(0.2));
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const double f1 = DenseFrequencies(assembly)(6);
    for (int kind = 0; kind < num_damping_kinds; kind++) {
        R = DampingMatrix(kind, K, M, CH_2PI * f1);
        const auto all_modes = DenseDampedModes(K, R, M, Cq, 6);
        for (double unit : {1e-6, 1e-3, 1.0, 1e3, 1e6}) {
            const ChSparseMatrix K_unit = K * (unit * unit);
            const ChSparseMatrix R_unit = R * unit;
            std::vector<std::complex<double>> all_modes_unit;
            for (const auto& lambda : all_modes)
                all_modes_unit.push_back(lambda * unit);
            for (double ratio : {0.0, 0.1, 0.5}) {
                for (int num_modes : {8, 14}) {
                    SCOPED_TRACE("time unit " + std::to_string(unit) + ", damping " + std::to_string(kind) + ", base frequency " + std::to_string(ratio) +
                                 " of the first elastic one, " + std::to_string(num_modes) + " modes");
                    CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, ratio * f1 * unit), K_unit, R_unit, M, Cq, all_modes_unit);
                }
            }
        }
    }
}

TEST(ChModalAnalysisDamped, many_rigid_body_modes) {
    // All 25 rigid-body modes of a system of free parts must be found, and the elastic modes of the beam among them.
    ChSystemNSC sys;
    auto assembly = BuildFreeParts(sys);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const double f1 = DenseFrequencies(assembly)(25);
    for (int kind = 0; kind < num_damping_kinds; kind++) {
        R = DampingMatrix(kind, K, M, CH_2PI * f1);
        const auto all_modes = DenseDampedModes(K, R, M, Cq, 25);
        for (double ratio : {0.0, 0.1, 0.6}) {
            for (int num_modes : {10, 25, 30, 45}) {
                SCOPED_TRACE("damping " + std::to_string(kind) + ", base frequency " + std::to_string(ratio) + " of the first elastic one, " + std::to_string(num_modes) +
                             " modes");
                CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, ratio * f1), K, R, M, Cq, all_modes);
            }
        }
    }

    // without stiffness: the four bodies alone, at rest or slowed down by viscous forces
    ChSparseMatrix K_bodies(24, 24);
    const ChSparseMatrix M_bodies = M.topLeftCorner(24, 24);
    const ChSparseMatrix Cq_bodies = Cq.leftCols(24);
    for (double damping : {0.0, 0.5}) {
        const ChSparseMatrix R_bodies = M_bodies * damping;
        std::vector<std::complex<double>> all_modes_bodies(19, 0.0);
        if (damping > 0)
            all_modes_bodies.insert(all_modes_bodies.end(), 19, -damping);
        for (double base_freq : {0.0, 1.0}) {
            for (int num_modes : {5, 19, 40}) {
                SCOPED_TRACE("no stiffness, damping " + std::to_string(damping) + ", base frequency " + std::to_string(base_freq) + ", " + std::to_string(num_modes) + " modes");
                CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, base_freq), K_bodies, R_bodies, M_bodies, Cq_bodies, all_modes_bodies);
            }
        }
    }
}

TEST(ChModalAnalysisDamped, slow_decays) {
    // Damping proportional to the mass, R = a*M, slows down all rigid-body motions at the same rate: -a is an eigenvalue with
    // as many modes as zero, six for a free L-shaped frame in any orientation and 25 for the system of free parts. If the rate
    // is small, the errors of these eigenvalues at a base frequency of zero are not small against their distance from it. None
    // of them must be lost, or returned twice if two requests find it.
    for (int k = -1; k < 12; k++) {
        ChSystemNSC sys;
        std::shared_ptr<ChAssembly> assembly;
        if (k < 0) {
            assembly = BuildFreeParts(sys);
        } else {
            const ChQuaternion<> rotation = QuatFromAngleZ(0.3 + 0.7 * k) * QuatFromAngleY(0.2 + 0.4 * k) * QuatFromAngleX(0.5 * k);
            assembly = chrono_types::make_shared<ChAssembly>();
            sys.Add(assembly);
            auto mesh = chrono_types::make_shared<ChMesh>();
            mesh->SetAutomaticGravity(false);
            assembly->Add(mesh);
            auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.02, 0.03, 2e11, 8e10, 7800);
            ChBuilderBeamEuler builder;
            builder.BuildBeam(mesh, section, 10, ChVector3d(0, 0, 0), rotation.GetAxisX(), rotation.GetAxisZ());
            auto corner = builder.GetLastBeamNodes().back();
            builder.BuildBeam(mesh, section, 10, corner, rotation.GetAxisX() + rotation.GetAxisY(), rotation.GetAxisZ());
            sys.Setup();
            sys.Update(UpdateFlags::UPDATE_ALL);
        }
        const int num_rigid = k < 0 ? 25 : 6;
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        const double f1 = DenseFrequencies(assembly)(num_rigid);
        for (double rate : {1e-2, 1e-3, 1e-4, 5e-5}) {
            SCOPED_TRACE((k < 0 ? std::string("free parts") : "frame, orientation " + std::to_string(k)) + ", decay rate " + std::to_string(rate) +
                         " of the first elastic frequency");
            const double a = rate * CH_2PI * f1;
            const int num_modes = 2 * num_rigid + 4;
            R = M * a;
            for (double second : {0.0, 1e-5, 0.2}) {  // base frequency of a second request, which is for the same modes
                SCOPED_TRACE("second request at " + std::to_string(second) + " of the first elastic frequency");
                std::vector<ChModalAnalysis::ChFreqSpan> spans = {{num_modes, 0.0}};
                if (second > 0)
                    spans.push_back({num_modes, second * f1});
                ChModalAnalysisDamped modal_solver(spans);
                ChMatrixDynamic<std::complex<double>> eigvects;
                ChVectorDynamic<std::complex<double>> eigvals;
                ChVectorDynamic<double> freq;
                ChVectorDynamic<double> damping_ratios;
                EXPECT_EQ(modal_solver.Solve(K, R, M, Cq, eigvects, eigvals, freq, damping_ratios), num_modes);
                int num_zeros = 0;
                int num_decays = 0;
                for (int i = 0; i < eigvals.size(); i++) {
                    num_zeros += eigvals(i) == 0.0;
                    num_decays += std::abs(eigvals(i) + a) < 1e-2 * a;
                }
                EXPECT_EQ(num_zeros, num_rigid);
                EXPECT_EQ(num_decays, num_rigid);
            }
        }
    }
}

TEST(ChModalAnalysisDamped, massless_coordinates) {
    // An Euler beam without rotary inertia: its rotations about the two transverse axes have no mass, so the problem has
    // fewer modes than half of its states. With damping proportional to the mass, R = a*M, the eigenvalues follow from the
    // angular frequencies w of the undamped beam: lambda^2 + a*lambda + w^2 = 0. A request of more modes than the beam has
    // must give all of them, and no others.
    for (bool clamped : {true, false}) {
        ChSystemNSC sys;
        auto assembly = chrono_types::make_shared<ChAssembly>();
        sys.Add(assembly);
        auto mesh = chrono_types::make_shared<ChMesh>();
        mesh->SetAutomaticGravity(false);
        assembly->Add(mesh);
        auto section = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.02, 0.03, 2e11, 8e10, 7800);
        section->SetArtificialJyyJzzFactor(0);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 8, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0));
        builder.GetLastBeamNodes().front()->SetFixed(clamped);
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL);
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        const int n = static_cast<int>(K.rows());
        int num_massless = 0;
        for (int i = 0; i < n; i++)
            num_massless += M.coeff(i, i) == 0;
        ASSERT_EQ(num_massless, n / 3);

        // M*v = t*(K + s*M)*v with t = 1 / (w^2 + s), or zero for coordinates without mass
        const double s = 1e4;
        Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> undamped(Eigen::MatrixXd(M), Eigen::MatrixXd(K + s * M));
        const int num_rigid = clamped ? 0 : 6;
        std::vector<double> w(num_rigid, 0.0);
        for (int i = n - 1 - num_rigid; i >= num_massless; i--)
            w.push_back(std::sqrt(1 / undamped.eigenvalues()(i) - s));
        const double w1 = w[num_rigid];

        for (double a : {0.0, 0.1 * w1}) {
            std::vector<std::complex<double>> all_modes;
            for (double wi : w) {
                all_modes.push_back(wi > 0 ? std::complex<double>(-a / 2, std::sqrt(wi * wi - a * a / 4)) : 0.0);
                if (wi == 0 && a > 0)
                    all_modes.push_back(-a);
            }
            for (int num_modes : {1, 4, 10, 20, n, 2 * n}) {
                SCOPED_TRACE((clamped ? "clamped beam" : "free beam") + std::string(", damping rate ") + std::to_string(a) + ", " + std::to_string(num_modes) + " modes");
                CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, 0.3 * w1 / CH_2PI), K, M * a, M, Cq, all_modes);
            }
        }
    }
}

TEST(ChModalAnalysisDamped, spinning_disks) {
    // Gyroscopic forces of spinning disks on a free beam: an unsymmetric damping matrix. If the disks spin in opposite
    // directions, their angular momenta cancel, and a steady rotation of the beam with a steady deformation is possible: zero is
    // then a defective eigenvalue although the gyroscopic forces of a rigid-body rotation are not zero. Each rigid-body mode
    // must be returned once.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.03);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const double f1 = DenseFrequencies(assembly)(6);
    for (double direction : {1.0, -1.0}) {
        ChSparseMatrix G(K.rows(), K.rows());
        for (int node : {2, 7}) {
            const double h = 0.02 * (node == 2 ? 1 : direction);  // angular momentum along the axis of the beam
            G.insert(6 * node + 4, 6 * node + 5) = h;
            G.insert(6 * node + 5, 6 * node + 4) = -h;
        }
        G.makeCompressed();
        const auto all_modes = DenseDampedModes(K, G, M, Cq, 6);
        for (double ratio : {0.0, 0.1, 0.5}) {
            for (int num_modes : {6, 10, 16}) {
                SCOPED_TRACE((direction > 0 ? "same direction" : "opposite directions") + std::string(", base frequency ") + std::to_string(ratio) + " of the first elastic one, " +
                             std::to_string(num_modes) + " modes");
                CheckDampedAnalysis(ChModalAnalysisDamped(num_modes, ratio * f1), K, G, M, Cq, all_modes);
            }
        }
    }
}

TEST(ChModalAnalysisDamped, overdamped_modes) {
    // With damping proportional to the stiffness, R = b*K, the eigenvalues follow from the undamped angular frequencies w:
    // lambda^2 + b*w^2*lambda + w^2 = 0. The modes of high frequency are overdamped, and one eigenvalue of each lies close to
    // -1/b, where the iteration cannot tell them apart. A request that reaches that far must return the modes before, the
    // closest ones to the base frequency, and no wrong ones.
    ChSystemNSC sys;
    auto assembly = chrono_types::make_shared<ChAssembly>();
    sys.Add(assembly);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    assembly->Add(mesh);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.02, 0.03, 2e11, 8e10, 7800), 50, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0),
                      ChVector3d(0, 1, 0));
    builder.GetLastBeamNodes().front()->SetFixed(true);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    const ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
    const double w1 = CH_2PI * freq_ref(0);
    const double b = 0.04 / w1;
    std::vector<std::complex<double>> all_modes;
    int num_before = 0;  // number of modes closer to zero than 0.9/b
    for (int i = 0; i < freq_ref.size(); i++) {
        const double w = CH_2PI * freq_ref(i);
        const double zeta = b * w / 2;
        if (zeta < 1) {
            all_modes.push_back(w * std::complex<double>(-zeta, std::sqrt(1 - zeta * zeta)));
        } else {
            all_modes.push_back(-w * (zeta + std::sqrt(zeta * zeta - 1)));
            all_modes.push_back(w * w / all_modes.back());
        }
        num_before += w < 0.9 / b;
    }
    R = K * b;

    ChModalAnalysisDamped modal_solver(16, 1e-3);
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    ChVectorDynamic<double> freq;
    ChVectorDynamic<double> damping_ratios;
    const int num_modes = modal_solver.Solve(K, R, M, Cq, eigvects, eigvals, freq, damping_ratios);
    std::cout << "overdamped modes: " << num_modes << " modes returned of 16, " << num_before << " before 0.9/b" << std::endl;
    EXPECT_GE(num_modes, num_before);
    CheckClosestModes(eigvals, all_modes, num_modes, 1e-3);
}

TEST(ChModalAnalysisDamped, overlapping_requests) {
    // Around 1, seven modes of the free beam with a square section are its six rigid-body modes and one of the two bending modes
    // of the first frequency (about 97). Around 150, the closest four modes are both modes of the first two bending
    // frequencies. Together, these are ten modes, and each must be returned once.
    ChSystemNSC sys;
    auto assembly = BuildFreeBeam(sys, 0.02, 0.02);
    for (bool reverse : {false, true}) {
        std::vector<ChModalAnalysis::ChFreqSpan> spans = {{7, 1.0}, {4, 150.0}};
        if (reverse)
            std::swap(spans[0], spans[1]);
        ChModalAnalysisDamped modal_solver(spans);
        ChMatrixDynamic<std::complex<double>> eigvects;
        ChVectorDynamic<std::complex<double>> eigvals;
        ChVectorDynamic<double> freq;
        ChVectorDynamic<double> damping_ratios;
        ASSERT_EQ(modal_solver.Solve(*assembly, eigvects, eigvals, freq, damping_ratios), 10);
        const ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);
        for (int i = 0; i < 10; i++)
            EXPECT_NEAR(freq(i), i < 6 ? 0 : freq_ref(i), 1e-6 * freq_ref(6)) << "mode " << i;
        EXPECT_EQ(NumIndependentModes(eigvects), 10);
    }
}

TEST(ChModalAnalysisDamped, no_motion) {
    // Neither a system without moving parts nor a body fixed to the ground by a link has modes.
    ChSystemNSC sys;
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.Add(ground);
    ChModalAnalysisDamped modal_solver(5, 1.0);
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    ChVectorDynamic<double> freq;
    ChVectorDynamic<double> damping_ratios;
    for (bool with_body : {false, true}) {
        if (with_body) {
            auto body = chrono_types::make_shared<ChBody>();
            sys.Add(body);
            auto link = chrono_types::make_shared<ChLinkMateFix>();
            link->Initialize(body, ground);
            sys.Add(link);
        }
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL);
        EXPECT_EQ(modal_solver.Solve(sys.GetAssembly(), eigvects, eigvals, freq, damping_ratios), 0);
        EXPECT_EQ(eigvals.size(), 0);
        EXPECT_EQ(freq.size(), 0);
    }
}

// ---- Rigid-body modes ----

// Check the rigid-body modes of a system: their number, that they are independent and free of elastic forces and constraint
// violations, and the first elastic angular frequency, which must be accurate to a few percent.
void CheckRigidBodyModes(const ChSparseMatrix& K, const ChSparseMatrix& M, const ChSparseMatrix& Cq, int num_rigid, double w1) {
    ChRigidBodyModes rigid_body;
    ASSERT_NO_THROW(rigid_body.Find(M, K, Cq));
    ASSERT_EQ(rigid_body.GetNumModes(), num_rigid);
    for (int i = 0; i < num_rigid; i++) {
        const ChVectorDynamic<double> p = rigid_body.GetModes().col(i);
        EXPECT_LE(std::abs(p.dot(K * p)), 2 * rigid_body.GetRoundingError() * p.dot(M * p));
        EXPECT_LE((Cq * p).norm(), 1e-10 * p.norm());
    }
    if (num_rigid > 0)
        EXPECT_EQ(NumIndependentModes(rigid_body.GetModes()), num_rigid);
    ASSERT_GT(static_cast<int>(rigid_body.GetFrequencies().size()), num_rigid);
    for (int i = 0; i < num_rigid; i++)
        EXPECT_EQ(rigid_body.GetFrequencies()[i], 0);
    EXPECT_NEAR(rigid_body.GetFrequencies()[num_rigid], w1, 0.05 * w1);
}

TEST(ChRigidBodyModes, structures_and_units) {
    // A free beam has six rigid-body modes, a clamped one none, and the system of free parts 25, more than the vectors that
    // the iteration starts with. This must not depend on the units of mass, length and time.
    struct Structure {
        std::string name;
        std::function<std::shared_ptr<ChAssembly>(ChSystem&)> build;
        int num_rigid;
    };
    const std::vector<Structure> structures = {{"free beam", [](ChSystem& sys) { return BuildFreeBeam(sys, 0.02, 0.03); }, 6},
                                               {"free beam, turned", [](ChSystem& sys) { return BuildFreeBeam(sys, 0.02, 0.02, QuatFromAngleZ(0.7) * QuatFromAngleY(-0.4)); }, 6},
                                               {"clamped beam", [](ChSystem& sys) { return BuildClampedBeam(sys); }, 0},
                                               {"beam with links", [](ChSystem& sys) { return BuildBeamWithLinks(sys, 5, 1); }, 0},
                                               {"free parts", [](ChSystem& sys) { return BuildFreeParts(sys); }, 25}};
    for (const auto& structure : structures) {
        ChSystemNSC sys;
        auto assembly = structure.build(sys);
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        const double w1 = CH_2PI * DenseFrequencies(assembly)(structure.num_rigid);
        for (double mass : {1e-6, 1.0, 1e6}) {
            for (double length : {1e-3, 1.0, 1e3}) {
                for (double time : {1e-6, 1.0, 1e6}) {
                    SCOPED_TRACE(structure.name + ", units " + std::to_string(mass) + ", " + std::to_string(length) + ", " + std::to_string(time));
                    ChVectorDynamic<double> d = ChVectorDynamic<double>::Ones(K.rows());  // three translations and three rotations per body or node
                    for (int i = 0; i < d.size(); i++)
                        d(i) = i % 6 < 3 ? length : 1;
                    ChSparseMatrix K_units = d.asDiagonal() * K * d.asDiagonal();
                    ChSparseMatrix M_units = d.asDiagonal() * M * d.asDiagonal();
                    const ChSparseMatrix Cq_units = Cq * d.asDiagonal();
                    K_units *= mass * time * time;
                    M_units *= mass;
                    CheckRigidBodyModes(K_units, M_units, Cq_units, structure.num_rigid, w1 * time);
                }
            }
        }
    }
}

TEST(ChRigidBodyModes, stiff_light_part) {
    // A tiny mass on a spring much stiffer than the rest of a free beam: the iteration then starts far from the lowest
    // frequencies, and its vectors turn into rigid-body modes one after the other. It must not stop before it has all six.
    for (int k = 0; k < 10; k++) {
        ChSystemNSC sys;
        auto assembly = BuildFreeBeam(sys, 0.02, 0.03, QuatFromAngleZ(0.3 + 0.7 * k) * QuatFromAngleY(0.2 + 0.4 * k) * QuatFromAngleX(0.5 * k));
        ChSparseMatrix K, R, M, Cq;
        generateKRMCqFromAssembly(assembly, K, R, M, Cq);
        const double w1 = CH_2PI * DenseFrequencies(assembly)(6);
        const int n = static_cast<int>(K.rows());
        for (double stiffness : {1e2, 1e4, 1e6}) {
            for (int coordinate : {0, 12}) {
                SCOPED_TRACE("orientation " + std::to_string(k) + ", stiffness " + std::to_string(stiffness) + ", coordinate " + std::to_string(coordinate));
                const double spring = stiffness * K.diagonal().maxCoeff();
                ChSparseMatrix K_spring = K;
                ChSparseMatrix M_spring = M;
                K_spring.conservativeResize(n + 1, n + 1);
                M_spring.conservativeResize(n + 1, n + 1);
                K_spring.coeffRef(coordinate, coordinate) += spring;
                K_spring.coeffRef(n, n) = spring;
                K_spring.coeffRef(coordinate, n) = -spring;
                K_spring.coeffRef(n, coordinate) = -spring;
                M_spring.coeffRef(n, n) = 1e-9 * M.diagonal().sum();
                CheckRigidBodyModes(K_spring, M_spring, ChSparseMatrix(0, n + 1), 6, w1);
            }
        }
    }
}

// ---- Eigenvalue solvers ----

TEST(ChGeneralizedEigenSolverKrylovSchur, conjugate_pairs) {
    // A real matrix with the eigenvalues 2 + d i and 2 - d i, from a block on the diagonal, and 10, 11, ..., 27. The two modes
    // closest to 1 are the conjugate pair, represented by 2 + d i, and 10. But if d is as small as an error of the solver, the
    // pair stands for a double eigenvalue (as zero is for the rigid-body modes of a free structure), and its two eigenvectors
    // are the two modes.
    const int n = 20;
    for (double d : {1.0, 1e-2, 1e-4, 1e-5}) {
        SCOPED_TRACE("imaginary part " + std::to_string(d));
        ChSparseMatrix A(n, n);
        ChSparseMatrix B(n, n);
        for (int i = 0; i < n; i++) {
            A.insert(i, i) = i < 2 ? 2 : 8 + i;
            B.insert(i, i) = 1;
        }
        A.insert(0, 1) = d;
        A.insert(1, 0) = -d;
        A.makeCompressed();
        B.makeCompressed();

        ChGeneralizedEigenSolverKrylovSchur eigen_solver;
        ChMatrixDynamic<std::complex<double>> eigvects;
        ChVectorDynamic<std::complex<double>> eigvals;
        ASSERT_EQ(SolveEigenProblem(eigen_solver, A, B, eigvects, eigvals, {{2, std::complex<double>(1, 0)}}), 2);
        EXPECT_EQ(NumIndependentModes(eigvects), 2);
        if (d > 1e-3) {
            EXPECT_LT(std::abs(eigvals(0) - std::complex<double>(2, d)), 1e-6);
            EXPECT_LT(std::abs(eigvals(1) - 10.0), 1e-6);
        } else {
            EXPECT_LT(std::abs(eigvals(0) - 2.0), 2 * d);
            EXPECT_LT(std::abs(eigvals(1) - 2.0), 2 * d);
        }
    }
}

TEST(ChGeneralizedEigenSolverKrylovSchur, request_beyond_problem_size) {
    // The clamped beam has 24 coordinates: a request of 30 eigenvalues must return all of its 24 modes.
    ChSystemNSC sys;
    auto assembly = BuildClampedBeam(sys);
    ChVectorDynamic<double> freq_ref = DenseFrequencies(assembly);

    ChSparseMatrix K, R, M, Cq;
    generateKRMCqFromAssembly(assembly, K, R, M, Cq);
    ChSparseMatrix A, B;
    ChGeneralizedEigenSolverBase<std::complex<double>>::BuildUndampedSystem(M, K, Cq, A, B, true);

    ChGeneralizedEigenSolverKrylovSchur eigen_solver;
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    ASSERT_EQ(eigen_solver.Solve(A, B, eigvects, eigvals, 30, std::complex<double>(-1, 0)), 24);
    for (int i = 0; i < 24; i++)
        EXPECT_NEAR(std::sqrt(std::abs(eigvals(i))) / CH_2PI, freq_ref(i), 1e-6 * freq_ref(i)) << "mode " << i;
}

// Diagonal operator with the given eigenvalues.
class DiagonalOperator : public ChKrylovSchurEig::Operator {
  public:
    DiagonalOperator(const std::vector<double>& eigvals) : m_eigvals(eigvals) {}
    virtual void Apply(const ChVectorDynamic<std::complex<double>>& x, ChVectorDynamic<std::complex<double>>& y) override {
        for (Eigen::Index i = 0; i < x.size(); i++)
            y(i) = m_eigvals[i] * x(i);
    }

  private:
    std::vector<double> m_eigvals;
};

TEST(ChKrylovSchurEig, sizes) {
    // Each restart needs room beyond the wanted Ritz pairs, unless the subspace is the whole space: if neither
    // 1 <= num_eigs < subspace_size <= n nor num_eigs = subspace_size = n, the solve must throw. With valid sizes, it must
    // find the eigenvalues of largest magnitude, the largest one first.
    const int n = 10;
    std::vector<double> exact(n);
    std::iota(exact.begin(), exact.end(), 1.0);
    DiagonalOperator op(exact);
    ChVectorDynamic<std::complex<double>> v0 = ChVectorDynamic<std::complex<double>>::Ones(n);
    ChKrylovSchurEig solver;
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    EXPECT_THROW(solver.Solve(op, v0, 0, 5, eigvects, eigvals), std::invalid_argument);
    EXPECT_THROW(solver.Solve(op, v0, 6, 5, eigvects, eigvals), std::invalid_argument);
    EXPECT_THROW(solver.Solve(op, v0, 5, 5, eigvects, eigvals), std::invalid_argument);
    EXPECT_THROW(solver.Solve(op, v0, 5, n + 1, eigvects, eigvals), std::invalid_argument);

    for (int num_eigs = 1; num_eigs <= n; num_eigs++) {
        for (int subspace_size : {std::min(num_eigs + 3, n), n}) {
            SCOPED_TRACE(std::to_string(num_eigs) + " eigenvalues, subspace of size " + std::to_string(subspace_size));
            ASSERT_TRUE(solver.Solve(op, v0, num_eigs, subspace_size, eigvects, eigvals));
            ASSERT_EQ(eigvals.size(), num_eigs);
            for (int i = 0; i < num_eigs; i++)
                EXPECT_LT(std::abs(eigvals(i) - exact[n - 1 - i]), 1e-6 * exact[n - 1 - i]);
        }
    }
}

TEST(ChKrylovSchurEig, repeated_eigenvalues) {
    // An operator with 15 eigenvalues, six of them different. The Krylov subspace of a start vector contains one eigenvector
    // for each different eigenvalue, so it has six dimensions only. For every number of eigenvalues, the method must return
    // those of largest magnitude with all their copies, and independent eigenvectors.
    std::vector<double> exact = {6, 6, 6, 6, 5, 4, 4, 4, -3, -3, 2, 2, 2, 2, 1};
    const int n = static_cast<int>(exact.size());
    DiagonalOperator op(exact);
    for (bool random_start : {false, true}) {
        ChVectorDynamic<std::complex<double>> v0 = ChVectorDynamic<std::complex<double>>::Ones(n);
        if (random_start)
            v0.setRandom();
        for (int num_eigs = 1; num_eigs <= n; num_eigs++) {
            SCOPED_TRACE(std::to_string(num_eigs) + " eigenvalues" + (random_start ? ", random start vector" : ""));
            ChKrylovSchurEig solver;
            ChMatrixDynamic<std::complex<double>> eigvects;
            ChVectorDynamic<std::complex<double>> eigvals;
            ASSERT_TRUE(solver.Solve(op, v0, num_eigs, std::min(num_eigs + 5, n), eigvects, eigvals));
            ASSERT_EQ(eigvals.size(), num_eigs);
            for (int i = 0; i < num_eigs; i++) {
                EXPECT_LT(std::abs(eigvals(i) - exact[i]), 1e-6 * std::abs(exact[i]));
                ChVectorDynamic<std::complex<double>> v = eigvects.col(i);
                ChVectorDynamic<std::complex<double>> Av(n);
                op.Apply(v, Av);
                EXPECT_LT((Av - eigvals(i) * v).norm(), 1e-5 * v.norm());
            }
            EXPECT_EQ(NumIndependentModes(eigvects), num_eigs);
        }
    }
}

TEST(ChKrylovSchurEig, invariant_subspace) {
    // Eigenvectors that are known can be left out, here those of the eigenvalue 9 (two copies) and one of two copies of 7, given
    // by vectors that are neither orthogonal nor of unit length. For every number of eigenvalues, the method must find the
    // largest ones of the others, with eigenvectors independent of those left out.
    const std::vector<double> exact = {9, 9, 8, 7, 7, 6, 5, 5, 5, 4, 3, 2, 1};
    const std::vector<double> others = {8, 7, 6, 5, 5, 5, 4, 3, 2, 1};
    const int n = static_cast<int>(exact.size());
    const int num_others = static_cast<int>(others.size());
    DiagonalOperator op(exact);
    ChMatrixDynamic<std::complex<double>> S = ChMatrixDynamic<std::complex<double>>::Zero(n, 3);
    S(0, 0) = 2;
    S(0, 1) = 1;
    S(1, 1) = std::complex<double>(0, 1);
    S(3, 2) = 3;
    S(4, 2) = 4;
    ChVectorDynamic<std::complex<double>> v0 = ChVectorDynamic<std::complex<double>>::Ones(n);
    ChKrylovSchurEig solver;
    solver.SetInvariantSubspace(S);
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    EXPECT_THROW(solver.Solve(op, v0, 5, num_others + 1, eigvects, eigvals), std::invalid_argument);
    for (int num_eigs = 1; num_eigs <= num_others; num_eigs++) {
        SCOPED_TRACE(std::to_string(num_eigs) + " eigenvalues");
        ASSERT_TRUE(solver.Solve(op, v0, num_eigs, std::min(num_eigs + 4, num_others), eigvects, eigvals));
        ASSERT_EQ(eigvals.size(), num_eigs);
        for (int i = 0; i < num_eigs; i++) {
            EXPECT_LT(std::abs(eigvals(i) - others[i]), 1e-6 * others[i]);
            ChVectorDynamic<std::complex<double>> v = eigvects.col(i);
            ChVectorDynamic<std::complex<double>> Av(n);
            op.Apply(v, Av);
            EXPECT_LT((Av - eigvals(i) * v).norm(), 1e-5 * v.norm());
        }
        ChMatrixDynamic<std::complex<double>> all(n, 3 + num_eigs);
        all << S, eigvects;
        EXPECT_EQ(NumIndependentModes(all), 3 + num_eigs);
    }
}

TEST(ChKrylovSchurEig, wanted_magnitude) {
    // All eigenvalues down to a magnitude, whatever their number: the first search is for three of them, and the limit, a third
    // of the largest eigenvalue found, is known only then. They are 30, 29, ..., 10, and 15 is repeated four times.
    std::vector<double> exact(30);
    std::iota(exact.begin(), exact.end(), 1.0);
    exact.insert(exact.end(), {15, 15, 15});
    const int n = static_cast<int>(exact.size());
    std::sort(exact.begin(), exact.end(), std::greater<double>());
    DiagonalOperator op(exact);
    ChVectorDynamic<std::complex<double>> v0 = ChVectorDynamic<std::complex<double>>::Ones(n);
    ChKrylovSchurEig solver;
    ChMatrixDynamic<std::complex<double>> eigvects;
    ChVectorDynamic<std::complex<double>> eigvals;
    auto wanted = [](const ChVectorDynamic<std::complex<double>>& found) { return found.size() < 3 ? 0.0 : std::abs(found(0)) / 3; };
    ASSERT_TRUE(solver.Solve(op, v0, 3, 8, wanted, eigvects, eigvals));
    ASSERT_GE(eigvals.size(), 24);
    ASSERT_EQ(eigvects.cols(), eigvals.size());
    for (int i = 0; i < 24; i++)
        EXPECT_LT(std::abs(eigvals(i) - exact[i]), 1e-6 * exact[i]);
    EXPECT_EQ(NumIndependentModes(eigvects), eigvals.size());
    EXPECT_NEAR(solver.GetCompleteMagnitude(), 10, 1e-4);

    // stopped before, the method has all eigenvalues above the magnitude that it returns
    for (int max_iterations = 0; max_iterations < 6; max_iterations++) {
        solver.SetMaxIterations(max_iterations);
        if (solver.Solve(op, v0, 3, 8, wanted, eigvects, eigvals))
            break;
        EXPECT_TRUE(max_iterations > 0 || eigvals.size() == 0);
        EXPECT_GT(solver.GetCompleteMagnitude(), 10);
        for (int i = 0; i < n && exact[i] > solver.GetCompleteMagnitude(); i++) {
            ASSERT_LT(i, eigvals.size());
            EXPECT_LT(std::abs(eigvals(i) - exact[i]), 1e-6 * exact[i]);
        }
    }
}
