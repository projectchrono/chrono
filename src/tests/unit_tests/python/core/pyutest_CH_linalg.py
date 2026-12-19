# =============================================================================
# PROJECT CHRONO - http://projectchrono.org
#
# Copyright (c) 2014 projectchrono.org
# All rights reserved.
#
# Use of this source code is governed by a BSD-style license that can be found
# in the LICENSE file at the top level of the distribution and at
# http://projectchrono.org/license-chrono.txt.
#
# =============================================================================
# Authors: Radu Serban
# =============================================================================
#
# Tests for miscellaneous linear algebra support.
#
# =============================================================================

import pytest
import pychrono as chrono
import numpy as np
import math

ABS_ERR = 1e-10

def test_create_assign():
    Md1 = chrono.ChMatrixDynamicd(5, 7)
    Md2 = chrono.ChMatrixDynamicd(4, 4)
    A33 = chrono.ChMatrix33d(chrono.QuatFromAngleY(0.4))

    for i in range(4): # Fill a matrix with an element
        for j in range(4):
            Md2[i,j] = 0.1
    max_coeff = np.max(Md2.to_numpy())
    min_coeff = np.min(Md2.to_numpy())
    assert max_coeff == pytest.approx(0.1, abs = ABS_ERR)
    assert min_coeff == pytest.approx(0.1, abs = ABS_ERR)

    np_random = np.random.rand(5, 7) # initialize with random numbers using numpy
    for i in range(5):
        for j in range(7):
            Md1[i, j] = np_random[i, j]
    e32 = Md1[3, 2]
    Md1_transpose = chrono.ChMatrixDynamicd(7, 5) # create new tranposed matrix
    for i in range(7):
        for j in range(5):
            Md1_transpose[i, j] = Md1[j, i]
    assert (Md1_transpose[2, 3] == pytest.approx(e32, abs = ABS_ERR)) 

    Md1 = chrono.ChMatrixDynamicd(2, 2) # resize
    Md1.SetZero() # set all elements to zero
    max = np.max(Md1.to_numpy())
    min = np.min(Md1.to_numpy())
    assert max == pytest.approx(0.0, abs = ABS_ERR)
    assert min == pytest.approx(0.0, abs = ABS_ERR)

    Md2 = chrono.ChMatrixDynamicd(4, 4)
    Md2.SetZero()
    for i in range(4): # Create a diagonal matrix
        Md2[i, i] = 3.0
    Md2_trace = sum(Md2[i, i] for i in range(4))
    assert Md2_trace == pytest.approx(4 * 3.0, abs = ABS_ERR)

    M1 = chrono.ChMatrixDynamicd(4, 4) # Copy constructor
    M2 = chrono.ChMatrixDynamicd(4, 4) # Negated matrix
    for i in range(4):
        for j in range(4):
            M1[i, j] = Md2[i, j]
            M2[i, j] = -Md2[i, j]  
    M3 = chrono.ChMatrixDynamicd(4, 4) # 4x4 uninitialized matrix
    for i in range(4): # Copy (resize as needed)
        for j in range(4):
            M3[i, j] = M1[i, j]
    M1_transpose = chrono.ChMatrixDynamicd(4, 4)
    for i in range(4):
        for j in range(4):
            M1_transpose[i, j] = M1[j, i]
    M3 = M1_transpose # transposed copy.
    M2_transpose = chrono.ChMatrixDynamicd(4, 4)
    for i in range(4):
        for j in range(4):
            M2_transpose[i, j] = M2[j, i]
    is_zero = all(abs(M3[i, j] + M2_transpose[i, j]) < ABS_ERR for i in range(4) for j in range(4))
    assert is_zero == True

    B33 = chrono.ChMatrix33d(1.0)
    print("3x3 identity matrix\n", B33)
    B33_trace = sum(B33[i, i] for i in range(3))
    assert B33_trace == pytest.approx(3.0, abs=ABS_ERR)

def test_operations():
    A = chrono.ChMatrixDynamicd(2, 3)
    B = chrono.ChMatrixDynamicd(2, 3)
    np.random.seed(42)
    for i in range(2):
        for j in range(3):
            A[i, j] = np.random.rand()
            B[i, j] = np.random.rand()
    
    sum1 = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            sum1[i, j] = A[i, j] + B[i, j]
    sum2 = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            sum2[i, j] = A[i, j]
            sum2[i, j] += B[i, j]
    assert np.allclose(sum2, sum1)

    # Different ways to do subtraction..
    diff1 = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            diff1[i, j] = A[i, j] - B[i, j]
    diff2 = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            diff2[i, j] = A[i, j]
            diff2[i, j] -= B[i, j]
    assert np.allclose(diff1, diff2)
    
    # Multiplication with scalar
    ms1 = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            ms1[i, j] = A[i, j] * 10
    ms2 = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            ms2[i, j] = 10 * A[i, j]
    ms3 = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            ms3[i, j] = A[i, j]
            ms3[i, j] *= 10
    assert np.allclose(ms2, ms1)
    assert np.allclose(ms3, ms1)
    
    # Matrix multiplications
    C = chrono.ChMatrixDynamicd(np.array([[1, 2], [3, 4], [5, 6]]))
    D = chrono.ChMatrixDynamicd(np.array([[1, 2, 3], [4, 5, 6]]))
    R = chrono.ChMatrix33d(chrono.QuatFromAngleX(chrono.CH_PI_2))

    CD = chrono.ChMatrixDynamicd(3, 3)
    for i in range(3):
        for j in range(3):
            val = 0.0
            for k in range(2):
                val += C[i, k] * D[k, j]
            CD[i, j] = val
    CD_t = chrono.ChMatrixDynamicd(3, 3)
    for i in range(3):
        for j in range(3):
            val = 0.0
            for k in range(2):
                val += D[k, i] * C[j, k]
            CD_t[i, j] = val
    RC = chrono.ChMatrixDynamicd(3, 2)
    for i in range(3):
        for j in range(2):
            val = 0.0
            for k in range(3):
                val += R[i, k] * C[k, j]
            RC[i, j] = val
    DR = chrono.ChMatrixDynamicd(2, 3)
    for i in range(2):
        for j in range(3):
            val = 0.0
            for k in range(3):
                val += D[i, k] * R[k, j]
            DR[i, j] = val
    print(R, "\n")
    print("rot * matrix\n", RC, "\n")
    print("matrix * rot\n", DR, "\n")
    for i in range(3):
        for j in range(3):
            assert CD[j, i] == pytest.approx(CD_t[i, j], abs = ABS_ERR)
    assert RC[1, 0] == pytest.approx(-C[2, 0], abs = ABS_ERR)
    assert DR[1, 2] == pytest.approx(-D[1, 1], abs = ABS_ERR)

    # Component-wise matrix multiplication and division
    D_t = chrono.ChMatrixDynamicd(3, 2)
    for i in range(3):
        for j in range(2):
            D_t[i, j] = D[j, i]
    C_times_D = chrono.ChMatrixDynamicd(3, 2)
    C_div_D = chrono.ChMatrixDynamicd(3, 2)
    for i in range(3):
        for j in range(2):
            C_times_D[i, j] = C[i, j] * D_t[i, j]
            C_div_D[i, j] = C[i, j] / D_t[i, j]
    print("C\n", C, "\n")
    print("D'\n", D_t, "\n")
    print("C_times_D' (component-wise)\n", C_times_D, "\n")
    print("C_div_D' (component-wise)\n", C_div_D, "\n")

    # Assigning matrix rows
    J = chrono.ChMatrix33d(np.array([[10, 20, 30], [40, 50, 60], [70, 80, 90]]))
    print("3x3 matrix J\n", J, "\n")
    V = chrono.ChVectorDynamicd(10)
    for i in range(10):
        V[i] = 0.0
    for k in range(3):
        V[3 + k] = J[0, k]
    print("Place row0 in V starting at index 3\n", [V[i] for i in range(10)], "\n")
    for k in range(3):
        V[7 + k] = J[1, k]
    print("Place row1 in V starting at index 7\n", [V[i] for i in range(10)], "\n")

def test_vector_rotation():
    q = chrono.ChQuaterniond(1, 2, 3, 4)
    A = chrono.ChMatrix33d(q.GetNormalized())

    v1 = chrono.ChVector3d(1, 2, 3)
    v2 = A * v1
    A_transpose = chrono.ChMatrix33d()
    for i in range(3):
        for j in range(3):
            A_transpose[i, j] = A[j, i]
    v3 = A_transpose * v2

    print(A, "\n")
    print(v1, "\n")
    print(v2, "\n")
    print(v3, "\n")
    assert np.allclose(v3, v1)

def test_extensions():
    # Extension test is skipped, doesn't make sense for PyChrono
    pass

def test_pasting():
    A = chrono.ChMatrixDynamicd(4, 6)
    np.random.seed(44)
    for i in range(4):
        for j in range(6):
            A[i, j] = np.random.rand()
    print(A, "\n\n")

    B = chrono.ChMatrixDynamicd(np.array([[1, 2, 3], [4, 5, 6]]))
    print(B, "\n\n")

    C = chrono.ChMatrixDynamicd(5, 7)
    for i in range(2):
        for j in range(3):
            C[1 + i, 1 + j] = [10, 20, 30, 40, 50, 60][i * 3 + j]
    print(C, "\n\n")

    X = chrono.ChMatrixDynamicd(4, 6)
    for i in range(4):
        for j in range(6):
            X[i, j] = A[i, j]
    for i in range(2):
        for j in range(3):
            X[1 + i, 2 + j] = B[i, j]
    print(X, "\n\n")
    assert X[1, 2] == pytest.approx(B[0, 0], abs = ABS_ERR)
    assert X[1, 3] == pytest.approx(B[0, 1], abs = ABS_ERR)
    assert X[1, 4] == pytest.approx(B[0, 2], abs = ABS_ERR)

    for i in range(2):
        for j in range(3):
            X[1 + i, 2 + j] += C[1 + i, 1 + j]
    print(X, "\n\n")
    assert X[1, 2] == pytest.approx(B[0, 0] + C[1, 1], abs = ABS_ERR)
    assert X[1, 3] == pytest.approx(B[0, 1] + C[1, 2], abs = ABS_ERR)
    assert X[1, 4] == pytest.approx(B[0, 2] + C[1, 3], abs = ABS_ERR)

def test_sparse_matrix():
    # Triplets in, triplets out: duplicate entries are summed, and the entries come back in row-major order
    M = chrono.ChSparseMatrix(3, 4)
    M.SetFromTriplets([2, 0, 1, 0], [3, 1, 0, 1], [4.0, 1.5, -2.0, 0.5])
    assert (M.GetRows(), M.GetColumns(), M.GetNumNonZeros()) == (3, 4, 3)
    rows, cols, values = M.GetTriplets()
    assert (rows, cols) == ([0, 1, 2], [1, 0, 3])
    assert values == pytest.approx([2.0, -2.0, 4.0], abs = ABS_ERR)
    assert M.GetItem(0, 1) == pytest.approx(2.0, abs = ABS_ERR)
    assert M.GetItem(1, 1) == 0

    # Tuples and NumPy arrays are sequences too; new triplets replace the previous entries
    N = chrono.ChSparseMatrix(3, 4)
    N.SetFromTriplets(np.array([1, 1]), (2, 2), np.array([1.0, 2.0]))
    N.SetFromTriplets(np.array(rows), tuple(cols), np.array(values))
    assert N.GetTriplets() == M.GetTriplets()

    # One element at a time, also with indexing as for dense matrices
    N.SetElement(1, 2, 7.0)
    N[2, 0] = 5.0
    N.SetElement(2, 0, 1.0, False)
    assert (N.GetItem(1, 2), N[2, 0], N[0, 1]) == (7.0, 6.0, 2.0)
    assert N.GetNumNonZeros() == 5

    # Entries outside the matrix, triplets of different lengths, and items that are not numbers are rejected
    for bad in (([3], [0], [1.0]), ([0, 1], [0], [1.0, 2.0]), ([0.5], [0], [1.0]), ([0], [0], ["a"]), (0, [0], [1.0])):
        with pytest.raises(RuntimeError):
            M.SetFromTriplets(*bad)
    with pytest.raises(RuntimeError):
        M.GetItem(3, 0)
    with pytest.raises(RuntimeError):
        M.SetElement(0, 4, 1.0)
    with pytest.raises(RuntimeError):
        chrono.ChSparseMatrix(-1, 2)

def test_system_matrices():
    # The mass matrix of a free body: its mass for the translations, its inertia for the rotations
    sys = chrono.ChSystemNSC()
    body = chrono.ChBody()
    body.SetMass(2)
    body.SetInertiaXX(chrono.ChVector3d(1, 3, 5))
    sys.AddBody(body)
    sys.DoStepDynamics(1e-3)
    M = chrono.ChSparseMatrix()
    sys.GetMassMatrix(M)
    assert (M.GetRows(), M.GetColumns()) == (6, 6)
    dense = np.zeros((6, 6))
    for i, j, value in zip(*M.GetTriplets()):
        dense[i, j] += value
    assert np.allclose(dense, np.diag([2, 2, 2, 1, 3, 5]), atol = ABS_ERR)

def test_sparse_matrix_scipy():
    sparse = pytest.importorskip("scipy.sparse")
    np.random.seed(45)
    rows = np.random.randint(0, 30, 120)
    cols = np.random.randint(0, 20, 120)
    A = sparse.coo_matrix((np.random.rand(120), (rows, cols)), shape = (30, 20))  # with duplicates, which both sum
    for B in (A, A.tocsr(), A.tocsc()):
        M = chrono.ChSparseMatrix.from_scipy(B)
        assert (M.GetRows(), M.GetColumns()) == (30, 20)
        C = M.to_scipy()
        assert isinstance(C, sparse.csr_matrix)
        assert C.shape == (30, 20)
        assert abs(C - A).max() == pytest.approx(0, abs = ABS_ERR)
