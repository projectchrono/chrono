# =============================================================================
# PROJECT CHRONO - http://projectchrono.org
#
# Copyright (c) 2026 projectchrono.org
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
# Unit tests for the pychrono.multicore module: the multicore math types, the
# system settings, and the cumulative contact force on a container body, which
# must equal the weight of the balls dropped in it (as in utest_MCORE_contact_forces).
#
# =============================================================================

import pytest
import pychrono as chrono
import pychrono.multicore as mcore


def test_math_types():
    v = mcore.real3(1, 2, 3)
    assert (v.x, v.y, v.z) == (1, 2, 3)
    v.y = 20
    assert v.ToChVector() == chrono.ChVector3d(1, 20, 3)
    assert mcore.real3(chrono.ChVector3d(4, 5, 6)).ToChVector() == chrono.ChVector3d(4, 5, 6)
    assert mcore.real3(7).ToChVector() == chrono.ChVector3d(7, 7, 7)

    b = mcore.vec3(1, 2, 3)
    assert (b.x, b.y, b.z) == (1, 2, 3)
    b = mcore.vec3(chrono.ChVector3i(4, 5, 6))
    assert (b.x, b.y, b.z) == (4, 5, 6)
    assert b.ToChVector() == chrono.ChVector3i(4, 5, 6)


@pytest.mark.parametrize("method", [chrono.ChContactMethod_NSC, chrono.ChContactMethod_SMC])
def test_settings(method):
    if method == chrono.ChContactMethod_NSC:
        sys = mcore.ChSystemMulticoreNSC()
        sys.ChangeSolverType(mcore.SolverType_BB)
    else:
        sys = mcore.ChSystemMulticoreSMC()
    assert isinstance(sys, chrono.ChSystem)
    assert sys.GetContactMethod() == method

    settings = sys.GetSettings()
    settings.solver.solver_mode = mcore.SolverMode_SPINNING
    settings.solver.max_iteration_bilateral = 25
    settings.solver.tolerance = 1e-4
    settings.solver.contact_force_model = chrono.ChSystemSMC.Hertz
    settings.collision.collision_envelope = 0.02
    settings.collision.narrowphase_algorithm = chrono.ChNarrowphase.Algorithm_MPR
    settings.collision.broadphase_grid = chrono.ChBroadphase.GridType_FIXED_DENSITY
    settings.collision.bins_per_axis = mcore.vec3(4, 5, 6)
    settings.collision.bins_per_axis.z = 7
    settings.collision.aabb_min = mcore.real3(-1, -2, -3)

    # Read back through a second access to the settings of the system
    settings = sys.GetSettings()
    if method == chrono.ChContactMethod_NSC:
        assert settings.solver.solver_type == mcore.SolverType_BB
    assert settings.solver.solver_mode == mcore.SolverMode_SPINNING
    assert settings.solver.max_iteration_bilateral == 25
    assert settings.solver.tolerance == pytest.approx(1e-4)
    assert settings.solver.contact_force_model == chrono.ChSystemSMC.Hertz
    assert settings.collision.collision_envelope == pytest.approx(0.02)
    assert settings.collision.narrowphase_algorithm == chrono.ChNarrowphase.Algorithm_MPR
    assert settings.collision.broadphase_grid == chrono.ChBroadphase.GridType_FIXED_DENSITY
    bins = settings.collision.bins_per_axis
    assert (bins.x, bins.y, bins.z) == (4, 5, 7)
    assert settings.collision.aabb_min.ToChVector() == chrono.ChVector3d(-1, -2, -3)


@pytest.mark.parametrize("method", [chrono.ChContactMethod_NSC, chrono.ChContactMethod_SMC])
def test_contact_forces(method):
    if method == chrono.ChContactMethod_SMC:
        sys = mcore.ChSystemMulticoreSMC()
        sys.GetSettings().solver.contact_force_model = chrono.ChSystemSMC.Hooke
        sys.GetSettings().solver.tangential_displ_mode = chrono.ChSystemSMC.OneStep
        sys.GetSettings().solver.use_material_properties = False

        material = chrono.ChContactMaterialSMC()
        material.SetYoungModulus(2e4)
        material.SetRestitution(0)
        material.SetFriction(0.4)
        material.SetAdhesion(0)
        material.SetKn(2e4)
        material.SetGn(5e2)
        material.SetKt(0)
        material.SetGt(0)
    else:
        sys = mcore.ChSystemMulticoreNSC()
        sys.GetSettings().solver.solver_mode = mcore.SolverMode_SLIDING
        sys.GetSettings().solver.max_iteration_normal = 0
        sys.GetSettings().solver.max_iteration_sliding = 100
        sys.GetSettings().solver.max_iteration_spinning = 0
        sys.ChangeSolverType(mcore.SolverType_APGD)

        material = chrono.ChContactMaterialNSC()
        material.SetRestitution(0)
        material.SetFriction(0.4)

    sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_MULTICORE)

    # Set number of threads
    sys.SetNumThreads(1)

    gravity = -9.81
    sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, gravity))
    sys.GetSettings().solver.tolerance = 1e-5
    sys.GetSettings().solver.max_iteration_bilateral = 100
    sys.GetSettings().solver.clamp_bilaterals = False
    sys.GetSettings().solver.bilateral_clamp_speed = 1000

    # Create the falling balls
    num_balls = 8
    radius = 0.5
    mass = 5.0
    pos = chrono.ChVector3d(0, 0, 1.1 * radius)
    total_weight = 0.0

    for i in range(num_balls):
        ball = chrono.ChBody()
        ball.SetMass(mass)
        ball.SetInertiaXX(chrono.ChVector3d(1, 1, 1) * (0.4 * mass * radius * radius))
        ball.SetPos(pos + chrono.ChVector3d(i * 2 * radius, i * 2 * radius, 0))
        ball.EnableCollision(True)
        ball.AddCollisionShape(chrono.ChCollisionShapeSphere(material, radius))
        sys.AddBody(ball)
        total_weight += ball.GetMass()

    total_weight *= gravity

    # Create container box
    ground = chrono.CreateBoxContainer(sys, material, chrono.ChVector3d(20, 20, 2 * radius), 0.1)

    end_time = 3.0    # total simulation time
    start_time = 0.5  # start check after this period
    time_step = 1e-3
    rtol = 1e-3       # validation relative error

    while sys.GetChTime() < end_time:
        sys.DoStepDynamics(time_step)

        # Contact force through the Chrono contact container
        sys.GetContactContainer().ComputeContactForces()
        contact_force = ground.GetContactForce()

        # Contact force through the Chrono::Multicore system
        sys.CalculateContactForces()
        body_force = sys.GetBodyContactForce(ground)

        if sys.GetChTime() > start_time:
            assert abs(1 - contact_force.z / total_weight) < rtol
            assert abs(1 - body_force.z / total_weight) < rtol
