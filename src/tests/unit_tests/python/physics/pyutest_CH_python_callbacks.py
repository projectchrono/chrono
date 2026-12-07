"""Lifetime of Python subclasses of Chrono classes handed to C++.

Chrono must keep such an object alive while it uses it, even when the script keeps no reference,
and must release it once its C++ owners are gone.
"""

import gc
import weakref

import pytest
import pychrono as chrono

STEP = 1e-3
END_TIME = 0.5


class Angle(chrono.ChFunction):
    def GetVal(self, t):
        return t * t


class Position(chrono.ChFunctionPosition):
    def GetPos(self, s):
        return chrono.ChVector3d(s, 0, 0)


class Rotation(chrono.ChFunctionRotation):
    def GetQuat(self, s):
        return chrono.QuatFromAngleZ(s)


def make_system():
    sys = chrono.ChSystemNSC()
    ground = chrono.ChBody()
    ground.SetFixed(True)
    sys.AddBody(ground)
    body = chrono.ChBody()
    sys.AddBody(body)
    return sys, ground, body


def add_motor(sys, body, ground, fun):
    motor = chrono.ChLinkMotorRotationAngle()
    motor.Initialize(body, ground, chrono.ChFramed())
    motor.SetAngleFunction(fun)
    sys.AddLink(motor)
    return motor


def add_imposed_motion(sys, body, ground, position=None, rotation=None):
    link = chrono.ChLinkMotionImposed()
    link.Initialize(body, ground, chrono.ChFramed())
    if position is not None:
        link.SetPositionFunction(position)
    if rotation is not None:
        link.SetRotationFunction(rotation)
    sys.AddLink(link)
    return link


def simulate(sys):
    while sys.GetChTime() < END_TIME - STEP / 2:
        sys.DoStepDynamics(STEP)


def test_function_without_python_reference():
    """A motor function created inline is still called after Python drops it."""
    sys, ground, body = make_system()
    motor = add_motor(sys, body, ground, Angle())
    gc.collect()
    simulate(sys)
    assert motor.GetMotorAngle() == pytest.approx(END_TIME**2, abs=1e-5)


def test_position_and_rotation_without_python_reference():
    sys, ground, body = make_system()
    add_imposed_motion(sys, body, ground, position=Position(), rotation=Rotation())
    gc.collect()
    simulate(sys)
    assert body.GetPos().x == pytest.approx(END_TIME, abs=1e-5)
    assert body.GetRot().GetCardanAnglesXYZ().z == pytest.approx(END_TIME, abs=1e-5)


@pytest.mark.parametrize("kind", ["function", "position", "rotation"])
def test_function_released_with_system(kind):
    """Chrono holds the Python object while the system uses it and releases it afterwards."""
    sys, ground, body = make_system()
    if kind == "function":
        fun = Angle()
        add_motor(sys, body, ground, fun)
    elif kind == "position":
        fun = Position()
        add_imposed_motion(sys, body, ground, position=fun)
    else:
        fun = Rotation()
        add_imposed_motion(sys, body, ground, rotation=fun)
    ref = weakref.ref(fun)
    del fun
    gc.collect()
    assert ref() is not None

    sys.DoStepDynamics(STEP)
    del sys, ground, body
    gc.collect()
    assert ref() is None


def test_function_shared_by_two_motors():
    sys, ground, body = make_system()
    body2 = chrono.ChBody()
    sys.AddBody(body2)
    fun = Angle()
    ref = weakref.ref(fun)
    motor1 = add_motor(sys, body, ground, fun)
    motor2 = add_motor(sys, body2, ground, fun)
    del fun

    sys.RemoveLink(motor1)
    del motor1
    gc.collect()
    assert ref() is not None

    simulate(sys)
    assert motor2.GetMotorAngle() == pytest.approx(END_TIME**2, abs=1e-5)

    del motor2, sys
    gc.collect()
    assert ref() is None


# -----------------------------------------------------------------------------
# Callbacks that Chrono stores and calls during the simulation
# -----------------------------------------------------------------------------


class SpringForce(chrono.ForceFunctor):
    calls = 0

    def evaluate(self, time, rest_length, length, vel, link):
        SpringForce.calls += 1
        return 0.0


class SpringTorque(chrono.TorqueFunctor):
    calls = 0

    def evaluate(self, time, rest_angle, angle, vel, link):
        SpringTorque.calls += 1
        return 0.0


class PushX(chrono.ChLoadCustom):
    """Constant force of magnitude FORCE along x on a body."""

    FORCE = 2.0

    def ComputeQ(self, state_x, state_w):
        self.load_Q.SetItem(0, PushX.FORCE)
        for i in range(1, 6):
            self.load_Q.SetItem(i, 0.0)

    def IsStiff(self):
        return False


class CountCollision(chrono.CustomCollisionCallback):
    calls = 0

    def OnCustomCollision(self, sys):
        CountCollision.calls += 1


def test_spring_functors_without_python_reference():
    sys, ground, body = make_system()
    tsda = chrono.ChLinkTSDA()
    tsda.Initialize(body, ground, False, chrono.ChVector3d(0, 0, 0), chrono.ChVector3d(1, 0, 0))
    tsda.RegisterForceFunctor(SpringForce())
    sys.AddLink(tsda)
    rsda = chrono.ChLinkRSDA()
    rsda.Initialize(body, ground, chrono.ChFramed())
    rsda.RegisterTorqueFunctor(SpringTorque())
    sys.AddLink(rsda)
    gc.collect()

    SpringForce.calls = 0
    SpringTorque.calls = 0
    simulate(sys)
    assert SpringForce.calls > 0
    assert SpringTorque.calls > 0


def test_custom_load_without_python_reference():
    sys, ground, body = make_system()
    sys.SetGravitationalAcceleration(chrono.ChVector3d(0, 0, 0))
    container = chrono.ChLoadContainer()
    sys.Add(container)
    container.Add(PushX(body))
    gc.collect()

    simulate(sys)
    # Body of unit mass, starting at rest: x = F t^2 / 2.
    assert body.GetPos().x == pytest.approx(PushX.FORCE * END_TIME**2 / 2, abs=2e-3)


def test_custom_collision_callback_without_python_reference():
    sys, ground, body = make_system()
    sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
    sys.RegisterCustomCollisionCallback(CountCollision())
    gc.collect()

    CountCollision.calls = 0
    simulate(sys)
    assert CountCollision.calls > 0


def register_with_system(kind):
    """Register a Python callback of the given kind with a new system.

    Returns the callback and the list of objects that hold it; the callback must be released once these are gone.
    """
    sys, ground, body = make_system()
    holders = [sys, ground, body]
    if kind == "force_functor":
        cb = SpringForce()
        link = chrono.ChLinkTSDA()
        link.Initialize(body, ground, False, chrono.ChVector3d(0, 0, 0), chrono.ChVector3d(1, 0, 0))
        link.RegisterForceFunctor(cb)
        sys.AddLink(link)
    elif kind == "torque_functor":
        cb = SpringTorque()
        link = chrono.ChLinkRSDA()
        link.Initialize(body, ground, chrono.ChFramed())
        link.RegisterTorqueFunctor(cb)
        sys.AddLink(link)
    elif kind == "custom_load":
        cb = PushX(body)
        container = chrono.ChLoadContainer()
        container.Add(cb)
        sys.Add(container)
    elif kind == "custom_collision":
        cb = CountCollision()
        sys.RegisterCustomCollisionCallback(cb)
    elif kind == "add_contact":
        cb = type("AddContact", (chrono.AddContactCallback,), {})()
        sys.GetContactContainer().RegisterAddContactCallback(cb)
    elif kind == "broadphase":
        cb = type("Broadphase", (chrono.BroadphaseCallback,), {})()
        sys.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
        sys.GetCollisionSystem().RegisterBroadphaseCallback(cb)
    elif kind == "iteration":
        cb = type("Iteration", (chrono.ChStaticNonLinearRheonomicAnalysis_IterationCallback,), {})()
        analysis = chrono.ChStaticNonLinearRheonomicAnalysis()
        analysis.SetCallbackIterationBegin(cb)
        holders.append(analysis)
    elif kind == "load_increment":
        cb = type("LoadIncrement", (chrono.ChStaticNonLinearAnalysisIncremental_LoadIncrementCallback,), {})()
        analysis = chrono.ChStaticNonLinearAnalysisIncremental()
        analysis.SetLoadIncrementCallback(cb)
        holders.append(analysis)
    elif kind == "add_body":
        cb = type("AddBody", (chrono.ChRandomShapeCreator_AddBodyCallback,), {})()
        creator = chrono.ChRandomShapeCreatorSpheres()
        creator.RegisterAddBodyCallback(cb)
        holders.append(creator)
    else:
        raise ValueError(kind)
    return cb, holders


@pytest.mark.parametrize(
    "kind",
    [
        "force_functor",
        "torque_functor",
        "custom_load",
        "custom_collision",
        "add_contact",
        "broadphase",
        "iteration",
        "load_increment",
        "add_body",
    ],
)
def test_callback_released_with_owner(kind):
    """Chrono holds a registered Python callback while its owner lives and releases it afterwards."""
    cb, holders = register_with_system(kind)
    ref = weakref.ref(cb)
    del cb
    gc.collect()
    assert ref() is not None

    del holders
    gc.collect()
    assert ref() is None
