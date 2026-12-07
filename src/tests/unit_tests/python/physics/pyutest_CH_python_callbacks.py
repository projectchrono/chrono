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
