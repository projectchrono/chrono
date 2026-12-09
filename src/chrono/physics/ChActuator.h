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
//
// Base classes for linear and rotational actuators between two bodies.
//
// =============================================================================

#ifndef CH_ACTUATOR_H
#define CH_ACTUATOR_H

#include "chrono/physics/ChExternalDynamicsODE.h"
#include "chrono/physics/ChBody.h"
#include "chrono/functions/ChFunction.h"

namespace chrono {

/// Base class for the linear and rotational actuators acting between two bodies.
/// An actuator can be attached between two bodies, in which case the actuator position (a length or an angle) and its
/// rate of change are inferred from the states of those two bodies. Alternatively, an actuator can be instantiated
/// stand-alone (e.g., for use in co-simulation), in which case the actuator position and rate must be provided from
/// outside. For generality, ChActuator allows internal actuator dynamics (hence, external to Chrono).
/// By default, this base class assumes no internal actuator states.
/// See ChLinearActuator and ChRotationalActuator.
class ChApi ChActuator : public ChExternalDynamicsODE {
  public:
    virtual ~ChActuator() {}

    /// Set the actuation function.
    /// This function should return an actuator input, normalized to the interval [-1,1].
    void SetInputFunction(std::shared_ptr<ChFunction> fun) { ref_fun = fun; }

    /// Get current actuator input.
    /// Evaluate the provided actuator input function and clamp return value to [-1,1]. Without an input function, the
    /// input is zero.
    double GetInput(double t) const;

    /// Deprecated: a stand-alone actuator (with actuator position and rate provided from the outside) no longer
    /// requires a call to Initialize(), as the containing system initializes it automatically.
    using ChExternalDynamicsODE::Initialize;

  protected:
    ChActuator();

    /// Initialization phase 1: size the internal states and, if used, set up the coupling KRM block.
    virtual void SetupInitial() override;

    // Interface to ChExternalDynamicsODE -- default implementation assumes no internal dynamics

    /// Set number of internal states.
    /// The default implementation of this base class assumes no internal dynamics.
    virtual unsigned int GetNumStates() const override { return 0; }

    /// Set the initial conditions for internal states.
    /// The default implementation of this base class assumes no internal dynamics.
    virtual void SetInitialConditions(ChVectorDynamic<>& y0) override {}

    /// Calculate the right-hand side for internal dynamics.
    /// The default implementation of this base class assumes no internal dynamics.
    virtual void CalculateRHS(double time, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs) override {}

    /// Load generalized forces.
    virtual void IntLoadResidual_F(const unsigned int off, ChVectorDynamic<>& R, const double c) override final;

    /// Insert the optional coupling KRM block if a derived class uses it.
    virtual void InjectKRMMatrices(ChSystemDescriptor& descriptor) override final;

    /// Load the ChExternalDynamicsODE KRM block and, if used, the coupling KRM block.
    virtual void LoadKRMMatrices(double Kfactor, double Rfactor, double Mfactor) override final;

    // Coupling between connected bodies

    /// Enable use of a coupling KRM block.
    /// If enabled, the coupling KRM block depends on the variables of the two connected bodies. In that case, the
    /// derived class must provide an implementation for the ComputeCouplingKRM function.
    /// Note that this feature can be used only if the actuator is attached (i.e., Connect was invoked). The block is
    /// set up during initialization, so this function is called after all actuator parameters are set.
    virtual bool EnableCouplingKRM() { return false; }

    /// Compute the coupling KRM block, if used.
    virtual void ComputeCouplingKRM(ChMatrixRef H, double Kfactor, double Rfactor, double Mfactor) {
        if (m_KRM_coupling.GetNumVariables() > 0)
            throw std::runtime_error("ERROR: Derived actuator class does not provide ComputeCouplingKRM");
    }

    // Member variables

    bool is_attached;            ///< true if actuator attached to bodies
    ChBody* m_body1;             ///< first connected body
    ChBody* m_body2;             ///< second connected body
    ChVectorDynamic<> m_Qforce;  ///< generalized forcing terms

    std::shared_ptr<ChFunction> ref_fun;  ///< actuation function

    bool calculate_consistent_IC;  ///< solve initialization nonlinear system

    ChKRMBlock m_KRM_coupling;  ///< optional KRM block, coupling the two connected bodies
};

/// Base class for a linear actuator acting between two bodies.
/// An actuator can be attached between two bodies, in which case the actuator length and length rate of change
/// are inferred from the states of those two bodies. Alternatively, an actuator can be instantiated stand-alone
/// (e.g., for use in co-simulation), in which case the actuator length and rate must be provided from outside.
///
/// Reflected mass:
///   A derived class can report a mass that moves with the actuator length (see GetReflectedMass), such as the rotor
///   of an electric motor that drives the actuator through a screw. For an actuator attached to bodies, this mass
///   enters the mass matrix of the system, and the force on the bodies is F - m * s'', where F is the actuator force
///   (see GetActuatorForce) and s'' is the second time derivative of the actuator length. A stand-alone actuator cannot
///   account for it: the caller receives F only, and its own model must carry the reflected mass (for example, with a
///   ChActuatorTSDA given the same reflected mass).
///
/// Visualization:
///   A linear actuator is usually drawn with a point-to-point shape in its own visual model, such as a
///   ChVisualShapeSegment between its end points. Optionally, its two parts (for example the cylinder and the rod of a
///   hydraulic actuator) can be drawn with shapes added to two visual carriers, one moving with each end point (see
///   GetVisualCarrier1 and GetVisualCarrier2). Both carrier frames have their X axis along the actuator, from end point
///   1 toward end point 2, and their Z axis along the component perpendicular to it of a reference direction fixed in
///   body 1 (see SetVisualCarrierDirection); the origin of each frame is at its end point. For an actuator not attached
///   to bodies, end point 1 is at the origin of the absolute frame and end point 2 at the actuator length along its X
///   axis. The carriers do not affect the dynamics. They are drawn by Chrono::VSG and exported to Blender by
///   ChBlender (Chrono::Postprocess).
class ChApi ChLinearActuator : public ChActuator {
  public:
    virtual ~ChLinearActuator() {}

    /// Set actuator initial length.
    /// This value is used only for an actuator not attached to bodies. For a connected actuator, the initial length is
    /// inferred from the initial body positions.
    void SetActuatorInitialLength(double len);

    /// Set initial loading force.
    /// If provided, this value is used in calculating consistent initial conditions.
    void SetInitialLoad(double initial_load);

    /// Initialize this actuator by connecting it between the two specified bodies.
    void Connect(std::shared_ptr<ChBody> body1,  ///< first connected body
                 std::shared_ptr<ChBody> body2,  ///< second connected body
                 bool local,                     ///< true if locations given in body local frames
                 ChVector3d loc1,                ///< location of connection point on body 1
                 ChVector3d loc2                 ///< location of connection point on body 2
    );

    /// Get the endpoint location on 1st body (expressed in absolute coordinate system).
    /// Returns a zero location if the actuator is not attached to bodies.
    ChVector3d GetPoint1Abs() const { return m_aloc1; }

    /// Get the endpoint location on 2nd body (expressed in absolute coordinate system).
    /// Returns a zero location if the actuator is not attached to bodies.
    ChVector3d GetPoint2Abs() const { return m_aloc2; }

    /// Set the current actuator length and rate of change.
    /// Can be used in a co-simulation interface.
    void SetActuatorLength(double len, double vel);

    /// Get the current actuator length.
    double GetActuatorLength() const { return s; }

    /// Get the current rate of change of the actuator length.
    double GetActuatorVelocity() const { return sd; }

    /// Get the current second time derivative of the actuator length.
    /// For an actuator attached to bodies, the value is evaluated from the body accelerations of the last step. It is
    /// zero for a stand-alone actuator.
    double GetActuatorAcceleration() const;

    /// Get the actuator force at the specified time.
    /// Can be used in a co-simulation interface. The force does not include the inertia force of a reflected mass.
    virtual double GetActuatorForce(double time) = 0;

    /// Get the mass reflected along the actuator axis (default: 0).
    /// See the class description. A derived class returning a positive value must do so from initialization on.
    virtual double GetReflectedMass() const { return 0; }

    /// Get the visual carrier that moves with end point 1.
    /// Shapes added to the carrier (see ChObj::AddVisualShape) move rigidly with it. See the class description.
    std::shared_ptr<ChObj> GetVisualCarrier1() const { return m_carrier1; }

    /// Get the visual carrier that moves with end point 2.
    /// Shapes added to the carrier (see ChObj::AddVisualShape) move rigidly with it. See the class description.
    std::shared_ptr<ChObj> GetVisualCarrier2() const { return m_carrier2; }

    /// Set the reference direction for the frames of the visual carriers (fixed in body 1, in its local frame).
    /// The Z axis of both carrier frames is along the component of this direction perpendicular to the actuator. By
    /// default, Connect selects the axis of body 1 most nearly perpendicular to the actuator, which in a planar mechanism
    /// is the pin axis.
    void SetVisualCarrierDirection(const ChVector3d& dir);

  protected:
    ChLinearActuator();

    /// Update the physics item at current state.
    virtual void Update(double time, UpdateFlags update_flags) override final;

    /// Update the actuator length and its rate, with their dependence on the body states, from the connected bodies.
    void UpdateKinematics();

    /// Enable the coupling KRM block if the actuator has a reflected mass.
    /// A derived class that uses the coupling KRM block for other terms must keep it enabled in that case.
    virtual bool EnableCouplingKRM() override { return GetReflectedMass() > 0; }

    /// Load the coupling KRM block with the mass matrix of the reflected mass.
    /// A derived class that adds other terms to the block must call this function first.
    virtual void ComputeCouplingKRM(ChMatrixRef H, double Kfactor, double Rfactor, double Mfactor) override;

    /// Add the product of the mass matrix (internal states and reflected mass) with the given vector to the residual.
    virtual void IntLoadResidual_Mv(const unsigned int off, ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) override final;

    /// Add the diagonal of the lumped mass matrix (internal states and reflected mass).
    virtual void IntLoadLumpedMass_Md(const unsigned int off, ChVectorDynamic<>& Md, double& err, const double c) override final;

    ChVector3d m_loc1;   ///< point on body 1 (local frame)
    ChVector3d m_loc2;   ///< point on body 2 (local frame)
    ChVector3d m_aloc1;  ///< point on body 1 (global frame)
    ChVector3d m_aloc2;  ///< point on body 2 (global frame)

    double s_0;  ///< initial actuator length [m]
    double s;    ///< current actuator length [m]
    double sd;   ///< current actuator speed [m/s]

    double F0;  ///< estimated initial loading force

    ChVectorN<double, 12> m_length_jac;  ///< Jacobian of the length rate with respect to the body velocities
    double m_quad_accel;                 ///< quadratic velocity term of the length acceleration

  private:
    /// Object whose visual model moves with one end of the actuator.
    class VisualCarrier : public ChObj {
      public:
        virtual VisualCarrier* Clone() const override { return new VisualCarrier(*this); }
        virtual ChFrame<> GetVisualModelFrame(unsigned int nclone = 0) const override { return m_frame; }

        ChFrame<> m_frame;  ///< carrier frame (absolute)
    };

    /// Update the frames of the visual carriers and, if requested, their visual models.
    void UpdateVisualCarriers(double time, UpdateFlags update_flags);

    std::shared_ptr<VisualCarrier> m_carrier1;  ///< visual carrier moving with end point 1
    std::shared_ptr<VisualCarrier> m_carrier2;  ///< visual carrier moving with end point 2
    ChVector3d m_carrier_dir;                   ///< reference direction of the carrier frames (body 1 frame)
    bool m_carrier_dir_set;                     ///< true if the reference direction was set by the user
};

/// Base class for a rotational actuator acting between two bodies.
/// An actuator can be attached between two bodies, in which case the actuator angle and angle rate of change
/// are inferred from the states of those two bodies. Alternatively, an actuator can be instantiated stand-alone
/// (e.g., for use in co-simulation), in which case the actuator angle and rate must be provided from outside.
class ChApi ChRotationalActuator : public ChActuator {
  public:
    virtual ~ChRotationalActuator() {}

    /// Set actuator initial angle.
    /// This value is used only for an actuator not attached to bodies. For a connected actuator, the initial angle is
    /// inferred from the initial body positions.
    void SetActuatorInitialAngle(double angle);

    /// Set initial loading torque.
    /// If provided, this value is used in calculating consistent initial conditions.
    void SetInitialLoad(double initial_load);

    /// Initialize this actuator by connecting it between the two specified bodies.
    void Connect(std::shared_ptr<ChBody> body1,  ///< first connected body
                 std::shared_ptr<ChBody> body2,  ///< second connected body
                 const ChFrame<>& frame          ///< actuator frame orientation (in absolute reference frame)
    );

    /// Set the current actuator angle and rate of change.
    /// Can be used in a co-simulation interface.
    void SetActuatorAngle(double angle, double ang_vel);

    /// Get the current actuator angle, including full revolutions.
    /// For an actuator attached to bodies, the angle accumulates the full turns of body 2 relative to body 1.
    double GetActuatorAngle() const { return CH_2PI * m_turns + a; }

    /// Get the current actuator torque.
    /// A positive torque turns body 2 relative to body 1 in the positive direction about the actuator axis; for an
    /// actuator attached to bodies, the torque acts on body 2 and its reaction on body 1.
    /// Can be used in a co-simulation interface.
    virtual double GetActuatorTorque(double time) = 0;

  protected:
    ChRotationalActuator();

    /// Update the physics item at current state.
    virtual void Update(double time, UpdateFlags update_flags) override final;

    double a_0;  ///< initial actuator angle [rad]
    double a;    ///< current actuator angle, without the full turns counted internally (see GetActuatorAngle) [rad]
    double ad;   ///< current actuator angular speed [rad/s]

    double T0;  ///< estimated initial loading torque

  private:
    void CalcAngle();
    void AdjustAngle();

    // Joint frame orientations (in body local frames)
    ChCoordsys<> m_csys1;  ///< joint frame orientation on body 1
    ChCoordsys<> m_csys2;  ///< joint frame orientation on body 2
    ChVector3d m_axis;     ///< RSDA axis (expressed in absolute frame)
    int m_turns;           ///< number of revolutions
    double m_last_angle;   ///< angle at previous evaluation
};

}  // end namespace chrono

#endif
