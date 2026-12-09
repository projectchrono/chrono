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
// Demo code for using an electromechanical actuator co-simulated with a simple
// crane multibody mechanical system. Pass any argument to run without run-time
// visualization.
//
// The rotor of the motor, seen through the transmission, acts as a large mass
// along the actuator axis (J / K_t^2, about 1.3e6 kg here). The actuator system
// cannot return its inertia force with the exchanged actuator force: that would
// require the actuator acceleration, and a lagged acceleration makes the coupling
// unstable. The crane system therefore carries this reflected mass, with an
// inerter (a ChActuatorTSDA given the reflected mass) between the actuator end
// points, which also applies the actuator force received from the actuator
// system. With the reflected mass on the multibody side, the explicit coupling is
// stable for data exchange steps up to about 1 ms.
//
// =============================================================================

#include <algorithm>
#include <cmath>

#include "chrono/ChConfig.h"

#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChActuatorTSDA.h"
#include "chrono/physics/ChElectromechanicalActuator.h"
#include "chrono/functions/ChFunctionConstJerk.h"
#include "chrono/functions/ChFunctionLambda.h"
#include "chrono/functions/ChFunctionSetpoint.h"

#include "chrono/solver/ChDirectSolverLS.h"

#include "chrono/input_output/ChWriterCSV.h"

#ifdef CHRONO_POSTPROCESS
    #include "chrono_postprocess/ChGnuPlot.h"
#endif

#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/assets/ChVisualSystem.h"
#ifdef CHRONO_IRRLICHT
    #include "chrono_irrlicht/ChVisualSystemIrrlicht.h"
using namespace chrono::irrlicht;
#endif
#ifdef CHRONO_VSG
    #include "chrono_vsg/ChVisualSystemVSG.h"
using namespace chrono::vsg3d;
#endif

using namespace chrono;

// -----------------------------------------------------------------------------

ChVisualSystem::Type vis_type = ChVisualSystem::Type::VSG;

double t_end = 20;

double t_step = 5e-4;
double t_step_cosim = 1 * t_step;

bool output = true;
double output_fps = 1000;

bool render = true;

// -----------------------------------------------------------------------------

class Crane {
  public:
    Crane(ChSystem& sys) : m_sys(sys) {
        m_point_ground = ChVector3d(std::sqrt(3.0) / 2, 0, 0);
        m_point_crane = ChVector3d(0, 0, 0);

        double crane_mass = 500;
        double crane_length = 1.0;
        double crane_angle = CH_PI / 6;
        ChVector3d crane_pos(0.5 * crane_length * std::cos(crane_angle), 0, 0.5 * crane_length * std::sin(crane_angle));

        double pend_length = 0.3;
        double pend_mass = 100;
        ChVector3d pend_pos = 2.0 * crane_pos + ChVector3d(0, 0, -pend_length);

        auto connection_sph = chrono_types::make_shared<ChVisualShapeSphere>(0.02);
        connection_sph->SetColor(ChColor(0.7f, 0.3f, 0.3f));

        // Estimate initial required force (moment balance about crane pivot)
        auto Gacc = sys.GetGravitationalAcceleration();
        auto Gtorque = Vcross(crane_mass * Gacc, crane_pos) + Vcross(pend_mass * Gacc, pend_pos);
        auto dir = (crane_pos - m_point_ground).GetNormalized();
        m_F0 = Gtorque.Length() / Vcross(dir, crane_pos).Length();

        // Create bodies
        auto ground = chrono_types::make_shared<ChBody>();
        ground->SetFixed(true);
        ground->AddVisualShape(connection_sph, ChFrame<>());
        ground->AddVisualShape(connection_sph, ChFrame<>(m_point_ground, QUNIT));
        sys.AddBody(ground);

        auto crane = chrono_types::make_shared<ChBody>();
        crane->SetMass(crane_mass);
        crane->SetPos(crane_pos);
        crane->SetRot(QuatFromAngleY(-crane_angle));
        crane->AddVisualShape(connection_sph, ChFrame<>(m_point_crane, QUNIT));
        crane->AddVisualShape(connection_sph, ChFrame<>(ChVector3d(crane_length / 2, 0, 0), QUNIT));
        auto crane_cyl = chrono_types::make_shared<ChVisualShapeCylinder>(0.015, crane_length);
        crane->AddVisualShape(crane_cyl, ChFrame<>(VNULL, QuatFromAngleY(CH_PI_2)));
        sys.AddBody(crane);

        auto ball = chrono_types::make_shared<ChBody>();
        ball->SetMass(pend_mass);
        ball->SetPos(pend_pos);
        auto ball_sph = chrono_types::make_shared<ChVisualShapeSphere>(0.04);
        ball->AddVisualShape(ball_sph);
        auto ball_cyl = chrono_types::make_shared<ChVisualShapeCylinder>(0.005, pend_length);
        ball->AddVisualShape(ball_cyl, ChFrame<>(ChVector3d(0, 0, pend_length / 2), QUNIT));
        sys.AddBody(ball);

        // Create joints
        auto rev_joint = chrono_types::make_shared<ChLinkRevolute>();
        rev_joint->Initialize(ground, crane, ChFrame<>(VNULL, QuatFromAngleX(CH_PI_2)));
        sys.AddLink(rev_joint);

        auto sph_joint = chrono_types::make_shared<ChLinkLockSpherical>();
        sph_joint->Initialize(crane, ball, ChFrame<>(2.0 * crane_pos, QUNIT));
        sys.AddLink(sph_joint);

        // Stand-in for the actuator: applies the actuator force received from the actuator system and carries the
        // reflected mass of the motor rotor
        m_actuator = chrono_types::make_shared<ChActuatorTSDA>();
        m_actuator->Connect(ground, crane, true, m_point_ground, m_point_crane);
        m_actuator->AddVisualShape(chrono_types::make_shared<ChVisualShapeSegment>());
        sys.Add(m_actuator);

        // Set solver and integrator
        auto solver = chrono_types::make_shared<ChSolverSparseQR>();
        sys.SetSolver(solver);
        solver->UseSparsityPatternLearner(true);
        solver->LockSparsityPattern(true);
        solver->SetVerbose(false);

        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
        auto integrator = std::static_pointer_cast<chrono::ChTimestepperEulerImplicit>(sys.GetTimestepper());
        integrator->SetMaxIters(50);
        integrator->SetAbsTolerances(1e-4, 1e2);
    }

    double GetInitialLoad() const { return m_F0; }

    // Set the reflected mass of the actuator (before the first step)
    void SetReflectedMass(double mass) { m_actuator->SetReflectedMass(mass); }

    void GetActuatorLength(double& s, double& sd) const {
        s = m_actuator->GetActuatorLength();
        sd = m_actuator->GetActuatorVelocity();
    }

    void SetActuatorForce(double f) { m_actuator->SetConstantForce(f); }

    void SetStep(double step) { m_step = step; }

    void Advance(double step) {
        double t = 0;
        while (t < step) {
            double h = std::min(m_step, step - t);
            m_sys.DoStepDynamics(h);
            t += h;
        }
    }

  private:
    ChSystem& m_sys;
    std::shared_ptr<ChActuatorTSDA> m_actuator;
    ChVector3d m_point_ground;
    ChVector3d m_point_crane;
    double m_F0;
    double m_step;
};

class Actuator {
  public:
    Actuator(ChSystem& sys, double s0, double F0) : m_sys(sys) {
        m_actuation = chrono_types::make_shared<ChFunctionSetpoint>();

        // Construct the electromechanical actuator
        m_actuator = chrono_types::make_shared<ChElectromechanicalActuator>();
        m_actuator->SetInputFunction(m_actuation);
        m_actuator->SetActuatorInitialLength(s0);
        m_actuator->SetInitialLoad(F0);
        sys.Add(m_actuator);

        // Set solver and integrator
        auto solver = chrono_types::make_shared<ChSolverSparseQR>();
        sys.SetSolver(solver);
        solver->UseSparsityPatternLearner(true);
        solver->LockSparsityPattern(true);
        solver->SetVerbose(false);

        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
        auto integrator = std::static_pointer_cast<chrono::ChTimestepperEulerImplicit>(sys.GetTimestepper());
        integrator->SetMaxIters(50);
        integrator->SetAbsTolerances(1e-4, 1e2);
    }

    double GetReflectedMass() const { return m_actuator->GetReflectedMass(); }
    double GetMaxSpeed() { return m_actuator->Controller().GetMaxSpeed(); }

    void SetActuation(double time, double Uref) { m_actuation->SetSetpoint(Uref, time); }
    void SetActuatorLength(double s, double sd) { m_actuator->SetActuatorLength(s, sd); }

    void SetStep(double step) { m_step = step; }

    void Advance(double step) {
        double t = 0;
        while (t < step) {
            double h = std::min(m_step, step - t);
            m_sys.DoStepDynamics(h);
            t += h;
        }
    }

    double GetActuatorForce(double time) const { return m_actuator->GetActuatorForce(time); }
    double GetMotorSpeedReference(double time) const { return m_actuator->GetMotorSpeedReference(time); }
    double GetMotorSpeed() const { return m_actuator->GetMotorSpeed(); }
    ChVector2d GetMotorCurrents() const { return m_actuator->GetMotorCurrents(); }
    double GetMotorTorque() const { return m_actuator->GetMotorTorque(); }

  private:
    ChSystem& m_sys;
    std::shared_ptr<ChElectromechanicalActuator> m_actuator;
    std::shared_ptr<ChFunctionSetpoint> m_actuation;
    double m_step;
};

// -----------------------------------------------------------------------------

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    if (argc > 1)
        render = false;

    // Create (if needed) output directory
    std::string out_dir = GetChronoOutputPath() + "DEMO_ELECTROMECHANICAL_CRANE_COSIM";
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return 1;
    }

    // Create the two Chrono systems
    ChSystemSMC sysMBS;
    ChSystemSMC sysEMA;
    sysMBS.SetGravitationalAcceleration(ChVector3d(0, 0, -9.8));
    sysEMA.SetGravitationalAcceleration(ChVector3d(0, 0, -9.8));

    // Construct the crane multibody system
    Crane crane(sysMBS);
    crane.SetStep(t_step);
    double s0, sd0;
    crane.GetActuatorLength(s0, sd0);
    double F0 = crane.GetInitialLoad();

    // Construct the electromechanical actuator system
    Actuator actuator(sysEMA, s0, F0);
    actuator.SetStep(t_step);

    // The crane system carries the reflected mass of the motor rotor
    crane.SetReflectedMass(actuator.GetReflectedMass());

    // Speed reference, repeated every 10 s: the motor turns by 375 rad to extend the actuator (by 0.148 m, raising the
    // crane), then back to retract it, each time with a double-S profile limited to 1600 rpm, 280 rad/s^2, and
    // 2250 rad/s^3. The actuator input is the speed reference divided by its maximum.
    double max_speed = actuator.GetMaxSpeed();
    ChFunctionConstJerk stage(0, 375, max_speed, 280, 2250);
    auto actuation = chrono_types::make_shared<ChFunctionLambda>([stage, max_speed](double t) {
        double t_cycle = std::fmod(t, 10.0);
        double extend = stage.GetDer(t_cycle - 1.0);
        double retract = -stage.GetDer(t_cycle - 6.0);
        return (extend + retract) / max_speed;
    });

    // Create the run-time visualization system
#ifndef CHRONO_IRRLICHT
    if (vis_type == ChVisualSystem::Type::IRRLICHT)
        vis_type = ChVisualSystem::Type::VSG;
#endif
#ifndef CHRONO_VSG
    if (vis_type == ChVisualSystem::Type::VSG)
        vis_type = ChVisualSystem::Type::IRRLICHT;
#endif

    std::shared_ptr<ChVisualSystem> vis;
    if (render) {
        switch (vis_type) {
            case ChVisualSystem::Type::IRRLICHT: {
#ifdef CHRONO_IRRLICHT
                auto vis_irr = chrono_types::make_shared<ChVisualSystemIrrlicht>();
                vis_irr->SetWindowSize(800, 600);
                vis_irr->SetWindowTitle("Electromechanical actuator co-simulation demo");
                vis_irr->SetCameraVertical(CameraVerticalDir::Z);
                vis_irr->SetBackgroundColor(ChColor(0.37f, 0.50f, 0.60f));
                vis_irr->Initialize();
                vis_irr->AddCamera(ChVector3d(0.5, -1, 0.5), ChVector3d(0.5, 0, 0.5));
                vis_irr->AddLogo();
                vis_irr->AddTypicalLights();
                vis_irr->AttachSystem(&sysMBS);

                vis = vis_irr;
#endif
                break;
            }
            default:
            case ChVisualSystem::Type::VSG: {
#ifdef CHRONO_VSG
                auto vis_vsg = chrono_types::make_shared<ChVisualSystemVSG>();
                vis_vsg->AttachSystem(&sysMBS);
                vis_vsg->SetWindowTitle("Electromechanical actuator co-simulation demo");
                vis_vsg->SetBackgroundColor(ChColor(0.37f, 0.50f, 0.60f));
                vis_vsg->SetCameraVertical(CameraVerticalDir::Z);
                vis_vsg->AddCamera(ChVector3d(0.5, -2, 0.5), ChVector3d(0.5, 0, 0.5));
                vis_vsg->SetWindowSize(1280, 800);
                vis_vsg->SetWindowPosition(100, 100);
                vis_vsg->SetCameraAngleDeg(40.0);
                vis_vsg->SetLightIntensity(1.0f);
                vis_vsg->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
                vis_vsg->EnableShadows();
                vis_vsg->Initialize();

                vis = vis_vsg;
#endif
                break;
            }
        }
    }

    // Initialize combined output
    ChWriterCSV csv(" ");
    double F;   // actuator force
    double s;   // actuator length
    double sd;  // actuator length rate
    auto write_output = [&](double time, double Uref) {
        auto current = actuator.GetMotorCurrents();
        csv << time << s << sd << actuator.GetMotorSpeedReference(time) << actuator.GetMotorSpeed();
        csv << current.x() << current.y() << actuator.GetMotorTorque() << F << Uref << std::endl;
    };
    crane.GetActuatorLength(s, sd);
    F = actuator.GetActuatorForce(0);
    write_output(0, 0);

    // Simulation loop
    double t = 0;
    int output_frame = 1;

    ChTimer timer;
    timer.start();
    while (t <= t_end) {
        if (render) {
            if (!vis->Run())
                break;
            vis->BeginScene();
            vis->Render();
            vis->EndScene();
        }

        // Apply actuation
        double Uref = actuation->GetVal(t);
        actuator.SetActuation(t, Uref);

        // Exchange information between systems
        crane.GetActuatorLength(s, sd);
        F = actuator.GetActuatorForce(t);
        crane.SetActuatorForce(F);
        actuator.SetActuatorLength(s, sd);

        // Advance dynamics of both systems
        crane.Advance(t_step_cosim);
        actuator.Advance(t_step_cosim);
        t += t_step_cosim;

        // Save output
        if (output && t >= output_frame / output_fps) {
            write_output(t, Uref);
            output_frame++;
        }
    }
    timer.stop();
    auto RTF = timer() / t;
    std::cout << "sim time: " << t << "  RTF: " << RTF << std::endl;

    if (output) {
        std::string out_file = out_dir + "/electromechanical_crane.out";
        csv.WriteToFile(out_file);

#ifdef CHRONO_POSTPROCESS
        {
            postprocess::ChGnuPlot gplot(out_dir + "/displ.gpl");
            gplot.SetOutputWindowTitle("Actuator length");
            gplot.SetCanvasSize(800, 640);
            gplot.SetGrid();
            gplot.SetLegend("left bottom");
            gplot.SetLabelX("time");
            gplot.SetLabelY("s , sd");
            gplot.SetRangeX(0, t_end);
            gplot.Plot(out_file, 1, 2, "s", " with lines lt 1 lw 2");
            gplot.Plot(out_file, 1, 3, "sd", " with lines lt 2 lw 2");
        }
        {
            postprocess::ChGnuPlot gplot(out_dir + "/speed.gpl");
            gplot.SetOutputWindowTitle("Motor speed");
            gplot.SetCanvasSize(800, 640);
            gplot.SetGrid();
            gplot.SetLabelX("time");
            gplot.SetLabelY("motor speed");
            gplot.SetRangeX(0, t_end);
            gplot.Plot(out_file, 1, 4, "reference", " with lines lt 2 lw 2");
            gplot.Plot(out_file, 1, 5, "actual", " with lines lt 1 lw 2");
        }
        {
            postprocess::ChGnuPlot gplot(out_dir + "/force.gpl");
            gplot.SetOutputWindowTitle("Actuator force");
            gplot.SetCanvasSize(800, 640);
            gplot.SetGrid();
            gplot.SetLabelX("time");
            gplot.SetLabelY("actuator force");
            gplot.SetRangeX(0, t_end);
            gplot.Plot(out_file, 1, 9, "", " with lines lt -1 lw 2");
        }
#endif
    }

    return 0;
}
