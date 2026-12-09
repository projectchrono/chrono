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
// Demo code for using an electromechanical actuator specified as an external
// physics item with its own dynamics (described as a set of ODEs), stand-alone
// (not attached to bodies). The actuator moves a load vertically: the demo
// integrates the motion of the load under the actuator force and passes the
// actuator length and its rate back to the actuator. The model of the load
// includes the rotor inertia seen through the transmission, which a stand-alone
// actuator leaves to its caller.
//
// =============================================================================

#include <cmath>

#include "chrono/ChConfig.h"

#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChElectromechanicalActuator.h"
#include "chrono/functions/ChFunctionConstJerk.h"
#include "chrono/functions/ChFunctionLambda.h"

#include "chrono/solver/ChDirectSolverLS.h"

#include "chrono/input_output/ChWriterCSV.h"

#ifdef CHRONO_POSTPROCESS
    #include "chrono_postprocess/ChGnuPlot.h"
#endif

using namespace chrono;

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    // Create (if needed) output directory
    std::string out_dir = GetChronoOutputPath() + "DEMO_ELECTROMECHANICAL_ACTUATOR";
    if (!CreateOutputDirectory(std::filesystem::path(out_dir))) {
        std::cout << "Error creating directory " << out_dir << std::endl;
        return 1;
    }

    // Load moved by the actuator, with a weight close to the static load of the lift actuator in the paper
    double mass = 2400;
    double gravity = 9.81;

    ChSystemSMC sys;

    auto actuator = chrono_types::make_shared<ChElectromechanicalActuator>();

    // Speed reference: the motor turns by 375 rad to extend the actuator (by 0.148 m), then back to retract it, each
    // time with a double-S profile limited to 1600 rpm, 280 rad/s^2, and 2250 rad/s^3. The actuator input is the speed
    // reference divided by its maximum.
    double max_speed = actuator->Controller().GetMaxSpeed();
    ChFunctionConstJerk stage(0, 375, max_speed, 280, 2250);
    auto input = chrono_types::make_shared<ChFunctionLambda>([stage, max_speed](double t) {
        double extend = stage.GetDer(t - 1.0);
        double retract = -stage.GetDer(t - 6.0);
        return (extend + retract) / max_speed;
    });

    actuator->SetInputFunction(input);
    actuator->SetActuatorInitialLength(1.0);
    actuator->SetInitialLoad(mass * gravity);
    sys.Add(actuator);

    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
    sys.SetSolver(solver);
    solver->UseSparsityPatternLearner(true);
    solver->LockSparsityPattern(true);
    solver->SetVerbose(false);

    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto integrator = std::static_pointer_cast<chrono::ChTimestepperEulerImplicit>(sys.GetTimestepper());
    integrator->SetMaxIters(50);
    integrator->SetAbsTolerances(1e-4, 1e2);

    // Model of the load on the caller's side: (m + m_r) * s'' = F - m * g, where F is the actuator force and m_r the
    // rotor inertia reflected through the transmission. The load and the actuator are coupled explicitly, exchanging
    // the actuator force, length and length rate at every step; this coupling is stable for steps up to about 1 ms.
    double reflected_mass = actuator->GetReflectedMass();
    double s = 1.0;  // actuator length
    double sd = 0;   // actuator length rate

    double t_end = 11;
    double t_step = 5e-4;
    double t = 0;

    ChWriterCSV csv(" ");
    auto write_output = [&](double time, double force) {
        auto current = actuator->GetMotorCurrents();
        csv << time << input->GetVal(time) << actuator->GetMotorSpeedReference(time) << actuator->GetMotorSpeed();
        csv << s << sd << current.x() << current.y() << actuator->GetMotorTorque() << force;
        csv << actuator->GetMechanicalPower() << actuator->GetElectricalPower(time) << std::endl;
    };

    actuator->SetActuatorLength(s, sd);
    write_output(t, actuator->GetActuatorForce(t));

    while (t < t_end) {
        // Exchange data between the actuator and the load
        actuator->SetActuatorLength(s, sd);
        double force = actuator->GetActuatorForce(t);

        // Advance the actuator dynamics
        sys.DoStepDynamics(t_step);

        // Advance the motion of the load (semi-implicit Euler)
        double sdd = (force - mass * gravity) / (mass + reflected_mass);
        sd += t_step * sdd;
        s += t_step * sd;
        t += t_step;

        actuator->SetActuatorLength(s, sd);
        write_output(t, actuator->GetActuatorForce(t));
    }

    std::cout << "Final actuator length: " << s << " (initial: 1)" << std::endl;

    std::string out_file = out_dir + "/actuator.out";
    csv.WriteToFile(out_file);

#ifdef CHRONO_POSTPROCESS
    {
        postprocess::ChGnuPlot gplot(out_dir + "/speed.gpl");
        gplot.SetGrid();
        gplot.SetLabelX("time");
        gplot.SetLabelY("motor speed");
        gplot.SetOutputWindowTitle("Motor speed");
        gplot.Plot(out_file, 1, 3, "reference", " with lines lt 2 lw 2");
        gplot.Plot(out_file, 1, 4, "actual", " with lines lt 1 lw 2");
    }
    {
        postprocess::ChGnuPlot gplot(out_dir + "/length.gpl");
        gplot.SetGrid();
        gplot.SetLabelX("time");
        gplot.SetLabelY("actuator length");
        gplot.SetOutputWindowTitle("Actuator length");
        gplot.Plot(out_file, 1, 5, "", " with lines lt -1 lw 2");
    }
    {
        postprocess::ChGnuPlot gplot(out_dir + "/currents.gpl");
        gplot.SetGrid();
        gplot.SetLabelX("time");
        gplot.SetLabelY("stator currents");
        gplot.SetOutputWindowTitle("Stator currents");
        gplot.Plot(out_file, 1, 7, "i_d", " with lines lt 1 lw 2");
        gplot.Plot(out_file, 1, 8, "i_q", " with lines lt 2 lw 2");
    }
    {
        postprocess::ChGnuPlot gplot(out_dir + "/force.gpl");
        gplot.SetGrid();
        gplot.SetLabelX("time");
        gplot.SetLabelY("actuator force");
        gplot.SetOutputWindowTitle("Actuator force");
        gplot.Plot(out_file, 1, 10, "", " with lines lt -1 lw 2");
    }
#endif

    return 0;
}
