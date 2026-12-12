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
// Chrono::Multicore demo using the NSC method for frictional contact.
//
// The model simulated here consists of a number of spherical objects falling
// in a fixed container.
//
// The global reference frame has Z up.
// Supports both VSG and Irrlicht.
//
// =============================================================================

using System;
using static ChronoGlobals;
using static chrono;

namespace ChronoDemo
{
    internal class Program
    {
        // Tilt angle (about global Y axis) of the container
        static double tilt_angle = CH_PI / 20;

        // Number of balls: (2 * count_X + 1) * (2 * count_Y + 1)
        static int count_X = 2;
        static int count_Y = 2;

        // Create a bin consisting of five boxes attached to the ground
        static ChBody AddContainer(ChSystemMulticoreNSC sys)
        {
            // Create a common material
            ChContactMaterialNSC mat = new ChContactMaterialNSC();
            mat.SetFriction(0.4f);

            // Create the containing bin (4 x 4 x 1)
            ChBody bin = new ChBody();
            bin.SetMass(1);
            bin.SetPos(new ChVector3d(0, 0, 0));
            bin.SetRot(QuatFromAngleY(tilt_angle));
            bin.EnableCollision(true);
            bin.SetFixed(true);

            AddBoxContainer(bin, mat,
                            new ChFramed(new ChVector3d(0, 0, 0.5), QUNIT),
                            new ChVector3d(4, 4, 1), 0.2,
                            new ChVector3i(2, 2, -1));

            sys.AddBody(bin);
            return bin;
        }

        // Create the falling spherical objects in a uniform rectangular grid
        static void AddFallingBalls(ChSystemMulticoreNSC sys)
        {
            // Common material
            ChContactMaterialNSC ballMat = new ChContactMaterialNSC();
            ballMat.SetFriction(0.4f);

            // Create the falling balls
            double mass = 1;
            double radius = 0.15;
            double inertia = (2.0 / 5.0) * mass * radius * radius;

            for (int ix = -count_X; ix <= count_X; ix++)
            {
                for (int iy = -count_Y; iy <= count_Y; iy++)
                {
                    ChBody ball = new ChBody();
                    ball.SetMass(mass);
                    ball.SetInertiaXX(new ChVector3d(inertia, inertia, inertia));
                    ball.SetPos(new ChVector3d(0.4 * ix, 0.4 * iy, 1));
                    ball.SetFixed(false);
                    ball.EnableCollision(true);

                    AddSphereGeometry(ball, ballMat, radius);

                    sys.AddBody(ball);
                }
            }
        }

        // Create the run-time visualization system
        static ChVisualSystem CreateVisualizationSystem(ChSystemMulticoreNSC sys)
        {
#if CHRONO_VSG
            ChVisualSystemVSG vis = new ChVisualSystemVSG();
            vis.AttachSystem(sys);
            vis.SetWindowTitle("[C#] Balls NSC - VSG");
            vis.SetCameraVertical(CameraVerticalDir.Z);
            vis.AddCamera(new ChVector3d(2, -4, 4), new ChVector3d(0, 0, 0));
            vis.SetWindowSize(new ChVector2i(1280, 720));
            vis.SetBackgroundColor(new ChColor(0.8f, 0.85f, 0.9f));
            vis.EnableSkyTexture(SkyMode.BOX);
            vis.SetCameraAngleDeg(40.0);
            vis.SetLightIntensity(1.0f);
            vis.SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
            vis.EnableShadows();
            vis.Initialize();

            Console.WriteLine("Using VSG visualization");
            return vis;
#elif CHRONO_IRRLICHT
            ChVisualSystemIrrlicht vis = new ChVisualSystemIrrlicht();
            vis.SetWindowSize(1280, 720);
            vis.SetWindowTitle("[C#] Balls NSC - Irrlicht");
            vis.SetCameraVertical(CameraVerticalDir.Z);
            vis.Initialize();
            vis.AddLogo();
            vis.AddSkyBox();
            vis.AddTypicalLights();
            vis.AddCamera(new ChVector3d(2, -4, 4));
            vis.AttachSystem(sys);

            Console.WriteLine("Using Irrlicht visualization");
            return vis;
#else
            Console.WriteLine("Error: No visualization system available!");
            Environment.Exit(1);
            return null;
#endif
        }

        static void Main(string[] args)
        {
            Console.WriteLine("Copyright (c) 2026 projectchrono.org");
            Console.WriteLine("Chrono version: " + CHRONO_VERSION);

            // Set the path to the Chrono data files
            SetChronoDataPath(CHRONO_DATA_DIR);

            // Simulation parameters
            double gravity = 9.81;
            double time_step = 1e-3;
            uint max_iteration = 300;
            double tolerance = 1e-3;

            // Create system
            ChSystemMulticoreNSC sys = new ChSystemMulticoreNSC();
            sys.SetCollisionSystemType(ChCollisionSystem.Type.MULTICORE);

            // Set number of threads
            sys.SetNumThreads(8);

            // Set gravitational acceleration
            sys.SetGravitationalAcceleration(new ChVector3d(0, 0, -gravity));

            // Set solver parameters
            settings_container settings = sys.GetSettings();
            settings.solver.solver_mode = SolverMode.SLIDING;
            settings.solver.max_iteration_normal = max_iteration / 3;
            settings.solver.max_iteration_sliding = max_iteration / 3;
            settings.solver.max_iteration_spinning = 0;
            settings.solver.max_iteration_bilateral = max_iteration / 3;
            settings.solver.tolerance = tolerance;
            settings.solver.alpha = 0;
            settings.solver.contact_recovery_speed = 10000;
            sys.ChangeSolverType(SolverType.APGDREF);

            // Set collision detection parameters
            settings.collision.narrowphase_algorithm = ChNarrowphase.Algorithm.HYBRID;
            settings.collision.collision_envelope = 0.01;
            settings.collision.bins_per_axis = new vec3(10, 10, 10);

            // Create the fixed and moving bodies
            ChBody container = AddContainer(sys);
            AddFallingBalls(sys);

            // Create run-time visualization
            ChVisualSystem vis = CreateVisualizationSystem(sys);

            // Perform the simulation
            double time = 0;
            double time_report = 2.5;

            while (vis.Run())
            {
                vis.BeginScene();
                vis.Render();
                vis.EndScene();

                sys.DoStepDynamics(time_step);
                time += time_step;

                // Contact force on the container
                sys.CalculateContactForces();
                real3 frc = sys.GetBodyContactForce(container);

                if (time >= time_report && time < time_report + time_step)
                    Console.WriteLine("Time = " + time + "  Vertical reaction force = " + frc.z);
            }
        }
    }
}
