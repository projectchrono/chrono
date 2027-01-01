
Simulation system      {#simulation_system}
=================

The Chrono system contains all other objects being simulated, like [bodies](@ref rigid_bodies), [links](@ref links), etc.
The system is the cornerstone of a Chrono simulation.

\tableofcontents


# ChSystem  {#manual_ChSystem}

A Chrono simulation system is an object of class ChSystem. 
See @ref chrono::ChSystem "ChSystem" for API details.

Note that ChSystem is an abstract class: you must instantiate one of its specializations. In detail you can use these subclasses:

- @ref chrono::ChSystemNSC "ChSystemNSC" for **Non Smooth Contacts** (NSC): in case of contacts a complementarity solver will take care of them using non-smooth dynamics; this is very efficient even with large time steps.
- @ref chrono::ChSystemSMC "ChSystemSMC" for **SMooth Contacts** (SMC): contacts are handled using penalty methods, i.e. contacts are deformable; 

If there are no contacts or collisions in your system, it is indifferent to use ChSystemNSC or ChSystemSMC.

- A @ref chrono::ChSystem "ChSystem" contains all items that participate in a simulation: bodies, constraints, numerical integrator type, integration tolerances, etc.
- Use the ```Add()```, ```Remove()``` functions to add elements to a system object

Recommended way of dealing with system objects:

- Create a @ref chrono::ChSystemNSC "ChSystemNSC" or a @ref chrono::ChSystemSMC "ChSystemSMC"
- Add [body](@ref rigid_bodies) objects into it, see @ref chrono::ChBody "ChBody"
- Add [link](@ref links) objects into it, see @ref chrono::ChLink "ChLink"
- Adjust parameters for the time integration and solver
- Run a dynamic simulation

Refer to [demo_MBS_crank](https://github.com/projectchrono/chrono/blob/main/src/demos/mbs/demo_MBS_crank.cpp) for a basic example.


In most cases there are three parameters to adjust:

- **time stepper**: the time integration algorithm and its stepsize (when calling @ref chrono::ChSystem::DoStepDynamics() "DoStepDynamics()")
- **solver**; the algorithm that computes accelerations and reaction forces at each time step; setting a proper number of max iterations is crucial for iterative solvers
  e.g. `my_system.GetSolver()->AsIterative()->SetMaxIterations(400);`

- **collision parameters**

A primer on tuning these parameters is provided below.


# Time steppers {#time_steppers}

Time steppers, also known as _time integrators_, are used to advance the simulation. They perform numerical integration and they advance the state of the system in time.

Technical and theoretical details on time integration are explained in several PDF documents 
available on the [white papers page](http://projectchrono.org/whitepapers/). For example the
[Integrator Whitepaper](http://projectchrono.org/assets/white_papers/ChronoCore/integrator.pdf) explains how 
implicit integrators are implemented in Chrono.

Time steppers can be changed in two ways:
- Using the ```my_system.SetTimestepper(...)``` function, to plug in a custom time-stepper, which is user-defined **[PREFERRED]**
- Using the ```my_system.SetTimestepperType(...)``` function, to choose a ready-to-use, pre-packaged time-stepper 

Example: changing the time stepper to an implicit numerical integrator


~~~{.cpp}
my_system.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT)
~~~

Summary of time-steppers:


- ```EULER_IMPLICIT_LINEARIZED```
	- Default time stepper in Chrono
	- Fast, no sub-iterations required
	- First order accuracy
	- Works for DVI contacts (hard contacts)
	- Delivers first order accuracy for FEA
	- Constraints kept closed using stabilization
	- A single Newton iteration per step: with stiff, strongly nonlinear FEA models (for example pretensioned cables or beams) it can add spurious energy and become unstable
- ```EULER_IMPLICIT```
	- Implicit Euler with Newton iterations until convergence (up to a maximum number of iterations, see `SetMaxIters`)
	- First order accuracy
	- Recommended for stiff, strongly nonlinear FEA models, together with a direct sparse linear solver
	- Converges in few iterations only if the stiff forces provide their Jacobians (for example, call `IsStiff(true)` on ChLinkTSDA and ChLinkRSDA)
- ```HHT```
	- Implicit integrator, based on the Hilber-Hughes-Taylor formula
	- Typically slower than the INT_EULER_IMPLICIT_LINEARIZED choice
	- Sub-iterations required
	- Second order accuracy, with adjustable numerical damping
	- With alpha = 0 (`SetAlpha(0)`, the trapezoidal method) there is no numerical damping: the reactions of constraints are not damped and can drift over a long simulation, so keep alpha negative for multibody systems (default -0.2)
	- Currently can't be used for systems that handle contacts in a DVI approach; i.e., for hard contacts
	- With SMC contacts, needs a smaller step than the Euler implicit integrators unless the contacts are strongly damped (see [Time Step with SMC Contacts](@ref collision_smc_step))
	- Delivers second order accuracy for FEA
	- Constraints kept closed _exactly_ because of inner iterations.
- ```NEWMARK```
    - Popular in the FEA community, similar properties as INT_HHT
	- With the exception of one particular choice of parameters (in which it becomes the trapezoidal integration rule) it delivers first order accuracy
	- Like HHT, needs a smaller step with SMC contacts than the Euler implicit integrators unless the contacts are strongly damped (see [Time Step with SMC Contacts](@ref collision_smc_step))

	In the above, the meaning of 'first order' or 'second order' accuracy is that the global integration error goes to zero as the value of the time step (or square of the time step for a second order method).
	
Depending on the type of time-stepper used, there may be different parameters to adjust.
Example:

~~~{.cpp}
if (auto mystepper = std::dynamic_pointer_cast<ChTimestepperHHT>(my_system.GetTimestepper())) {
    mystepper->SetAlpha(-0.2);
    ...
}
~~~

See @ref chrono::ChTimestepper "ChTimestepper" API for details.


# Solvers {#solvers}

A solver is called by a time stepper to compute
the unknown accelerations and unknown reaction forces at each time step of the simulation. Most often they represent 
the biggest computational bottleneck of the entire simulation.

Solvers can be changed in two ways:
- Using the ```my_system.SetSolver(...)``` function, to plug in a custom time-stepper, which is user-defined **[PREFERRED]**
- Using the ```my_system.SetSolverType(...)``` function, to choose a ready-to-use, pre-packaged option 

  
Example: 

~~~{.cpp}
my_system.SetSolverType(ChSolver::Type::PSOR);
~~~

We recommend using one of the following iterative solvers:

- ```PSOR``` 	
	- low precision: convergence might stall, especially with odd mass ratios
	- supports DVI (hard contacts, with complementarity)
	- used most often for small problems, solution accuracy is not particularly important
	
- ```APGD```	
	- very good convergence, used most often for simulations in which high accuracy is desired
	- supports DVI (hard contacts, with complementarity)
	
- ```BARZILAIBORWEIN``` 
    - good convergence
	- supports DVI (hard contacts, with complementarity)   
    - similar to ```APGD```, might be more robust when using large mass ratios
	
- ```MINRES``` 
    - good convergence
    - supports FEA problems
    - does not support DVI (hard contacts, with complementarity) for the moment.

- ```ADMM + PardisoMKL``` 
    - supports FEA problems and DVI problems
    - requires an inner linear solver; best choice is ```PardisoMKL``` (requires PARDISO_MKL module) otherwise it will use \ref chrono::ChSolverSparseQR "ChSolverSparseQR".
	
While using iterative solvers it is **highly recommended**, especially in case of systems with links/constraints, to increase the number of iterations until the links do not get violated anymore. This is done by:

~~~{.cpp}
// Change the max iterations for the iterative
my_system.GetSolver()->AsIterative()->SetMaxIterations(400);
~~~

Depending on the type of solver used, there may be different parameters to adjust.
Advanced settings are not accessible directly from @ref chrono::ChSystem "ChSystem",
for instance:

~~~{.cpp}
if (auto msolver = std::dynamic_pointer_cast<ChSolverMINRES>(my_system.GetSolver())) {
	msolver->SetDiagonalPreconditioning(true);
}
~~~

See @ref chrono::ChSolver "ChSolver" API for further details.

### Solver accuracy and system assembly

At the velocity level (requested alone or as part of `AssemblyAnalysis::Level::FULL`), `DoAssembly()` projects the velocities onto the velocity-level constraints: it makes the smallest change of the velocities, in the norm of the mass matrix, that satisfies them. A consistent velocity is therefore kept, a constraint violation left at the position level does not turn into a velocity, and the states that items keep at velocity level without any constraint on them are not changed, such as the integrated angle or displacement of a speed motor (`ChLinkMotorRotationSpeed`, `ChLinkMotorLinearSpeed`, `ChShaftsMotorSpeed`) and the states of an ODE item (`ChExternalDynamicsODE`, such as the hydraulic actuators derived from `ChHydraulicActuatorBase`). A unilateral constraint stays inactive while it is open; a closed or violated one only stops the approach.

The accelerations and reaction forces computed by `my_system.DoAssembly(AssemblyAnalysis::Level::FULL)` (and therefore by `DoStepKinematics()` and `DoFrameKinematics()`) come directly from the acceleration-level equations at the assembled positions and velocities. Where a prescribed motion starts or its acceleration jumps, such as for an angle motor with a `ChFunctionConstAcc` at time 0, they are the values just after the current time. With unilateral constraints, they are obtained instead from a velocity increment over a tiny internal step (1e-6), which decides whether each unilateral constraint acts, and any residual left by an iterative solver in the velocities is amplified accordingly. Iterative solvers can be inaccurate in either case: with its default settings, `PSOR` can produce large acceleration errors near singular configurations (several m/s^2 for a slider-crank modeled in SI units, at a dead center), and `APGD` and `PJACOBI` even in regular ones; more iterations do not reliably fix this. When accurate accelerations or reactions from an assembly are needed:
- use a direct solver (`SPARSE_LU`, `SPARSE_QR`, or Pardiso MKL / MUMPS if available), or `MINRES`; `GMRES` can need more iterations than its default even for systems of a few bodies;
- if the system has unilateral constraints and requires a VI solver, use `BARZILAIBORWEIN`, with more iterations than its default (e.g., 1000) unless the system is very small.

To compute accelerations and reaction forces at the current state without changing the velocities, request the acceleration level without the velocity level: `my_system.DoAssembly(AssemblyAnalysis::Level::ACCELERATION)`, or `AssemblyAnalysis::Level::POSITION | AssemblyAnalysis::Level::ACCELERATION` to assemble the positions first. The velocities are then kept, and the accelerations and reactions come directly from the acceleration-level equations at the current state. An open unilateral constraint (e.g., a joint limit) would act as closed at acceleration level, so this analysis does not support unilateral constraints: if the system has any, `DoAssembly()` performs no assembly, leaves the system state unchanged, and returns `AssemblyAnalysis::ExitFlag::UNSUPPORTED_UNILATERAL`.

`DoAssembly()` checks the accuracy of its acceleration-level solve and returns `AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE` if it is not accurate enough. For each acceleration-level constraint equation, the residual left by the solver is divided by the sum of the magnitudes of the terms of that equation: the constraint acceleration and bias terms and, for each connected body or node, the largest acceleration along the constraint that forces as large as those acting on it (its applied forces plus the magnitudes of all constraint reactions on it) can produce, whatever their direction. A tiny fraction (1e-8) of the same bound for the forces on the whole system is added, so that an equation whose terms are all at the roundoff level of the solution does not count, such as that of a joint that carries no load. The largest of these ratios is compared with a tolerance (1e-4 by default, adjustable with `my_system.SetAssemblyAccelerationTolerance(...)`), and `my_system.GetAssemblyAccelerationError()` returns it. The ratio is dimensionless, so the tolerance does not depend on the units of the model. Direct solvers and `MINRES` leave ratios of about 1e-8 or less, and so do `GMRES` and `BARZILAIBORWEIN` with enough iterations; a badly wrong solution also inflates the terms it is compared with, so even large acceleration errors give ratios well below 1 (typically 1e-4 to 1e-2). The flag is also returned if any acceleration or reaction is not finite. Positions and velocities are still assembled when the flag is returned. The check cannot detect every failure (for instance, an inaccurate `BICGSTAB` solution), so choosing an accurate solver remains the primary safeguard.

At every call that performs an assembly, `DoAssembly()` also records the relative residuals of the position- and velocity-level constraints at the state it leaves, without changing it: `my_system.GetAssemblyPositionResidual()` and `my_system.GetAssemblyVelocityResidual()` return them. They tell, for instance, whether a state kept by the acceleration level requested alone satisfies the constraints. For each position-level constraint equation, the violation is divided by the change of the constraint under a displacement of the model by its own size: the translations of bodies and nodes by the size of the model (the diagonal of the bounding box of its bodies that are not fixed, its mesh nodes, its link frames and the boxes that its other physics items return from `GetTotalAABB()`), and rotations by 1. The ratio is therefore the violation as a fraction of the size of the model for a constraint on lengths, and the violation in radians for one on angles, each divided by a factor of order 1: the change adds up over all the coordinates of the constraint, so a joint between two bodies that both move reads about half the value of the same joint to the ground. A custom physics item with positions of its own (for example, the nodes of a mesh that it owns) should enclose them in the box that it returns from `GetTotalAABB()`. For each velocity-level constraint equation, the residual is divided by the sum of the magnitudes of its terms. Each residual is the largest of these ratios; both are dimensionless and do not depend on the units of the model.

`DoAssembly()` does not run collision detection: it uses the contacts found by the last one, in a dynamics step or in a call to `ComputeCollisions()`. Like the analysis functions, `ComputeCollisions()` initializes the system if needed (the first initialization binds the collision models to the collision system), so it also finds the contacts at startup, before any dynamics step: call it before `DoAssembly()` to take the contacts of the current state into account. NSC contacts are **not supported** by the assembly analysis: with its tiny internal step, the constraint stabilization term (-C/dt) admits an approach velocity of gap/dt, and the contact rows corrupt the position, velocity, and acceleration levels alike. If an NSC system has contacts at the call, `DoAssembly()` therefore performs no assembly, leaves the system state unchanged, and returns `AssemblyAnalysis::ExitFlag::UNSUPPORTED_CONTACTS` (`DoStepKinematics()` and `DoFrameKinematics()` return the same flag). To obtain consistent accelerations or contact reactions in a configuration with contacts, either use an SMC system (where contacts enter as forces and assemble correctly; since SMC contact forces are evaluated during collision detection, call `ComputeCollisions()` after changing the system state and before `DoAssembly()`) or perform a short settling run with `DoStepDynamics()` at the actual step size. With the default SMC tangential displacement model, the tangential contact forces use the system step: outside a dynamics step, that is the size of the last step, or its default value (0.04) before the first one.


# Other parameters  {#other_simulation_parameters}

There are many integrator/solver settings that can affect the outcome of a simulation. For instance, see [collision tolerances](@ref collision_tolerances) to gain a better understanding of the interplay between the accuracy in the collision detection and robustness of a simulation. We focus below on two important settings related to handling collisions in a simulation in which bodies collide with each other and/or with the ground.


### Max. recovery speed 

Bodies in contact that interpenetrate for various reasons, e.g., small numerical integration error, inconsistent initial conditions, etc., will not 'escape' this contact violation at a speed faster than this threshold. The recovery speed is in general problem dependent and is controlled by the user as shown below. 

~~~{.cpp}
my_system.SetMaxPenetrationRecoverySpeed(0.2);
~~~

- Larger values allow a more aggressive correction of the penetration, yet this can lead to scenarios in which bodies in contact pop out fast or, in stacking problems, the stack becoming jittery and noisy   
- A small threshold increases the risk that objects _sink_ into one another when integrator precision is low, for instance, when the solver has a small max number of iterations

  
### Min. bounce speed 

When objects collide, if their incoming speed is lower than 
this threshold, a zero restitution coefficient is assumed. 
This helps to achieve more stable simulations of stacked objects. 

~~~{.cpp}
my_system.SetMinBounceSpeed(0.1);
~~~
- A higher value leads to more stable simulations but less physically realistic collisions

- Lower values lead to a more physically realistic time evolution but require small integration time steps, otherwise objects may keep bouncing erratically



# Theory

Additional information regarding the time integration strategies implemented
in Chrono can be found on the  [white papers page](http://projectchrono.org/whitepapers/).
