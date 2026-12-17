Modal analysis {#manual_modal_analysis}
==============

A modal analysis computes the mode shapes of a structure or mechanism, with their natural frequencies and, when damping is included, their damping ratios. Chrono linearizes an assembly about its current state, so the analysis can include rigid bodies, constraints and finite elements, and it also finds rigid-body modes.

Two sets of classes are involved:
+ *eigenvalue solvers* work on matrices only and know nothing about Chrono systems or assemblies. They solve generalized eigenvalue problems with sparse real matrices by shift-and-invert iterative methods, and return the eigenvalues closest to a given shift:
  - @ref chrono::ChGeneralizedEigenSolverLanczos "ChGeneralizedEigenSolverLanczos" for symmetric matrices;
  - @ref chrono::ChGeneralizedEigenSolverKrylovSchur "ChGeneralizedEigenSolverKrylovSchur" for general (also unsymmetric) matrices, with complex eigenvalues and eigenvectors. It also solves the quadratic eigenvalue problem of a damped system.
+ *modal analysis classes* build the eigenvalue problem of a @ref chrono::ChAssembly "ChAssembly" and solve it with an eigenvalue solver. These are the classes to use:
  - @ref chrono::ChModalAnalysisUndamped "ChModalAnalysisUndamped" solves the undamped problem, with a symmetric or an unsymmetric eigenvalue solver (its template parameter), depending on whether the matrices of the system are symmetric;
  - @ref chrono::ChModalAnalysisDamped "ChModalAnalysisDamped" includes the damping matrix; the problem is then always unsymmetric and needs an unsymmetric eigenvalue solver.

A modal analysis finds a given number of modes around a base frequency; a vector of @ref chrono::ChModalAnalysis::ChFreqSpan "ChFreqSpan" requests modes around several frequencies. Each mode is returned once:
- a repeated frequency returns all its modes, and so do the rigid-body modes of a free structure;
- in the damped analysis, an oscillating mode is represented by its eigenvalue with positive imaginary part (its conjugate is dropped), and the rigid-body modes have the eigenvalue zero. An overdamped motion has two real eigenvalues, each a mode of its own; likewise, if the damping resists a rigid-body motion, as with damping proportional to the mass, its decay rate is the eigenvalue of a further mode, unless rounding errors hide it (typically below 1e-5 of the first elastic frequency);
- a mode found by several frequency spans is returned once, so overlapping spans may return fewer modes than requested in total.

The eigenvalue solvers factor the system at the shift that corresponds to the base frequency. For the undamped analysis of a free structure, whose stiffness matrix is singular, the base frequency must stay well away from zero: use one below the first elastic frequency and not lower than about a hundredth of it. Closer to zero the factorization is singular or nearly so. At a base frequency of almost zero, such as the default 1e-5 of the undamped analysis, the eigenvalue solver throws an exception; a little higher, it returns inaccurate or spurious modes (the Lanczos solver first), and the analysis throws an exception for them. A mode is accepted only if its eigenvalue matches the Rayleigh quotient of its eigenvector, to 100 times the tolerance of the eigenvalue solver on the scale of the eigenvalues found.

The damped analysis takes any base frequency, including zero for a free structure. It finds the rigid-body modes first (see @ref chrono::ChRigidBodyModes "ChRigidBodyModes"), from the system without damping, and leaves them out of the iteration for the other modes. If the base frequency is too close to a natural frequency, the factorization uses a slightly different one, but the modes returned are still those closest to the base frequency. Their eigenvalues are accurate to the tolerance of the eigenvalue solver, relative to their distance from the base frequency.

With damping proportional to the stiffness, \f$R = \beta K\f$, the modes with frequencies above \f$2 / \beta\f$ (in radians per unit of time) are overdamped, and one eigenvalue of each is close to \f$-1 / \beta\f$. A finite element model has many such modes, with eigenvalues too close to each other for the iteration. A request that reaches that far returns only the modes that are closer to the base frequency, fewer than requested.

A @ref chrono::ChSystem "ChSystem" holds one top-level @ref chrono::ChAssembly "ChAssembly", which may contain other assemblies. To analyze only some of the objects of a system, add them to an assembly, add that assembly to the system, and analyze it instead of the top-level assembly.

To run a modal analysis:
- create an eigenvalue solver, here an unsymmetric one for a damped analysis:
  ~~~{.cpp}
  auto eig_solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
  ~~~
- create a modal analysis that uses it, for `num_modes` modes around the frequency `base_freq`:
  ~~~{.cpp}
  ChModalAnalysisDamped modal_solver(num_modes, base_freq, true, false, eig_solver);
  ~~~
- bring the system up to date, so that the constraint Jacobians match its current state (after building the model or changing its state):
  ~~~{.cpp}
  sys.Update(UpdateFlags::UPDATE_ALL);
  ~~~
- call Solve on the assembly to analyze; the eigenvectors are returned as columns, with only their position part unless SetClipPositionCoords(false) is called:
  ~~~{.cpp}
  modal_solver.Solve(sys.GetAssembly(), eigvects, eigvals, freq, damping_ratios);
  ~~~

Mode shapes are displayed at run time by @ref chrono::vsg3d::ChModalVisualizationVSG "ChModalVisualizationVSG", a plugin of the [VSG visualization system](@ref vsg_visualization) (header `chrono_vsg/plugins/ChModalVisualizationVSG.h`). The plugin animates the selected mode of an assembly about its initial configuration, with a GUI panel that selects the mode and sets the amplitude and the speed of the animation. The [Irrlicht module](@ref irrlicht_visualization) provides the same display through @ref chrono::irrlicht::ChModalVisualSystemIrrlicht "ChModalVisualSystemIrrlicht", a header-only Irrlicht visualization system with the same functions (header `chrono_irrlicht/ChModalVisualSystemIrrlicht.h`).

To display the modes:
- create the plugin and attach it to the VSG visualization system before initializing it:
  ~~~{.cpp}
  auto modal_vis = chrono_types::make_shared<ChModalVisualizationVSG>();
  vis.AttachPlugin(modal_vis);
  vis.Initialize();
  ~~~
  With Irrlicht, the visualization system itself is a `ChModalVisualSystemIrrlicht<double>` or a `ChModalVisualSystemIrrlicht<std::complex<double>>`, depending on the eigenvalue solver, and it takes the calls below directly.
- after the call to Solve, pass the results to the plugin:
  ~~~{.cpp}
  modal_vis->AttachAssembly(sys.GetAssembly(), eigvects, freq);
  ~~~
- render as usual; no other call is needed:
  ~~~{.cpp}
  while (vis.Run()) {
      vis.BeginScene();
      vis.Render();
      vis.EndScene();
  }
  ~~~

[demo_FEA_modal_analysis](https://github.com/projectchrono/chrono/blob/main/src/demos/fea/demo_FEA_modal_analysis.cpp) analyzes five assemblies placed side by side in one system and switches at run time between the assemblies whose modes are displayed.
