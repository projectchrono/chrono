Chrono::Modal Reference Manual {#manual_modal}
=================================

In order to enable this module the user should go through the installation process: [Install and build Chrono::Modal](@ref module_modal_installation)

The **modal module** provides the *modal reduction*. It builds on the *modal analysis* of the core Chrono module, described first.


## Modal Analysis


Through the modal *analysis* the user is capable of extracting the modal shapes of structures and mechanisms together with their frequencies (and damping ratios). The analysis may include not only finite elements, but also rigid body and constraints. Also rigid-body modes are supported.

Two main sets of classes are available to solve the eigenvalue problems:
+ *eigenvalue solvers*, meant to deal directly with _pure matrices_, they have no knowledge of Chrono @ref chrono::ChSystem "ChSystem"s nor @ref chrono::ChAssembly "ChAssembly"s thus they *are not meant to be directly used by the average user*. 
  All eigenvalue solvers:
  - accept only real matrices
  - implement shift-and-invert iterative methods
  - can handle sparse matrices
  - get the lowest eigenvalues (according to the shift)
  Two main kind of solvers are available depending on the matrix type:
  - @ref chrono::ChSymGenEigenvalueSolver "ChSymGenEigenvalueSolver" for symmetric matrices
  - @ref chrono::ChUnsymGenEigenvalueSolver "ChUnsymGenEigenvalueSolver" for general matrices
+ *modal analysis classes*, meant to deal with Chrono @ref chrono::ChSystem "ChSystem"s or @ref chrono::ChAssembly "ChAssembly"s; they act as interface classes by running an *eigen solver* on a given @ref chrono::ChAssembly "ChAssembly". They can include the damping. *They are the preferred choice for the average user*.
  Modal analysis classes are split between:
  - *undamped*: if the Chrono system generates symmetric matrices then the undamped problem might be symmetric; depending on the case either a symmetric or an unsymmetric eigenvalue solver is required
  - *damped*: the damping matrix is included; the eigenvalue problem is always unsymmetric, thus requiring an appropriate unsymmetric eigenvalue solver

As a general knowledge, the Chrono @ref chrono::ChSystem "ChSystem" holds one top-level @ref chrono::ChAssembly "ChAssembly". This assembly may contain other assemblies, thus allowing to analyze (and reduce) only a subset of all the objects in the system: in this case the objects need to be added to the assembly and then the assembly to the system.

Mode shapes are displayed at run time by @ref chrono::vsg3d::ChModalVisualizationVSG "ChModalVisualizationVSG", a plugin of the [VSG visualization system](@ref vsg_visualization) that is part of the Chrono::VSG module (header `chrono_vsg/plugins/ChModalVisualizationVSG.h`). The plugin animates the selected mode of an assembly about its initial configuration, with a GUI panel that selects the mode and sets the amplitude and the speed of the animation. The [Irrlicht module](@ref irrlicht_visualization) provides the same display through @ref chrono::irrlicht::ChModalVisualSystemIrrlicht "ChModalVisualSystemIrrlicht", a header-only Irrlicht visualization system with the same functions (header `chrono_irrlicht/ChModalVisualSystemIrrlicht.h`).

To run a modal analysis few steps are required:
- create an eigenvalue solver through shared pointer e.g.
  ~~~{.cpp}
  auto eig_solver = chrono_types::make_shared<ChUnsymGenEigenvalueSolverKrylovSchur>();
  ~~~
  It must be compatible with the modal analysis that follows
- create a compatible modal analysis
  ~~~{.cpp}
  ChModalAnalysisDamped modal_solver(num_modes, tolerance, true, false, eig_solver);
  ~~~
- instantiate matrix and vectors required to store eigenvalues and eigenvectors
- call Solve on the modal analysis
  ~~~{.cpp}
  modal_solver.Solve(sys.GetAssembly(), eigvects, eigvals, freq, damping_ratios);
  ~~~
- [for visualization] create the plugin that displays the mode shapes and attach it to the VSG visualization system before initializing it
  ~~~{.cpp}
  auto modal_vis = chrono_types::make_shared<ChModalVisualizationVSG>();
  vis.AttachPlugin(modal_vis);
  vis.Initialize();
  ~~~
  With Irrlicht, the visualization system is a `ChModalVisualSystemIrrlicht<double>` or a `ChModalVisualSystemIrrlicht<std::complex<double>>`, depending on the eigenvalue solver, and it takes the calls below directly.
- [for visualization] **only after** the call to Solve, pass the results to the plugin
  ~~~{.cpp}
  modal_vis->AttachAssembly(sys.GetAssembly(), eigvects, freq);
  ~~~
- inside a loop call the usual rendering commands:
  ~~~{.cpp}
	vis.BeginScene();
	vis.Render();
	vis.EndScene();
  ~~~
  there is no need to call any other function.


[demo_FEA_modal_analysis](https://github.com/projectchrono/chrono/blob/main/src/demos/fea/demo_FEA_modal_analysis.cpp) analyzes five assemblies placed side by side in one system and switches at run time between the assemblies whose modes are displayed.

## Modal Reduction

Modal reduction methods allow to reduce the computational effort of a given Chrono model by replacing it with a simplified version by preserving the behavior of the original system over a given set of frequencies. To leverage this functionality the user must add all the bodies, FE nodes and constraints to be reduced into a specific @ref chrono::modal::ChCmsAssembly "ChCmsAssembly" instead of adding them to the system directly, by calling:
- @ref chrono::modal::ChCmsAssembly::Add() "ChCmsAssembly::Add()" on those objects that have to be considered as "boundary" i.e. that stay on the border between the internal (reduced) nodes and the external world
- @ref chrono::modal::ChCmsAssembly::AddInternal() "ChCmsAssembly::AddInternal()" on those objects that have to be considered as "internal" i.e. that will be later reduced
The @ref chrono::modal::ChCmsAssembly "ChCmsAssembly" should then be added to the usual @ref chrono::ChSystem "ChSystem".

By calling @ref chrono::modal::ChCmsAssembly::DoModalReduction() "ChCmsAssembly::DoModalReduction()" Chrono will apply the conversion. After the call, it can be seen that the ChCmsAssembly has a lower number of states thus allowing for a significant performance improvement during the simulation. At the same time, the ChCmsAssembly graphical aspect will still look the same as the full model: the full internal state is indeed retrieved from the reduced one in order to allow the visualization.

*NOTE: at the moment only linear dynamics is supported for the subassembly, in the sense that the subassembly cannot withstand large rotations, ex. in a helicopter blade. Future developments will address this*

### Supported items

The modal reduction (and the simulation of the reduced assembly) assumes that the velocity-level coordinates of every boundary and internal item come in groups of 6: 3 translational coordinates (expressed in the absolute frame) followed by 3 rotational coordinates (expressed in the local frame of the item). The following items can therefore be used in a @ref chrono::modal::ChCmsAssembly "ChCmsAssembly" that is reduced:
- rigid bodies (@ref chrono::ChBody "ChBody" and derived classes)
- FEA meshes with @ref chrono::fea::ChNodeFEAxyzrot "ChNodeFEAxyzrot" nodes only (e.g., Euler, IGA, or Tapered Timoshenko beams; Reissner shells)
- links and other items without states of their own (e.g., ChLinkMate and ChLinkLock joints, loads)

The following items are **not** supported in a modal reduction, neither as boundary nor as internal items:
- FEA meshes with @ref chrono::fea::ChNodeFEAxyz "ChNodeFEAxyz" nodes (3 coordinates per node)
- FEA meshes with @ref chrono::fea::ChNodeFEAxyzD "ChNodeFEAxyzD", ChNodeFEAxyzDD, or ChNodeFEAxyzDDD nodes (ANCF cables, beams, and shells), whose slope coordinates are not rotations
- FEA meshes with ChNodeFEAxyzP or ChNodeFEAcurv nodes
- shafts (@ref chrono::ChShaft "ChShaft") and links with internal states (e.g., motors with internal shafts)

Such items are currently *not detected*: using them in a reduced modal assembly leads to incorrect results. These restrictions do not apply to the modal analysis of an assembly in its full (unreduced) state.

In order to call the modal reduction on an assembly the user should build a modal solver first (as discussed in the previous section) and then pass it as an argument to the @ref chrono::modal::ChCmsAssembly::DoModalReduction() "ChCmsAssembly::DoModalReduction()" method as suggested in [demo_MOD_reduction](https://github.com/projectchrono/chrono/blob/main/src/demos/modal/demo_MOD_reduction.cpp).
