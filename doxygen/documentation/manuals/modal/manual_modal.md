Chrono::Modal Reference Manual {#manual_modal}
=================================

In order to enable this module the user should go through the installation process: [Install and build Chrono::Modal](@ref module_modal_installation)

The **modal module** provides the modal reduction of an assembly by component mode synthesis (CMS), in @ref chrono::modal::ChCmsAssembly "ChCmsAssembly". It builds on the [modal analysis](@ref manual_modal_analysis) of the core Chrono module.


## Modal Reduction

Modal reduction methods allow to reduce the computational effort of a given Chrono model by replacing it with a simplified version by preserving the behavior of the original system over a given set of frequencies. To leverage this functionality the user must add all the bodies, FE nodes and constraints to be reduced into a specific @ref chrono::modal::ChCmsAssembly "ChCmsAssembly" instead of adding them to the system directly. The ChCmsAssembly is added to the usual @ref chrono::ChSystem "ChSystem" like any other assembly, and the items are added to it by calling:
- @ref chrono::modal::ChCmsAssembly::Add() "ChCmsAssembly::Add()" on those objects that have to be considered as "boundary" i.e. that stay on the border between the internal (reduced) nodes and the external world
- @ref chrono::modal::ChCmsAssembly::AddInternal() "ChCmsAssembly::AddInternal()" on those objects that have to be considered as "internal" i.e. that will be later reduced

By calling @ref chrono::modal::ChCmsAssembly::DoModalReduction() "ChCmsAssembly::DoModalReduction()" Chrono will apply the conversion. After the call, it can be seen that the ChCmsAssembly has a lower number of states thus allowing for a significant performance improvement during the simulation. With @ref chrono::modal::ChCmsAssembly::SetInternalNodesUpdate() "SetInternalNodesUpdate(true)", the internal items are recovered from the reduced state during the simulation, so the ChCmsAssembly still looks like the full model in the visualization and can be post-processed.

The section forces and torques of the internal beams (@ref chrono::fea::ChElementBeamEuler "Euler" and @ref chrono::fea::ChElementBeamTaperedTimoshenko "tapered Timoshenko" elements) can be read as in the full model, with @ref chrono::fea::ChElementBeam::EvaluateSectionForceTorque() "EvaluateSectionForceTorque()", and are expressed in the current axes of each element. They are those of the reduced model, so they need more modes than the displacements for the same accuracy, and the static correction (@ref chrono::modal::ChCmsAssembly::SetUseStaticCorrection() "SetUseStaticCorrection(true)") if loads act on internal items. The other elements supported in a modal reduction, IGA beams and Reissner shells, do not evaluate section forces.

The reduction of a large model takes time. To avoid repeating it, save the reduced model to a Chrono archive with @ref chrono::modal::ChCmsAssembly::SaveReducedModel() "SaveReducedModel()" and load it later with @ref chrono::modal::ChCmsAssembly::LoadReducedModel() "LoadReducedModel()" into an assembly with the same items, added in the same order.

The reduced subassembly moves with a floating frame of reference, which carries its large rigid-body motion; its deformation relative to that frame is described by the retained modes and must remain small. Its inertial forces are the projection of those of the full model, including the Coriolis and centripetal accelerations of all items due to the rotation of the floating frame and the gyroscopic torques of their rotational inertia, so that a free reduced subassembly in rigid motion moves as the full model does.

For a single component modeled with solid elements or Euler beams, the FEA module offers another reduced model, @ref chrono::fea::ChFfrfBody "ChFfrfBody". Its [manual page](@ref manual_fea_ffrf) explains which of the two to use.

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

### Modal analysis and damping

In order to call the modal reduction on an assembly the user should build an undamped modal analysis first (see [Modal analysis](@ref manual_modal_analysis)) and then pass it as an argument to the @ref chrono::modal::ChCmsAssembly::DoModalReduction() "ChCmsAssembly::DoModalReduction()" method as suggested in [demo_MOD_reduction](https://github.com/projectchrono/chrono/blob/main/src/demos/modal/demo_MOD_reduction.cpp):
- **Eigenvalue solver.** The mass and stiffness matrices of an undeformed assembly are symmetric, except with curved IGA beams. Use the Lanczos solver for symmetric matrices, @ref chrono::ChGeneralizedEigenSolverLanczos "ChGeneralizedEigenSolverLanczos": it finds all modes of a repeated frequency, returns real modes that are orthogonal to each other, and is faster than the Krylov-Schur solver when many modes are kept. A missing mode degrades the reduced model, and repeated frequencies are common in structures with identical parts or with square or round sections. If the matrices are not symmetric, the analysis with the Lanczos solver throws an exception for an inaccurate mode; use the Krylov-Schur solver, @ref chrono::ChGeneralizedEigenSolverKrylovSchur "ChGeneralizedEigenSolverKrylovSchur".
- **Base frequency.** The Craig-Bampton reduction uses the modes of the internal items with fixed boundary items, so the default base frequency suits it. The Herting reduction uses the modes of the whole assembly: if no constraint inside the assembly connects it to a fixed body, it is a free structure, and its base frequency must be between about a hundredth of its first elastic frequency and that frequency.

The second argument of DoModalReduction() is the damping model of the reduced assembly, one of the @ref chrono::modal::ChCmsDamping "ChCmsDamping" classes: no damping (the default), Rayleigh damping of the reduced matrices, damping factors of the modes (with zero or Rayleigh damping of the boundary coordinates), the reduction of the damping matrix of the full assembly, or a custom matrix.
