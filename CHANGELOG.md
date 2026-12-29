<!-- For syntax, see  https://github.github.com/gfm/ -->


Change Log
==========

- [Unreleased (development branch)](#unreleased-development-branch)
  - [\[Added\] Rotations and torques of FEA nodes in preCICE simulations](#added-rotations-and-torques-of-fea-nodes-in-precice-simulations)
  - [\[Fixed\] ANCF cables with initial curvature](#fixed-ancf-cables-with-initial-curvature)
  - [\[Added\] Section forces and moments of ANCF cables](#added-section-forces-and-moments-of-ancf-cables)
  - [\[Fixed\] Structural damping of ANCF cables](#fixed-structural-damping-of-ancf-cables)
  - [\[Fixed\] Contacts of shapes with zero collision envelope and margin](#fixed-contacts-of-shapes-with-zero-collision-envelope-and-margin)
  - [\[Changed\] Sphere-cylinder contacts with the Bullet collision system](#changed-sphere-cylinder-contacts-with-the-bullet-collision-system)
  - [\[Fixed\] Barrel collision shapes](#fixed-barrel-collision-shapes)
  - [\[Fixed\] Contact distances between small shapes with the Bullet collision system](#fixed-contact-distances-between-small-shapes-with-the-bullet-collision-system)
  - [\[Fixed\] Wrong solutions of stiff problems with the SparseQR solver](#fixed-wrong-solutions-of-stiff-problems-with-the-sparseqr-solver)
  - [\[Fixed\] ANCF brick element 3813_9 and FEA terrain](#fixed-ancf-brick-element-3813_9-and-fea-terrain)
  - [\[Fixed\] Composite ANCF shells 3443 and 3833 and 8-node ANCF tires](#fixed-composite-ancf-shells-3443-and-3833-and-8-node-ancf-tires)
  - [\[Fixed\] Stiffness of the ANCF 3243 and 3333 beam elements](#fixed-stiffness-of-the-ancf-3243-and-3333-beam-elements)
  - [\[Fixed\] Structural damping of the IGA beam element](#fixed-structural-damping-of-the-iga-beam-element)
  - [\[Fixed\] Convergence reported by the static analyses](#fixed-convergence-reported-by-the-static-analyses)
  - [\[Fixed\] Initial velocities of bodies in YAML models](#fixed-initial-velocities-of-bodies-in-yaml-models)
  - [\[Added\] CSV output format](#added-csv-output-format)
  - [\[Added\] FEA beam elements in YAML models](#added-fea-beam-elements-in-yaml-models)
  - [\[Added\] Soil settling and initial soil pressure for CRM terrain](#added-soil-settling-and-initial-soil-pressure-for-crm-terrain)
  - [\[Added\] Joint limits in YAML models](#added-joint-limits-in-yaml-models)
  - [\[Fixed\] SCARA industrial robot and its kinematics](#fixed-scara-industrial-robot-and-its-kinematics)
  - [\[Fixed\] Joint limits and prismatic motors in the URDF parser](#fixed-joint-limits-and-prismatic-motors-in-the-urdf-parser)
  - [\[Fixed\] Unilateral distance constraints with linear solvers](#fixed-unilateral-distance-constraints-with-linear-solvers)
  - [\[Fixed\] Joint limits with linear solvers](#fixed-joint-limits-with-linear-solvers)
  - [\[Changed\] Explicit integrators with lumped masses](#changed-explicit-integrators-with-lumped-masses)
  - [\[Changed\] Serialization of enums and of tagged objects](#changed-serialization-of-enums-and-of-tagged-objects)
  - [\[Fixed\] Stiffness and damping of solid and bar elements](#fixed-stiffness-and-damping-of-solid-and-bar-elements)
  - [\[Added\] Option to build without -march=native](#added-option-to-build-without--marchnative)
  - [\[Changed\] Vector arguments passed by const reference](#changed-vector-arguments-passed-by-const-reference)
  - [\[Fixed\] FSI-SPH solids that extend outside the active domains](#fixed-fsi-sph-solids-that-extend-outside-the-active-domains)
  - [\[Removed\] ChLinkLockClearance](#removed-chlinklockclearance)
  - [\[Added\] Reactions of ChLinkRevoluteTranslational](#added-reactions-of-chlinkrevolutetranslational)
  - [\[Fixed\] Transmission ratio of an elastic gear set from its radii](#fixed-transmission-ratio-of-an-elastic-gear-set-from-its-radii)
  - [\[Fixed\] Reactions of the shaft-body constraints](#fixed-reactions-of-the-shaft-body-constraints)
  - [\[Fixed\] Transient Poisson problems with ChElementTetraCorot_4_P](#fixed-transient-poisson-problems-with-chelementtetracorot_4_p)
  - [\[Fixed\] Tangent matrices of the IGA beam element](#fixed-tangent-matrices-of-the-iga-beam-element)
  - [\[Fixed\] Damping matrix of the ANCF 3423 shell element](#fixed-damping-matrix-of-the-ancf-3423-shell-element)
  - [\[Fixed\] Transverse normal strain of the ANCF 3423 shell element](#fixed-transverse-normal-strain-of-the-ancf-3423-shell-element)
  - [\[Fixed\] Convergence of the APGD solver](#fixed-convergence-of-the-apgd-solver)
  - [\[Fixed\] Compliant NSC contacts with PSOR](#fixed-compliant-nsc-contacts-with-psor)
  - [\[Fixed\] Objects conveyed by ChFeeder](#fixed-objects-conveyed-by-chfeeder)
  - [\[Fixed\] Restitution and compliance of NSC contacts](#fixed-restitution-and-compliance-of-nsc-contacts)
  - [\[Fixed\] Constraints between fixed or sleeping bodies](#fixed-constraints-between-fixed-or-sleeping-bodies)
  - [\[Fixed\] Jacobian of the revolute-spherical joint](#fixed-jacobian-of-the-revolute-spherical-joint)
  - [\[Fixed\] Truss term of the angled shaft gearbox](#fixed-truss-term-of-the-angled-shaft-gearbox)
  - [\[Fixed\] Loads on fixed nodes and loads with numerical Jacobians](#fixed-loads-on-fixed-nodes-and-loads-with-numerical-jacobians)
  - [\[Fixed\] Damping counted twice by the linearized Euler integrators](#fixed-damping-counted-twice-by-the-linearized-euler-integrators)
  - [\[Changed\] Rate limit of the steering input of wheeled vehicles](#changed-rate-limit-of-the-steering-input-of-wheeled-vehicles)
  - [\[Fixed\] Torque converter at the speed ratio 1](#fixed-torque-converter-at-the-speed-ratio-1)
  - [\[Fixed\] Brake type of the M113 and Marder models](#fixed-brake-type-of-the-m113-and-marder-models)
  - [\[Fixed\] ChLinkLockBrake with the HHT, Newmark, implicit Euler and trapezoidal integrators](#fixed-chlinklockbrake-with-the-hht-newmark-implicit-euler-and-trapezoidal-integrators)
  - [\[Fixed\] Constraints imposed at velocity level with the HHT, Newmark, implicit Euler and trapezoidal integrators](#fixed-constraints-imposed-at-velocity-level-with-the-hht-newmark-implicit-euler-and-trapezoidal-integrators)
  - [\[Changed\] Contact restitution of the M113 and Marder models](#changed-contact-restitution-of-the-m113-and-marder-models)
  - [\[Fixed\] Driveshaft speed of the simple vehicle drivelines](#fixed-driveshaft-speed-of-the-simple-vehicle-drivelines)
  - [\[Fixed\] Shaft-based transmissions with the HHT, Newmark and implicit Euler integrators](#fixed-shaft-based-transmissions-with-the-hht-newmark-and-implicit-euler-integrators)
  - [\[Fixed\] Clutches, brakes and freewheels with linear solvers](#fixed-clutches-brakes-and-freewheels-with-linear-solvers)
  - [\[Added\] Sparse matrices in PyChrono](#added-sparse-matrices-in-pychrono)
  - [\[Changed\] Versions and labels of the PyChrono conda packages](#changed-versions-and-labels-of-the-pychrono-conda-packages)
  - [\[Added\] Python and C# wrappers for Chrono::Multicore](#added-python-and-c-wrappers-for-chronomulticore)
  - [\[Fixed\] Lifetime of Python callbacks in PyChrono](#fixed-lifetime-of-python-callbacks-in-pychrono)
  - [\[Changed\] Refactoring of Chrono::Modal](#changed-refactoring-of-chronomodal)
  - [\[Changed\] Assembly analysis](#changed-assembly-analysis)
  - [\[Changed\] Renamed ChForce methods](#changed-renamed-chforce-methods)
  - [\[Added\] Floating frame of reference bodies in the FEA module](#added-floating-frame-of-reference-bodies-in-the-fea-module)
  - [\[Added\] Prescribed frame acceleration for FSI and preCICE simulations](#added-prescribed-frame-acceleration-for-fsi-and-precice-simulations)
  - [\[Changed\] Newton convergence test of implicit integrators](#changed-newton-convergence-test-of-implicit-integrators)
  - [\[Changed\] Frame convention and reference point for hydrodynamic added mass](#changed-frame-convention-and-reference-point-for-hydrodynamic-added-mass)
  - [\[Added\] Chrono::VSG plugin for Chrono::Multicore, force networks, and instanced granular bodies](#added-chronovsg-plugin-for-chronomulticore-force-networks-and-instanced-granular-bodies)
  - [\[Added\] Checkpointing of FEA meshes and internal state](#added-checkpointing-of-fea-meshes-and-internal-state)
  - [\[Changed\] Initialization of physics items](#changed-initialization-of-physics-items)
  - [\[Added\] Force accumulators for FEA nodes](#added-force-accumulators-for-fea-nodes)
  - [\[Changed\] Chrono::Sensor appearance of shapes with no visual material](#changed-chronosensor-appearance-of-shapes-with-no-visual-material)
  - [\[Added\] Chrono::FEA multiphysics framework](#added-chronofea-multiphysics-framework)
  - [\[Added\] Chrono::PRECICE module](#added-chronoprecice-module)
  - [\[Changed\] Velocity-level constraints and end-of-step state updates](#changed-velocity-level-constraints-and-end-of-step-state-updates)
  - [\[Changed\] Refactoring of Chrono output and checkpointing](#changed-refactoring-of-chrono-output-and-checkpointing)
  - [\[Changed\] Chrono::FSI-SPH API and terminology](#changed-chronofsi-sph-api-and-terminology)
  - [\[Added\] AMD GPU support and vendor-agnostic GPU layer](#added-amd-gpu-support-and-vendor-agnostic-gpu-layer)
  - [\[Added\] Metal ray-tracing backend in Chrono::Sensor](#added-metal-ray-tracing-backend-in-chronosensor)
  - [\[Added\] Vulkan ray-tracing backend in Chrono::Sensor](#added-vulkan-ray-tracing-backend-in-chronosensor)
  - [\[Added\] Rounded shapes and visual shape type queries](#added-rounded-shapes-and-visual-shape-type-queries)
  - [\[Added\] New geometry and collision utilities](#added-new-geometry-and-collision-utilities)
  - [\[Changed\] Chrono::Vehicle API updates](#changed-chronovehicle-api-updates)
  - [\[Added\] Extended YAML and JSON model specification support](#added-extended-yaml-and-json-model-specification-support)
  - [\[Added\] YAML specification of single-wheel test rig simulations](#added-yaml-specification-of-single-wheel-test-rig-simulations)
  - [\[Added\] Chrono::Modal reduced model serialization and applied loads](#added-chronomodal-reduced-model-serialization-and-applied-loads)
  - [\[Changed\] Build requirements and third-party dependencies](#changed-build-requirements-and-third-party-dependencies)
  - [\[Removed\] Chrono::Matlab module](#removed-chronomatlab-module)
  - [\[Fixed\] Miscellaneous bug fixes and stability improvements](#fixed-miscellaneous-bug-fixes-and-stability-improvements)
- [Release 10.0.0 (2026-03-27)](#release-1000-2026-03-27)
  - [\[Changed\] Python support in conda packages](#changed-python-support-in-conda-packages)
  - [\[Added\] PyChrono-NumPy integration](#added-pychrono-numpy-integration)
  - [\[Added\] Chrono::Sensor features and updates](#added-chronosensor-features-and-updates)
  - [\[Added\] Support for output and checkpointing](#added-support-for-output-and-checkpointing)
  - [\[Added\] New Python and CSharp wrappers](#added-new-python-and-csharp-wrappers)
  - [\[Changed\] Refactor Jacobian update strategy for implicit integrators](#changed-refactor-jacobian-update-strategy-for-implicit-integrators)
  - [\[Changed\] Upgrade of 3rd-party dependencies](#changed-upgrade-of-3rd-party-dependencies)
  - [\[Added\] YAML parsers for Chrono models and simulations](#added-yaml-parsers-for-chrono-models-and-simulations) 
  - [\[Changed\] Refactoring of Chrono::FSI and Chrono fluid solvers](#changed-refactoring-of-chronofsi-and-chrono-fluid-solvers)
  - [\[Changed\] Renamed data path functions in Chrono::Vehicle and Chrono::Synchrono](#changed-renamed-data-path-functions-in-chronovehicle-and-chronosynchrono)
  - [\[Added\] Chrono::Peridynamics module](#added-chronoperidynamics-module) 
  - [\[Added\] Chrono::VSG plugins for FSI and granular dynamics visualization](#added-chronovsg-plugins-for-fsi-and-granular-dynamics-visualization)
  - [\[Added\] Chrono::VSG features and capabilities](#added-chronovsg-features-and-capabilities)
  - [\[Changed\] Refactoring of Chrono CMake build system](#changed-refactoring-of-chrono-cmake-build-system) 
  - [\[Added\] Support for modeling components with internal dynamics (DAE)](#added-support-for-modeling-components-with-internal-dynamics-dae)
  - [\[Changed\] Eigensolvers refactoring](#eigensolvers-refactoring)
  - [\[Fixed\] Miscellaneous fixes](#fixed-miscellaneous-fixes)
  - [\[Removed\] Obsoleted modules and features](#removed-obsoleted-modules-and-features)
- [Release 9.0.1 (2024-07-03)](#release-901-2024-07-03)
  - [\[Fixed\] Bug fixes in FSI solver](#fixed-bug-fixes-in-fsi-solver)
  - [\[Fixed\] Miscellaneous bug fixes](#fixed-miscellaneous-bug-fixes)
- [Release 9.0.0 (2024-05-20)](#release-900-2024-05-20)
  - [\[Changed\] Default number of threads](#changed-default-number-of-threads)
  - [\[Changed\] Refactoring of class and function names](#changed-refactoring-of-class-and-function-names)
  - [\[Added\] Functional Mock-Up Interface (FMI) support](#added-functional-mock-up-interface-fmi-support)
  - [\[Added\] Chrono::Sensor features and updates](#added-chronosensor-features-and-updates)
  - [\[Added\] Chrono::ROS module](#added-chronoros-module)
  - [\[Changed\] Updated Chrono::VSG module](#changed-updated-chronovsg-module)
  - [\[Added\] New motion functions and filters](#added-new-motion-functions-and-filters)
  - [\[Changed\] Updated ChBlender exporter to Blender4.0](#changed-updated-chblender-exporter-to-blender4.0)
  - [\[Added\] Unilateral distance constraint](#added-unilateral-distance-constraint)
  - [\[Changed\] Collision detection refactoring](#changed-collision-detection-refactoring)
  - [\[Changed\] Application of terrain forces to vehicle systems](#changed-application-of-terrain-forces-to-vehicle-systems)
  - [\[Changed\] Modifications to the HHT integrator](#changed-modifications-to-the-hht-integrator)
  - [\[Added\] Modeling hydraulic circuit elements and hydraulic actuators](#added-modeling-hydraulic-circuit-elements-and-hydraulic-actuators)
  - [\[Added\] Support for modeling components with internal dynamics (ODE)](#added-support-for-modeling-components-with-internal-dynamics-ode)
  - [\[Changed\] Renamed SPHTerrain and RCCar vehicle classes](#changed-renamed-sphterrain-and-rccar-vehicle-classes)
  - [\[Changed\] Moved drive mode to automatic transmissions](#changed-moved-drive-mode-to-automatic-transmissions)
  - [\[Changed\] Transmission gear numbering](#changed-transmission-gear-numbering)
  - [\[Added\] Redundant constraints remover](#added-redundant-constraints-remover)
  - [\[Changed\] Serialization expanded and improved](#changed-serialization-expanded-and-improved)
  - [\[Changed\] Rewrite of Pac02 handling tire model](#changed-rewrite-of-pac02-handling-tire-model)
  - [\[Added\] New URDF parser](#added-new-urdf-parser)
  - [\[Added\] Support for STL 3D file format](#added-support-for-stl-3d-file-format)
  - [\[Changed\] Definition and use of primitive geometric shapes](#changed-definition-and-use-of-primitive-geometric-shapes)
  - [\[Changed\] Chrono::Vehicle engine and transmission templates](#changed-chronovehicle-engine-and-transmission-templates)
  - [\[Added\] New generic template for wheeled suspension subsystems](#added-new-generic-template-for-wheeled-suspension-subsystems)
  - [\[Changed\] CMake configuration and utility build scripts](#changed-cmake-configuration-and-utility-build-scripts)
  - [\[Added\] SPHTerrain - continuum representation method for deformable terrain](#added-sphterrain---continuum-representation-method-for-deformable-terrain)
  - [\[Added\] TMSimple tire model](#added-tmsimple-tire-model)
  - [\[Added\] Blender plug-in for post-process visualization](#added-blender-plug-in-for-post-process-visualization)
  - [\[Added\] VSG-based run-time visualization module](#added-vsg-based-run-time-visualization-module)
  - [\[Changed\] Support for linear and nonlinear vehicle force elements](#changed-support-for-linear-and-nonlinear-vehicle-force-elements)
- [Release 8.0.0 (2022-12-21)](#release-800-2022-12-21)
  - [\[Added\] Chrono::Sensor features and updates](#added-chronosensor-features-and-updates)
  - [\[Fixed\] Closed-loop vehicle paths](#fixed-closed-loop-vehicle-paths)
  - [\[Added\] Miscellaneous Chrono::Vehicle extensions](#added-miscellaneous-chronovehicle-extensions)
  - [\[Changed\] Chrono::FSI API changes](#changed-chronofsi-api-changes)
  - [\[Added\] User-defined SMC contact force calculation](#added-user-defined-smc-contact-force-calculation)
  - [\[Changed\] Redesigned run-time visualization system](#changed-redesigned-run-time-visualization-system)
  - [\[Changed\] Vehicle inertia properties](#changed-vehicle-inertia-properties)
  - [\[Changed\] CMake project configuration script](#changed-cmake-project-configuration-script)
  - [\[Changed\] Right-handed frames in Chrono::Irrlicht](#changed-right-handed-frames-in-chronoirrlicht)
  - [\[Added\] Modal analysis module](#added-modal-analysis-module)
  - [\[Added\] Callback mechanism for collision debug visualization](#added-callback-mechanism-for-collision-debug-visualization)
  - [\[Changed\] Translational and rotational spring-damper-actuators](#changed-translational-and-rotational-spring-damper-actuators)
  - [\[Changed\] Refactor Chrono::Vehicle suspension test rigs](#changed-refactor-chronovehicle-suspension-test-rigs)
- [Release 7.0.3 (2022-04-17)](#release-703-2022-04-17)
  - [\[Fixed\]](#fixed)
- [Release 7.0.2 (2022-04-03)](#release-702-2022-04-03)
  - [\[Fixed\]](#fixed-1)
- [Release 7.0.1 (2022-01-07)](#release-701-2022-01-07)
  - [\[Fixed\]](#fixed-2)
- [Release 7.0.0 (2021-11-15)](#release-700-2021-11-15)
  - [\[Added\] DDS communicator in Chrono::Synchrono module](#added-dds-communicator-in-chronosynchrono-module)
  - [\[Added\] New terramechanics co-simulation module](#added-new-terramechanics-co-simulation-module)
  - [\[Changed\] Chrono::Fsi API redesign](#changed-chronofsi-api-redesign)
  - [\[Changed\] Sensor to improve performance and added features](#changed-sensor-to-improve-performance-and-added-features)
  - [\[Changed\] ANCF element improvements and additions](#changed-ancf-element-improvements-and-additions)
  - [\[Added\] New Chrono::Vehicle features](#added-new-chronovehicle-features)
  - [\[Added\] New robot models](#added-new-robot-models)
  - [\[Added\] New multicore collision detection system](#added-new-multicore-collision-detection-system)
  - [\[Added\] Miscellaneous additions to Chrono::Gpu](#added-miscellaneous-additions-to-chronogpu)
  - [\[Added\] New loads for ChNodeFEAxyzrot](#added-new-loads-for-chnodefeaxyzrot)
  - [\[Added\] Analytical box-box collision detection algorithm in Chrono::Multicore](#added-analytical-box-box-collision-detection-algorithm-in-chronomulticore)
  - [\[Added\] Checkpointing capabilities in Chrono::Gpu](#added-checkpointing-capabilities-in-chronogpu)
  - [\[Fixed\] Particle volume samplers and generators](#fixed-particle-volume-samplers-and-generators)
  - [\[Changed\] SCM deformable terrain improvements](#changed-scm-deformable-terrain-improvements)
  - [\[Changed\] Miscellaneous fixes to Chrono::Vehicle API](#changed-miscellaneous-fixes-to-chronovehicle-api)
  - [\[Added\] New tracked vehicle model](#added-new-tracked-vehicle-model)
  - [\[Changed\] Support for Z up camera in Chrono::Irrlicht](#changed-support-for-z-up-camera-in-chronoirrlicht)
  - [\[Changed\] Reading and writing collision meshes in Chrono::Gpu](#changed-reading-and-writing-collision-meshes-in-chronogpu)
  - [\[Added\] Support for the Emscripten compiler targeting WebAssembly](#added-support-for-the-emscripten-compiler-targeting-webassembly)
- [Release 6.0.0 (2021-02-10)](#release-600-2021-02-10)
  - [\[Added\] New Chrono::Csharp module](#added-new-chronocsharp-module)
  - [\[Added\] RoboSimian, Viper, and LittleHexy models](#added-robosimian-viper-and-littlehexy-models)
  - [\[Added\] Contact force reporting through user-provided callback](#added-contact-force-reporting-through-user-provided-callback)
  - [\[Changed\] Chrono::Gpu module rename](#changed-chronogpu-module-rename)
  - [\[Changed\] Chrono::Multicore module rename](#changed-chronomulticore-module-rename)
  - [\[Added\] Geometric stiffness for Euler beams](#added-geometric-stiffness-for-euler-beams)
  - [\[Added\] New Chrono::Synchrono module](#added-new-chronosynchrono-module)
  - [\[Changed\] Rename Intel MKL Pardiso interface module](#changed-rename-intel-mkl-pardiso-interface-module)
  - [\[Added\] Saving POV-Ray files from Irrlicht interactive view](#added-saving-pov-ray-files-from-irrlicht-interactive-view)
  - [\[Added\] Support for modeling wheeled trailers](#added-support-for-modeling-wheeled-trailers)
  - [\[Changed\] Enhancements to Chrono::FSI](#changed-enhancements-to-chronofsi)
  - [\[Added\] New Chrono::Sensor module](#added-new-chronosensor-module)
  - [\[Changed\] Setting OpenMP number of threads](#changed-setting-openmp-number-of-threads)
  - [\[Changed\] Redesigned SCM deformable terrain](#changed-redesigned-scm-deformable-terrain)
  - [\[Added\] Tracked vehicle support in PyChrono](#added-tracked-vehicle-support-in-pychrono)
  - [\[Changed\] Constitutive models for EULER beams](#changed-constitutive-models-for-euler-beams)
  - [\[Changed\] Constitutive models for IGA beams](#changed-constitutive-models-for-iga-beams)
  - [\[Added\] Obtaining body applied forces](#added-obtaining-body-applied-forces)
  - [\[Added\] Chrono::Vehicle simulation world frame](#added-chronovehicle-simulation-world-frame)
  - [\[Changed\] CASCADE module](#changed-cascade-module)
  - [\[Changed\] Collision shapes and contact materials](#changed-collision-shapes-and-contact-materials)
- [Release 5.0.1 (2020-02-29)](#release-501-2020-02-29)
  - [\[Fixed\]](#fixed-3)
- [Release 5.0.0 (2020-02-24)](#release-500-2020-02-24)
  - [\[Changed\] Refactoring of dense linear algebra](#changed-refactoring-of-dense-linear-algebra)
  - [\[Changed\] Eigen sparse matrices and updates to direct sparse linear solvers](#changed-eigen-sparse-matrices-and-updates-to-direct-sparse-linear-solvers)
- [Release 4.0.0 (2019-02-22)](#release-400-2019-02-22)

# Unreleased (development branch) 

## [Added] Rotations and torques of FEA nodes in preCICE simulations

The preCICE adapter for Chrono multibody systems (`ChPreciceAdapterMbs`) can now exchange rotational data on a `FEA_MESH_NODES` coupling mesh: it receives `TORQUES` and sends `ROTATIONS`, `ANGULAR_VELOCITIES` and `ANGULAR_ACCELERATIONS`, in addition to the forces and the linear quantities. This requires that all nodes of the coupling FEA meshes have rotational degrees of freedom, as the nodes of Euler, Timoshenko and IGA beams do. All quantities are expressed in the absolute frame, as for rigid bodies.

The preCICE adapter for Chrono::FSI-SPH fluid systems (`ChPreciceAdapterSph`) can use the rotations of beam nodes as exact node directions (`node_directions: EXACT`), to place the BCE markers of a beam along its deformed shape. The new example `flexible_beam` (`data/precice/flexible_beam`, `demo_PRECICE_flexible_beam`) uses this option.

## [Fixed] ANCF cables with initial curvature

`ChElementCableANCF` elements that are curved in their initial configuration had wrong internal forces as soon as they moved. The internal forces of the initial configuration were subtracted as a vector with a fixed direction, so that a rotation of the element, even without any deformation, produced large forces that opposed it, and the cable was much too stiff. The axial strain and the curvature are now measured from those of the initial configuration. Results change for models with cable elements that are initially curved; elements that are initially straight, with slope vectors of unit length, are not affected. As before, the initial configuration is free of elastic forces.

## [Added] Section forces and moments of ANCF cables

`ChElementCableANCF::EvaluateSectionForceTorque` now calculates the axial force, the shear forces, and the bending moments of the cable, in the frame of the section. This function was empty, so that the beam data types of `ChVisualShapeFEA` for forces and moments (e.g., `ELEM_BEAM_MY` and `ELEM_BEAM_TX`) had no effect for cables. Note that the Y axis of a cable section is as close as possible to the global Y axis: a cable that deforms in the global XZ plane has its bending moment about the section Y axis (`ELEM_BEAM_MY`).

## [Fixed] Structural damping of ANCF cables

`ChElementCableANCF` ignored the Rayleigh damping of its section (`ChBeamSectionCableANCF::SetRayleighDamping`), and the `Rayleigh_damping` of `ANCF_CABLE` sections in YAML models: a cable was damped only if `SetAlphaDamp` was called for each element. The damping of the section is now used by all its elements. A value set with `SetAlphaDamp` replaces it for that element, and a value of 0 disables the damping of the element. Results change for models that set a nonzero section damping. The default section damping is now 0 (it was 0.01, without effect), so that models that do not set it are still undamped.

The damping force of the element is also corrected:
- The bending damping of an almost straight cable acts in all directions. Before, it acted only in the current direction of the curvature, which gave a discontinuous force and could make the HHT integrator diverge.
- Initial node velocities no longer cause a constant force in a cable with damping.

The public members `m_use_damping` and `m_alpha` of `ChElementCableANCF` were removed; use `SetAlphaDamp` and `GetAlphaDamp`.

## [Fixed] Contacts of shapes with zero collision envelope and margin

With the Bullet-based collision system, contacts of shapes for which both the collision envelope and the safe margin were zero could be missed at some time steps, or be reported several times (with SMC, this multiplied the contact forces). The distance used to discard and merge contact points, which was proportional to the sum of the envelope and the margin, now has a lower limit of 0.001 times the size of the shape. This limit can also have a small effect on contacts of bodies larger than about 300 times the sum of the envelope and the margin.

## [Changed] Sphere-cylinder contacts with the Bullet collision system

The Bullet-based collision system now uses an analytical algorithm for contacts between spheres and cylinders, instead of the general algorithm for convex shapes. The new algorithm is faster and remains accurate for small shapes and for spheres that are much smaller than the cylinder.

In contacts with spheres, the edges of a cylinder are now sharp. Previously, they were rounded by the safe margin, so a sphere in contact with an edge could be up to about 4 mm closer to the cylinder with the default margin of 0.01. Contacts of cylinders with other shapes are not affected.

## [Fixed] Barrel collision shapes

Two defects of the barrel collision shape (`ChCollisionShapeBarrel`) with the Bullet-based collision system were fixed:

- The barrel collided as if it were larger by the sum of the collision envelope and the safe margin (0.04 with the default values), in all directions. Results of all simulations with barrel shapes, such as `demo_MBS_mecanum`, change.
- Contacts on the end discs were not detected if the barrel axis was vertical. For example, a barrel standing on a horizontal floor fell through it.

The bounding boxes of `ChCollisionShapeBarrel` and `ChVisualShapeBarrel` now include the radial offset and the end discs.

## [Fixed] Contact distances between small shapes with the Bullet collision system

The Bullet-based collision system could report wrong distances between convex shapes, or miss their contacts, if the shapes were smaller than about one length unit (1 m in SI units) and Bullet was built in single precision (the default). For example, a sphere of radius 27 mm that penetrated the flat face of a cylinder of radius 170 mm by 0.1 mm was reported as separated by 6.4 mm. Two absolute tolerances of the Bullet distance algorithm were too large for such shapes and are now much smaller.

In addition, the inward safe margin (see `ChCollisionModel::SetSafeMargin()`) was not reduced correctly for boxes, cylinders, rounded boxes, rounded cylinders, and convex hulls that are thin compared to it. With the default margin of 0.01, a cylinder of height 10 mm resting on a flat floor could settle tilted and several millimeters too high. The margin is now reduced for these shapes, including convex hulls that are thin in a direction not aligned with the axes of the collision model.

Finally, the Bullet distance algorithm could report the contact points of a rejected iteration, not consistent with the contact distance and normal. This was rare and also affected large shapes; it could displace a contact point or discard the contact.

Results of simulations with contacts between small shapes can change.

## [Fixed] Wrong solutions of stiff problems with the SparseQR solver

`ChSolverSparseQR` could return a wrong solution, without any error, for systems with both very stiff elements and constraints. The solver detects redundant equations, such as redundant constraints, and it took some valid equations for redundant ones because their terms were much smaller than the stiffness terms. For example, a static analysis of a steel rotor in bearings moved its flywheel up by 16 mm instead of down by 6 mm. The solver now scales the rows and columns of the matrix before the factorization.

Static analyses are the most exposed; check previous results of models that combine stiff finite elements and constraints. `SetChronoSolver()` in the C++ and Python demos selects this solver if the requested direct solver is not available. A call to `SetConditioningFactor()` that worked around this problem is no longer needed.

## [Fixed] ANCF brick element 3813_9 and FEA terrain

Several defects of `ChElementHexaANCF_3813_9` (issue #922) and of the vehicle terrain `FEATerrain`, which uses this element, were fixed. Results of models with the Hencky strain formulation, including all models with an `FEATerrain`, change.

- With the Hencky formulation, the internal forces depended on the orientation of the element in the global frame. Elements with their edges along the global axes did not have this error; other elements gave wrong results or diverged.
- With the Hencky formulation, the internal forces were also multiplied by the local volume ratio: they were too large in expansion and too small in compression, for any orientation of the element. The difference is small for small strains and grows with the change in volume.
- With both formulations, the geometric part of the stiffness matrix was not consistent with the stresses. This affects the convergence of the Newton iterations, but not the converged results. The default Green-Lagrange formulation is otherwise unchanged.
- The reference configuration of the element must be a rectangular box, in any orientation, with the dimensions given in `SetDimensions()`. The element now prints a warning if this is not the case, since its strains and stresses are then not correct.
- `FEATerrain` fixed the wrong nodes on two of its sides, or crashed, if the numbers of divisions in the x and y directions were different. In addition, the off-diagonal entries of its initial plastic strain tensor were not initialized. If your code calls `SetCCPInitial()`, make sure that it sets all entries of the tensor; see `demo_FEA_hexaANCF_3813_9`.

## [Fixed] Composite ANCF shells 3443 and 3833 and 8-node ANCF tires

Several defects of `ChElementShellANCF_3443`, `ChElementShellANCF_3833` and the 8-node mesh of `ChANCFTire` were fixed (issue #923). Results of models with orthotropic or multilayer shells of these types, and of 8-node ANCF tires, can change significantly.

- The material axes of an orthotropic layer were the global axes, whatever the orientation of the shell. They now follow the element, as in `ChElementShellANCF_3423`: the fiber angle is measured from the first element axis (from the first node to the second), about the normal to the shell. `GetGreenLagrangeStrain()` and `GetPK2Stress()` return components in the global frame.
- The in-plane stiffness of a layer was rotated by the opposite of its fiber angle. A positive angle now has the same meaning as in `ChElementShellANCF_3423`; if fiber angles were negated in a model to compensate, change them back. Layers at 0 or 90 degrees are not affected by this change.
- In a shell with several layers, each layer was placed too low through the thickness, even with isotropic layers. The mass of a curved shell with a midsurface offset was also inaccurate.
- With the `PreInt` method for the internal forces, round-off errors produced spurious forces that grew with the distance of the element from the global origin. This is also fixed for `ChElementHexaANCF_3843`.
- In the 8-node mesh of `ChANCFTire`, the first element axis ran across the tire profile. It now runs around the circumference, as in the 4-node mesh, so the same ply angles describe the same tire with both element types.
- The 8-node mesh of `ChANCFTire` contained nodes that did not belong to any element, which made the system matrix singular. These nodes are no longer created, so the indices of the nodes in the mesh are different.

Flat or curved shells with a single isotropic layer, no midsurface offset and the default `ContInt` method are not affected.

## [Fixed] Stiffness of the ANCF 3243 and 3333 beam elements

Three defects of `ChElementBeamANCF_3243` and `ChElementBeamANCF_3333` were fixed (issue #921). Results of models with these elements may change.

- The stiffness depended on the orientation of the beam in the global frame, because the material law, which is defined in the axes of the beam, was applied to strains in the global axes. An isotropic cantilever at 45 degrees from the global X axis deflected 13% more than the same beam along X. The strains are now expressed in the axes of the beam in its reference configuration. Beams along the global X axis with their cross section along Y and Z are not affected, nor are isotropic beams with a zero Poisson's ratio and both shear correction factors equal to 1. `GetGreenLagrangeStrain()` and `GetPK2Stress()` return components in the global frame.
- `ChMaterialBeamANCF` applied its two shear correction factors to the wrong directions: the factor for shear along the local y axis scaled the shear stiffness along z, and vice versa. The factors now follow the documentation (first y, then z), as do the two values of `shear_correction` in a YAML model. Materials with equal factors are not affected; if the two values were swapped in a model to compensate, swap them back.
- With the `PreInt` method for the internal forces, round-off errors produced spurious forces that grew with the distance of the element from the global origin: about 5 N at 10 m and 6.7 kN at 100 m for an undeformed 3333 element with an axial stiffness EA of 1.25e6 N. Nodal positions are now measured from the first node of the element, which reduces these forces to the level of the `ContInt` method (the default).

## [Fixed] Structural damping of the IGA beam element

`ChElementBeamIGA` computed the rate of the axial and shear strains without the rotation of the section. As a result, a rigid rotation of a damped beam produced damping forces, and bending vibrations were damped twice as much as specified: with `ChDampingCosseratRayleigh`, the damping ratio of a cantilever corresponded to 2 beta instead of beta. The strain rate is now zero in any rigid body motion, the damping ratio matches the specified value, and the damping matrix is symmetric. The results of IGA beams with structural damping (any `ChDampingCosserat` model) change: they are less damped in bending. If a damping parameter was tuned to match a measured response, tune it again. IGA beams without structural damping are not affected.

## [Fixed] Convergence reported by the static analyses

`ChSystem::DoStaticAnalysis()`, `DoStaticLinear()`, `DoStaticNonlinear()` and `DoStaticNonlinearRheonomic()` always returned `true`. They now return `false` if the setup of the linear solver fails or if the Newton iteration of a nonlinear analysis does not converge within its maximum number of iterations. The incremental analysis (`ChStaticNonLinearAnalysisIncremental`) reports the convergence of its last load step. In verbose mode, the nonlinear analyses also print a message if they do not converge. Code that checks the returned value may now report failures that went unnoticed; if so, allow more iterations or use a tolerance that can be reached.

The virtual function `ChStaticAnalysis::StaticAnalysis()` now returns `bool` instead of `void`; update any class derived from `ChStaticAnalysis`. The first argument of `DoStaticNonlinear()`, the maximum number of Newton iterations, was renamed from `nsteps` to `max_num_iterations`.

## [Fixed] Initial velocities of bodies in YAML models

The initial velocities of a body in a YAML MBS model are now those of its reference frame, as documented; they were applied to the center of mass frame. The initial linear velocity is now expressed in the model frame, so it rotates with the frame passed to `Populate()`. Results change for models with initial velocities if the center of mass frame of the body differs from its reference frame, or if the model is created in a rotated frame.

## [Added] CSV output format

The new class `ChOutputCSV` writes simulation output as comma-separated values: one row per output frame and one column per output quantity, with the column names in the first row. Each row is written as the simulation proceeds, so results are not lost if a simulation is interrupted. This format is available wherever an output format can be selected: `ChOutput::Format::CSV` in C++ (e.g., in `ChVehicle::SetOutput()`), and `format: CSV` in the `output` section of a YAML simulation file. The output mode (`FRAMES` or `SERIES`) does not apply to it.

## [Added] FEA beam elements in YAML models

A YAML MBS model can now use all beam types listed in its schema: `EULER`, `TIMOSHENKO`, `IGA`, `ANCF_3243` and `ANCF_3333`, in addition to `ANCF_CABLE`.

- `EULER`, `TIMOSHENKO` and `IGA` beams use sections of type `EULER_SIMPLE`, `TIMOSHENKO` and `COSSERAT`, respectively. A section is circular, rectangular, or defined by its area properties.
- `ANCF_3243` and `ANCF_3333` beams use a material of type `BEAM_ANCF` and the `section_dimensions` of the beam.
- All these beams require the `up` direction, which is the Y axis of the cross-section.
- Beams can be connected to bodies (`NODE_FRAME` constraints, for all beam types) and to each other (new `NODE_NODE` constraints). With the option `lock_rotation`, a beam is clamped to the body or welded to the other beam.
- `TIMOSHENKO` beams can be tapered, with a second section at the end of the beam (`section_end`).
- A beam can start in motion: with the rigid motion of a body (`initial_velocity_body`), or with given linear and angular velocities.

See `data/yaml/fea/model_beams.yaml` and the documentation of the YAML schema for MBS models.

## [Added] Soil settling and initial soil pressure for CRM terrain

`CRMTerrain::EnableSettling()` adds an initial phase in which the soil settles under its own weight. The phase ends when the soil is at rest, as measured by the root mean square speed of the SPH particles relative to scales set by the soil properties, soil depth and gravity. It ends no later than a maximum settling time, which is set from the soil properties unless specified by the caller. `CRMTerrain::IsSettling()` tells the calling program when it can load the soil.

- `ChWheelTestRig` uses this settling phase by default for CRM terrain, instead of a fixed duration of 0.5 s. `SetSettlingTime()` (`settling_time` in a YAML specification) now sets the maximum settling time for CRM terrain; `GetSettlingTime()` returns the actual duration of the settling phase, and the new `IsSettling()` indicates if the terrain is still settling.
- `CRMTerrain` and `ChWheelTestRig` now initialize the soil pressure from self-weight by default, which slightly changes simulation results. To start from zero pressure as before, register a `ChFsiFluidSystemSPH::ParticlePropertiesCallback` with a `CRMTerrain`, or set `TerrainParamsCRM::depth_based_pressure` (`depth_based_pressure` in a YAML specification) to `false` for the test rig.

## [Added] Joint limits in YAML models

Kinematic joints in a YAML MBS model accept motion `limits`, which work with all solvers:

- Limits can be specified for revolute, prismatic, cylindrical, point-line, point-plane and spherical joints. The limit of a spherical joint is a cone about the joint `axis`. Lock and universal joints, and bushings, do not support limits.
- Each of `min` and `max` can be omitted. Each is either a number (a rigid limit) or an object with a `value` and a `cushion`, a zone before the limit with its own `stiffness` and `damping`. The limit of a spherical joint is compliant only and requires a cushion.
- The limited coordinate is the motion of `body1` relative to `body2`, measured from the initial configuration, so the range must include 0.

See `data/yaml/mbs/model_joint_limits.yaml` and the documentation of the YAML schema for MBS models.

## [Fixed] SCARA industrial robot and its kinematics

The screw of the SCARA robot models (`IndustrialRobotSCARA` and `IndustrialRobotSCARA_CAD`) now moves vertically and rotates as commanded; a positive setpoint of the fourth motor raises it. Its translational motor acted along a horizontal axis, and the passive joints between the forearm and the screw opposed both of its motors, so that the screw followed only part of a commanded translation or rotation.

The analytical kinematics (`IndustrialKinematicsSCARA`), constructed with the coordinates of the markers of the robot, now matches the robot. `GetFK()` applied the elbow rotation at the shoulder. `GetIK()` returned a wrong vertical displacement for a robot base away from the origin, and wrong angles for a negative rotation of the tool.

## [Fixed] Joint limits and prismatic motors in the URDF parser

`ChParserURDF` now applies the limits of passive joints as defined by URDF, for the motion of the child link relative to its parent. The limits of revolute joints were mirrored: a range `[lower, upper]` was applied as `[-upper, -lower]`. A model with limits changed to compensate for this must go back to the URDF definition. The limits of prismatic joints had no effect. Actuated joints (motors) have no limits, as before.

The motor of an actuated prismatic joint now acts along the joint axis; it moved the child link in a direction perpendicular to that axis. As for actuated revolute joints, a positive motor function moves the child link in the negative direction of the URDF joint.

## [Fixed] Unilateral distance constraints with linear solvers

The unilateral modes of `ChLinkDistance` (`UNILATERAL_MAXDISTANCE`, such as a rope, and `UNILATERAL_MINDISTANCE`) now work with the linear solvers, direct and Krylov, in the same way as the joint limits (see the next entry). Until now they required a VI solver: a linear solver held the distance at its imposed value at all times, so a slack rope jumped to its full length in the first step. The bilateral mode, and the unilateral modes with a VI solver, work as before.

## [Fixed] Joint limits with linear solvers

The limits of `ChLinkLock` joints (`LimitX()`, `LimitRz()`, etc.) now work with the linear solvers: the direct solvers (SparseLU, SparseQR, Pardiso MKL and MUMPS) and the Krylov solvers (MINRES, GMRES and BiCGSTAB). Until now, only the VI solvers (PSOR, APGD, BB, ADMM and the other `ChSolverVI` solvers) treated a limit as a stop. A linear solver enforced the lower and the upper limit at all times: a joint in its range jumped to the middle of the range with SparseQR, SparseLU failed on the singular system matrix, and the Krylov solvers diverged.

With a linear solver, each stop is now either closed (the joint coordinate is held at the limit) or open for a whole step, as decided at the start of the step. A stop closes when the joint would reach the limit within the step at its current rate, and it opens again when its reaction pulled in the last two steps. With HHT, the joint stays at the limit after an impact, but its velocity and its reaction oscillate for some tens of steps. With Newmark, use some numerical damping (`SetGammaBeta()` with a gamma above 0.5): without it, the oscillation does not decay, and the stop may not open again. The VI solvers handle the limits as before.

Other changes, with every solver:
- The limits of a `ChLinkLockFree` joint work (before, the body passed through them or the simulation failed).
- `GetReaction1()` and `GetReaction2()` return the correct torque for a joint at a rotation limit (before, it was too large by a factor of 1/cos(θ/2) at a joint angle θ) and for a joint at a translation limit away from the joint origin (before, the moment of the limit force was missing). The motion of the joint was not affected.
- The reaction of a limit is correct with HHT (before, it was up to 1/(1+α) times too large, 25% with the default α = -0.2).
- A system with joint limits can be saved in a checkpoint (before, saving failed).

## [Changed] Explicit integrators with lumped masses

Lumped masses and penalty constraints are now two separate settings. The mass lumping of the explicit integrators, which avoids the solution of a linear system, is selected by setting a `ChSolverLumped` solver in the system. The option of the integrator now only sets the penalty forces for the constraints: without a lumped-mass solver, a linear system is still solved. Code that called `SetDiagonalLumpingON()` needs both:

```cpp
integrator->SetConstraintsAsPenaltyON(Ck, Cr);
sys.SetSolver(chrono_types::make_shared<ChSolverLumped>());
```

| Old name                                     | New name                                                  |
| -------------------------------------------- | --------------------------------------------------------- |
| ChTimestepperExplicit::SetDiagonalLumpingON  | rename: ChTimestepperExplicit::SetConstraintsAsPenaltyON  |
| ChTimestepperExplicit::SetDiagonalLumpingOFF | rename: ChTimestepperExplicit::SetConstraintsAsPenaltyOFF |
| ChLumpingParms                               | rename: ChConstrParms                                     |

A class that overrides `StateSolve()` or `StateSolveA()` of an integrable object must update the type of the last argument to `ChConstrParms*`.

The new `ChSolverLumpedPSOR` solver runs PSOR iterations with the lumped masses, so that it also accepts finite elements. With the new `ChTimestepperExplicitProjected`, which follows each step of an explicit integrator with a projection on the constraints, it supports joints and NSC contacts without penalty forces. See `demo_FEA_explicit_projected`.

## [Changed] Serialization of enums and of tagged objects

The macros that map an enum to the names written in an archive now take the name of the mapper, and the mapper is an object that can be used directly:

```cpp
CH_ENUM_MAPPER_BEGIN(MyEnum_mapper, MyEnum)  // was: CH_ENUM_MAPPER_BEGIN(MyEnum)
CH_ENUM_VAL(VALUE_A)
CH_ENUM_VAL(VALUE_B)
CH_ENUM_MAPPER_END(MyEnum_mapper)            // was: CH_ENUM_MAPPER_END(MyEnum)

archive_out << CHNVP(MyEnum_mapper(value), "value");  // was: MyEnum_mapper mapper; archive_out << CHNVP(mapper(value), "value");
```

The values passed to `CH_ENUM_VAL` must not be qualified with the name of the enum (`SPHERE`, not `Type::SPHERE`). The enums of the Chrono classes that had qualified values (for example the types of collision shapes, functions, geometries, link locks, solvers and integrators) are therefore written without the qualifier, and JSON and XML archives from earlier versions that contain these values no longer load. Binary archives store the enums as integers and are not affected.

An archive can also identify objects by their tags, for models that are split over several processes or saved in parts:

- `ChArchiveOut::SetUseGetTagAsID()` uses the value of `GetTag()`, where a class has this function, as the object ID in the archive, and `ExternalTags()` lists the tags of the objects to be saved only as references.
- The `NVP_SHALLOW` and `NVP_SHALLOWCONTAINER` flags of `CHNVP` mark pointers and containers that are left out of an archive with `SetCutShallowPointers()` and `SetEmptyShallowContainers()`.
- `ChArchiveSetUniqueTags` gives a unique tag to every object of a system, and `ChArchivePointerMap` collects the map between tags and objects (`chrono/serialization/ChArchiveUtils.h`).
- `std::unordered_set` containers can be serialized.

## [Fixed] Stiffness and damping of solid and bar elements

Several errors in finite elements are fixed. Results change for the models that use them:

- `ChElementHexaCorot_20`: the derivatives of the shape functions of the last four mid-edge nodes did not match the node numbering, which gave a wrong stiffness matrix.
- `ChElementTetraCorot_10`: the mass-proportional part of the Rayleigh damping forces used the coefficient beta instead of alpha.
- `ChElementTetraCorot_4`, `ChElementTetraCorot_10`, `ChElementHexaCorot_8` and `ChElementHexaCorot_20`: the damping matrix omitted the mass-proportional part of the Rayleigh damping when it was requested without the mass matrix.
- `ChElementBar`: the geometric stiffness was divided by the initial length of the bar instead of its current length.
- Constraints on the three nodes of a triangle (contacts on FEA meshes and `ChLinkNodeFace`): the product of the constraint Jacobian and a vector read the entries of the second node in place of those of the third, which affected the solvers that use this product, such as GMRES and MINRES.

## [Added] Option to build without -march=native

With GCC and Clang and `CH_USE_SIMD` on, Chrono is compiled with `-march=native`: the binaries use every instruction set of the build machine and may fail with an illegal instruction on another machine. The new CMake option `CH_SIMD_NATIVE` (default on, which keeps this behavior) turns this off. Chrono then detects the supported instruction sets one by one (AVX2, AVX, SSE, FMA, NEON) and compiles with explicit flags, such as `-mavx2 -msse4.2 -mfma`, as it does with MSVC. These lower levels can be disabled further with `SIMD_USE_AVX2` and `SIMD_USE_AVX`. The PyChrono conda packages for Linux and macOS are now built with `CH_SIMD_NATIVE` off, so that they run on machines other than the build machine.

Only this detection defines the `CHRONO_HAS_SSE`, `CHRONO_HAS_AVX` and `CHRONO_HAS_FMA` macros in `ChConfig.h`, which enable the explicit SIMD code of the multicore math types (used by Chrono::Multicore and the multicore collision detection); a native build leaves them undefined. The FMA test of the detection, which always failed with GCC because of a malformed flag string, is fixed.

## [Changed] Vector arguments passed by const reference

The functions of the Chrono libraries that took a `std::vector` argument by value and only read it now take it by const reference, in the core and in all modules (for example `ChElementBeamIGA::SetNodesGenericOrder()`, `ChKRMBlock::SetVariables()`, `ChConstraintNgeneric::SetVariables()`, the constructors of the modal analyses, and the Chrono::Vehicle suspension test rigs). Calls to these functions do not change. A class that overrides one of the two virtual functions among them, `ChElementBeamIGA::SetNodesGenericOrder()` or `UpdateActuators()` of the suspension test rigs, must update its signature: without the `override` specifier, a function with the old signature is no longer called.

## [Fixed] FSI-SPH solids that extend outside the active domains

With active domains (`SetActiveDomain()`), the markers outside every active domain become inactive after the free-flow phase and are left out of the sorted marker arrays. This also happened to the BCE markers of rigid bodies and FEA meshes when an active domain (with its envelope) did not cover the whole solid. The BCE state updates and the force reductions still accessed these markers through the sort map, with stale indices: they overwrote the data of other markers or wrote out of bounds, which gave wrong FSI forces or an illegal memory access. The BCE markers of rigid bodies and FEA meshes are now always active. When the active domains cover the solids, the results do not change.

## [Removed] ChLinkLockClearance

The `ChLinkLockClearance` class (a revolute joint with radial clearance, built on `ChLinkLock`), which was marked as obsolete, is removed, together with the `CLEARANCE` value of `ChLinkLock::Type`. A revolute joint with clearance can be modeled with two bodies in contact, for example a pin in a hole.

## [Added] Reactions of ChLinkRevoluteTranslational

`ChLinkRevoluteTranslational` now reports its reactions. `GetReaction1()` and `GetReaction2()` returned zero, since the reactions were not implemented. The reaction force and torque on body 1 are expressed in link frame 1, at the revolute point; those on body 2 in link frame 2, at the translational point.

## [Fixed] Transmission ratio of an elastic gear set from its radii

`ChShaftsElasticGear::SetTransmissionRatioFromRadii()` set a positive transmission ratio for a pair of external gears and a negative one for a gear meshing with an internal gear, the opposite of the convention w2 = t*w1 of `ChShaftsElasticGear` and `ChShaftsGear`. External gears therefore co-rotated. The ratio is now t = -Ra/Rb for external gears, which counter-rotate, and t = Ra/Rb with an internal gear.

## [Fixed] Reactions of the shaft-body constraints

`ChShaftBodyRotation` and `ChShaftBodyTranslation` reported their reactions with the wrong sign: `GetTorqueReactionOnShaft()`, `GetTorqueReactionOnBody()`, `GetForceReactionOnShaft()` and `GetForceReactionOnBody()` returned the negative of the torque or force that the constraint applies to the shaft or to the body. They now return the applied reactions. The dynamics do not change, only the reported reactions and the values computed from them:

- `GetChassisReactionTorque()` of the shaft-based engine and transmissions of Chrono::Vehicle (`ChEngineShafts`, `ChAutomaticTransmissionShafts`, `ChManualTransmissionShafts`) now returns the reaction torque on the chassis, as documented. It returned the reaction on the motor block (or transmission block) shaft, which has the opposite sign: when the engine applies a positive torque to the crankshaft, the reaction torque on the chassis is negative.
- `GetInnerTorque1()` and `GetInnerTorque2()` of `ChLinkMotorRotationDriveline`, and `GetInnerForce1()`, `GetInnerForce2()` and `GetInnerTorque2()` of `ChLinkMotorLinearDriveline`, now return the reactions on the inner shafts, with the opposite sign. `GetMotorTorque()` and `GetMotorForce()` of these motors do not change: they return the torque or force on body 1, as the other motors do.

## [Fixed] Transient Poisson problems with ChElementTetraCorot_4_P

`ChElementTetraCorot_4_P`, the tetrahedron for scalar Poisson problems (thermal and electrostatic fields, `ChContinuumPoisson3D` materials), had the capacitance term c dP/dt in its damping matrix but not in its internal forces. Only the linearized Euler integrators, which take the damping force from the damping matrix, gave the transient solution: the Newton-based integrators (implicit Euler, HHT, and the others) jumped to the steady state in the first step, or nearly froze the field. The internal forces now include the capacitance term, with the same lumped capacitance as the damping matrix, so all implicit integrators solve the transient problem. For example, a node cooling with a time constant of 1 reaches 0.368 after one time constant with both Euler integrators and with HHT (exact: exp(-1) = 0.3679). The results of the linearized Euler integrators do not change.

## [Fixed] Tangent matrices of the IGA beam element

`ChElementBeamIGA` computes its stiffness and damping matrices by finite differences of its internal forces. The rotation of the first node, which is the reference for the interpolation of the section rotations, was read from the node instead of the perturbed state, so the stiffness columns of that rotation were about 3% off. In addition, the default increment of the finite differences, `ChElementBeamIGA::Delta`, was 1e-10, which left round-off errors of up to 1e-3 in the other columns. The reference rotation now comes from the evaluated state and the default increment is 1e-7, so all columns match the derivative of the internal forces to about 1e-6. The tangent matrices enter the Newton iterations of the implicit integrators and the single solve of the linearized Euler integrators, so results with IGA beams change slightly.

## [Fixed] Damping matrix of the ANCF 3423 shell element

`ChElementShellANCF_3423` condenses its enhanced assumed strain (EAS) parameters out of the element. With structural damping (`SetAlphaDamp`), these parameters depend on the strain rate, but the damping matrix left out their contribution: it differed from the velocity derivative of the internal force by about 13%. The damping matrix now includes it. The EAS parameters are also updated in every evaluation of the internal force; they were left unchanged when the EAS residual was below a fixed tolerance, so the force did not follow small changes of the state. The damping matrix now matches the derivative of the force, and the implicit integrators converge faster: the HHT Newton iterations of the orthotropic shell unit test drop from 773 to 270. The results of damped ANCF 3423 shells, such as the ANCF tires, change slightly.

## [Fixed] Transverse normal strain of the ANCF 3423 shell element

In the derivative of the transverse normal strain with respect to the nodal coordinates, `ChElementShellANCF_3423` took the transverse shear contribution from a single entry of its derivative instead of the entry of each coordinate, both in the internal forces and in their Jacobian. The strain itself was correct. The term is nonzero only where the director of the shell is not normal to the element midsurface, for example in curved meshes whose nodal directors follow the curved surface, such as those of the ANCF tires. In a homogeneous shear of an element whose reference director is tilted by 14 degrees, the internal force was 2.5% off and the stiffness 22% off. The results of such meshes change.

## [Fixed] Convergence of the APGD solver

Since Chrono 5.0.0, `ChSolverAPGD` used the gradient of its objective only in the projected gradient step: its line search, its backtracking step and its restart test left out the right-hand side of the problem. The solver still returned the best iterate it found, but it converged poorly. In a stack of five boxes, the boxes still moved at 1e-2 to 2e-2 after one second (about 5e-4 now), a box that should stick on an incline crept and rotated, and compliant contacts settled at 57% of the penetration that their compliance prescribes. With the correct gradient, the line search also needs fewer steps: the stack of boxes runs about three times faster.

## [Fixed] Compliant NSC contacts with PSOR

The iterative solvers that scale each constraint by its Schur complement (PSOR, PJacobi, Barzilai-Borwein, ChSolverLumpedPSOR, and the preconditioner of ADMM) give the three rows of an NSC contact a common Schur complement, since the projection on the friction cone needs the same scaling on the three rows. This common value was the average of the three Schur complements, compliance terms included. The compliance term of a compliant contact is on its normal row, so for a large enough compliance the average was much smaller than the Schur complement of that row, and PSOR over-relaxed it and did not converge: the normal multiplier stayed at zero and bodies fell through compliant contacts. For a sphere of mass 4.2 with a step of 1e-3, a compliance of 5e-6 was enough.

The common value is now the average of the three Schur complements without their compliance terms, plus the largest compliance term. PSOR now gives compliant contacts the static penetration that their compliance prescribes, and the correct friction forces. The results of contacts without compliance do not change.

## [Fixed] Objects conveyed by ChFeeder

`ChFeeder` imposes the conveying speed through the tangential rows of the NSC contacts with the feeder object. It overwrote the entries of these contacts in the constraint vector, including the term that closes the gap in the normal row, so the conveyed objects stayed at the distance at which their contacts were first detected, up to the collision envelope above the feeder surface. They now rest on it.

## [Fixed] Restitution and compliance of NSC contacts

Three defects of the NSC contacts (`ChContactNSC`) are fixed:

- The minimum rebound speed (`ChSystemNSC::SetMinBounceSpeed`) was left uninitialized when this setting moved to `ChContactContainerNSC` in Chrono 9.0.0, and a copy of a system did not keep it. Its documented default, 0.15, is restored. A contact material has a default coefficient of restitution of 0.4, so this threshold applies to every NSC contact whose restitution was not set to 0: without it, contacts that should settle bounce instead. For example, a stack of five boxes with the default materials and a step of 1e-3 still moved at about 0.1 after one second, and moves at about 3e-4 with the threshold.
- A contact with restitution now bounces if the gap between the two shapes closes within the step at the approach speed. The test used the rebound speed (the coefficient of restitution times the approach speed), so a contact detected at a gap between these two distances first settled, which slowed the shapes down, and then bounced at a lower speed. The effective coefficient of restitution depended on the step size and on the gap at detection: a sphere dropped with a coefficient of 0.5 rebounded with a ratio of 0.39 with a step of 1e-3.
- The contact container reuses its contact objects from one step to the next, and a contact object set its compliance terms only for compliant contacts. A rigid contact could therefore keep the compliance of the compliant contact that last used the same object.

The results of NSC models change, in particular those of models with restitution or compliant contacts, and of models that did not call `SetMinBounceSpeed`.

## [Fixed] Constraints between fixed or sleeping bodies

A constraint whose variables are all inactive, such as a joint between two fixed bodies or a contact between a body that was put to sleep and a fixed body, has an empty Jacobian row. The solvers handled such a row badly: ADMM with its diagonal preconditioner returned NaN for the whole system, PSOR and PJacobi divided by its zero Schur complement, Barzilai-Borwein returned a wrong solution, and SparseLU failed to factorize the system matrix. With sleeping bodies and PSOR, the NaN multiplier of such a contact spread to the bodies when they woke up.

Such a constraint now stays in the system, so that the numbering of the constraints does not change, but it takes no part in the solution: its multiplier is zero. Each time the constraints are inserted, the system descriptor marks these constraints as decoupled (`ChConstraint::IsDecoupled()`), based on the new virtual function `ChConstraint::HasActiveVariables()`, and enters them in the system with a unit compliance and a zero right-hand side. The iterative solvers that update one constraint at a time (PSOR, PJacobi and the lumped PSOR) skip them.

`ChSystemDescriptor::SchurComplementUpdateConstraints` also updates every active constraint now. When inactive constraints were in the list, for example after `ChSystem::RemoveRedundantConstraints`, the last active constraints (typically contacts) kept a stale or zero Schur complement, and the iterative solvers turned them into NaN.

## [Fixed] Jacobian of the revolute-spherical joint

`ChLinkRevoluteSpherical` keeps the spherical point on body 2 in the plane through the revolute point normal to the revolute axis of body 1, `dot(dir1, pos2 - pos1) = 0`. The Jacobian of this constraint with respect to the rotation of body 1 left out the rotation of the axis `dir1`, so the joint drifted whenever body 1 rotated. It now includes both the motion of the revolute point and the rotation of the axis, and matches the derivative of the constraint; the joint was already exact when body 1 is fixed.

In Chrono::Vehicle, this joint connects the chassis (body 1) to the steering link of the Pitman arm steering mechanisms (`ChPitmanArm` and `ChPitmanArmShafts`). For an HMMWV turning at 10 m/s, the largest violation of the joint dropped from 8.4e-2 m to 1.9e-4 m with `ChPitmanArmShafts`; with `ChPitmanArm`, the violation was small, but the path of the vehicle after 8 s in the turn changes by about 0.6 m.

## [Fixed] Truss term of the angled shaft gearbox

`ChShaftsGearboxAngled` imposes its transmission ratio on the speeds of the two shafts relative to the truss body, `t0 * (w1 - wt.dir1) = w2 - wt.dir2`, where `wt` is the angular velocity of the truss. The truss term of the constraint had the wrong sign, so a gearbox on a rotating truss drove its shafts: a gearbox turning rigidly with its truss did not stay at rest relative to it. The constraint Jacobian, the velocity residual and `GetTorqueReactionOnBody()` now use `dir2 - t0 * dir1`, as `ChShaftsGearbox` does for a single direction. `Initialize()` also normalizes the two shaft directions, as `SetShaftDirection1()` and `SetShaftDirection2()` already did.

In Chrono::Vehicle, the angled gearbox is the conical gear of all shaft-based drivelines (`ChShaftsDriveline2WD`, `ChShaftsDriveline4WD`, `ChShaftsDriveline6WD`, `ChShaftsDriveline8WD` and the tracked `ChTrackDrivelineBDS`), with the chassis as truss. Results of vehicles with these drivelines change whenever the chassis pitches or rolls. For an HMMWV with the 4WD shafts driveline accelerating from rest and braking, the error in the speed relation of the conical gears dropped from 0.4 rad/s to 0.02 rad/s, and the peak pitch rate of the chassis rose from 0.21 rad/s to 0.29 rad/s.

## [Fixed] Loads on fixed nodes and loads with numerical Jacobians

The generic loads `ChLoad`, `ChLoadCustom` and `ChLoadCustomMultiple` now apply their forces to the right nodes when the loaded object has fixed nodes. The load vector of an object holds one block per node, fixed nodes included, but `ChLoad` and `ChLoadCustom` skipped the rows of a fixed node when adding the vector to the system: every node after a fixed one received the force computed for the node before it, and the force computed for the last node was lost. This affected, for example, `ChLoaderGravity` and `ChLoaderPressure` on FEA elements or element faces with a fixed node, and any custom load on such an element. The products with a load mass matrix (`LoadIntLoadResidual_Mv`, `LoadIntLoadLumpedMass_Md`) had the same error in all three classes, including `ChLoadCustomMultiple` on a fixed body, for example a body-body load attached to a fixed ground; its force was already applied correctly.

Loads on a single fixed node had a similar error. A fixed `ChNodeFEAxyz` (and the nodes derived from it) or `ChNodeFEAxyzrot` reported its block of coordinates as active, and a fixed node shares its offset with the next node of its mesh, so a load on a fixed node acted on the next node instead. For example, a spring or bushing between a free node and a fixed node also pushed the node after the fixed one, and a bushing from a fixed `ChNodeFEAxyzrot` placed first in its mesh had no effect on the free node. Loads on objects without fixed nodes are not affected.

A stiff load whose Jacobian is computed by finite differences (`ChLoad`, `ChLoadCustom` and `ChLoadCustomMultiple`, for example the bushings) now keeps its load vector, and the values it reports (such as the force of a bushing), at the current state. They were left at the last perturbed state of the Jacobian evaluation, which shifted the force by the perturbation times the velocity derivative of the force.

## [Fixed] Damping counted twice by the linearized Euler integrators

`EULER_IMPLICIT_LINEARIZED` (the default integrator) and `EULER_IMPLICIT_PROJECTED` no longer count a velocity-dependent force twice when its velocity Jacobian (its damping matrix) is in the system matrix. These integrators solve one linear system for the new velocities, with the forces evaluated at the start of the step, and the damping matrix in the system matrix applied the velocity dependence a second time: a damper acted as if its coefficient were doubled (a stiff `ChLinkTSDA` with damping ratio 0.1 decayed as with 0.2), and with `h c / m > 1` a damped velocity changed sign at every step instead of decaying. The right-hand side now includes the damping matrix times `h` times the velocities at the start of the step, so that each step is the linearization of backward Euler about the state at the start of the step; for a linear damper, the step is exactly backward Euler. Results change, and now have the intended damping, for models with the following items under these two integrators: stiff `ChLinkTSDA` (including its internal ODE states) and `ChLinkRSDA`; stiff loads (`ChLoad`, `ChLoadCustom` and `ChLoadCustomMultiple` with a damping Jacobian, for example the `ChLoadBodyBodyBushing` classes); stiff `ChExternalDynamicsODE` and `ChExternalDynamicsDAE` items (for example hydraulic actuators and `ChExternalFmu`); and `ChShaftsGear` and `ChLinkLockGear` with compliant teeth. In FEA models, results change for the elements with internal damping: `ChElementBar` and `ChElementSpring` (damped by default); the corotational tetrahedra and hexahedra with Rayleigh damping; `ChElementBeamEuler`, `ChElementBeamIGA` and `ChElementBeamTaperedTimoshenko`, through their Rayleigh or section damping and the gyroscopic terms of the section inertia; the ANCF cable, beam, shell and brick elements with damping, except `ChElementHexaANCF_3813`, whose damping matrix has no matching force; and `ChElementShellReissner4` with damped layer materials. They also change for the multiphysics models `ChFEModelThermal`, whose heat conduction was counted twice (the temperature is a velocity-level state), `ChFEModelDeformation` with viscous materials and `ChFEModelThermoDeformation`, and for `ChFfrfBody` with modal damping. Damping tuned against the previous behavior may need to be revised. Results do not change for models without such items, with a lumped-mass solver, or with the other integrators. The reduced `ChCmsAssembly` of Chrono::Modal does not add the term yet.

A physics item adds the term through the new virtual function `ChPhysicsItem::IntLoadResidual_Rv`, a load through `ChLoadBase::LoadIntLoadResidual_Rv`, and an FEA element through `ChElementBase::EleIntLoadResidual_Rv`. Each adds the product of the item's damping matrix with a given vector, and by default adds nothing. An item that provides a velocity Jacobian, through a KRM block or otherwise, should override it, but only if that Jacobian is the derivative of a force that the item adds in `IntLoadResidual_F`. Elements derived from `ChElementGeneric` can implement it with `LoadResidualRvFromKRM`, which multiplies the damping matrix computed by `ComputeKRMmatricesGlobal`, so that the term matches the system matrix.

## [Changed] Rate limit of the steering input of wheeled vehicles

The steering mechanisms of wheeled vehicles (`ChPitmanArm`, `ChPitmanArmShafts`, `ChRackPinion` and `ChRotaryArm`, and the vehicle models and JSON templates built on them) now limit the rate of change of the steering input they apply. The applied input follows the driver steering input, but it changes by at most 10 per second (from center to full steering in 0.1 s), several times faster than human or robot steering, so a step of the driver input becomes a ramp. Before, a step of the driver input moved the steering motor, a position-level constraint, by a finite angle within one step: the Newton iterations of the HHT and Newmark integrators then diverged (an HMMWV at 9 m/s, with a step of the steering input from 0 to 0.4, reached NaN within 5 steps), and every integrator gave the steering linkage an impulse. Results change only where the driver input changes faster than the limit, for example at a step of the input, or at the start of a simulation with a nonzero steering input, since the applied input starts at zero, the input of the assembled mechanism. Use `ChSteering::SetMaxInputRate()` to change the limit; with an infinite rate, the mechanism applies the driver input as is. Vehicle checkpoints save the applied input, so that a restart continues a ramp in progress.

## [Fixed] Torque converter at the speed ratio 1

`ChShaftsTorqueConverter` transmits no torque without slip: within 0.02 of the speed ratio 1, its torque is now scaled down linearly to zero, whatever the capacity factor curve gives there. Before, the torque changed sign with a jump at the speed ratio 1, where the power flow reverses, unless the capacity factor was infinite there. The capacity factor curves of the Chrono::Vehicle models are all finite at the speed ratio 1 (the HMMWV curve gives 35), so the HHT, Newmark and implicit Euler integrators failed to converge whenever a converter ran at the speed ratio 1, for example when its output turned freely or when the throttle was released, and the linearized Euler integrators made its torque alternate between its two values. A converter now needs a slightly larger slip to transmit a small torque near the speed ratio 1: the HMMWV cruising at the speed ratio 0.98 is 0.2% slower.

## [Fixed] Brake type of the M113 and Marder models

The M113 and Marder models now create the brakes of the type set with `SetBrakeType()`. Until now, the M113 track assemblies always created simple brakes (`M113_BrakeSimple`), and the Marder track assemblies always created brakes on shafts (`Marder_BrakeShafts`). The default brake type of the M113 remains `BrakeType::SIMPLE`. The default of the Marder is now `BrakeType::SHAFTS`, the brakes it always had, so that a Marder without this setting behaves as before. An M113 set to `BrakeType::SHAFTS`, as in `demo_VEH_M113` and `demo_VEH_M113_Multicore`, now has brakes on shafts.

## [Fixed] ChLinkLockBrake with the HHT, Newmark, implicit Euler and trapezoidal integrators

`ChLinkLockBrake`, the brake between two bodies used by the simple brakes of Chrono::Vehicle (`ChBrakeSimple`, `ChTrackBrakeSimple`), now decides the direction of its torque at the start of each step, against the relative velocity at that time, and keeps it for the whole step. Before, the brake took the direction from the relative velocity at every update of the state, so the integrators that iterate within a step (`HHT`, `NEWMARK`, `EULER_IMPLICIT` and `TRAPEZOIDAL`) saw its torque change direction between Newton iterations whenever the relative velocity was near zero, and the iterations of such steps reached their limit without converging. In Chrono::Vehicle, this happened whenever a simple brake stopped a wheel or a sprocket, for example when the BDS driveline of the M113 steers by braking one sprocket: in 2 s of a path-following run, up to 246 steps reached the iteration limit with HHT, and none do now. With the linearized Euler integrators (`EULER_IMPLICIT_LINEARIZED`, `EULER_IMPLICIT_PROJECTED`), which take the forces at the start of the step, the results do not change, except at a relative velocity of exactly zero: the brake now applies no torque there, where it applied its full torque along the positive direction of its axis.

The brake does not stick: near rest, its torque changes direction from step to step, and the relative velocity stays within the change that the brake torque makes in one step. `ChLinkLockBrake::SetStickingCoeff()` and `GetStickingCoeff()`, which set a sticking coefficient that the brake never used, are removed. For brakes that stick, use the shaft brakes (`ChBrakeShafts`, `ChTrackBrakeShafts`), which are built on `ChShaftsClutch`.

## [Fixed] Constraints imposed at velocity level with the HHT, Newmark, implicit Euler and trapezoidal integrators

The constraints imposed at velocity level only, which hold a relation between speeds but let the angles drift, now load the residual of that relation, so that the integrators that iterate on increments of the state (`HHT`, `NEWMARK`, `EULER_IMPLICIT`, `TRAPEZOIDAL` and `TRAPEZOIDAL_LINEARIZED`) satisfy it at the end of each step. These constraints are `ChShaftsGearbox`, `ChShaftsGearboxAngled`, `ChShaftBodyRotation` and `ChShaftBodyTranslation` (also inside `ChLinkMotorRotationDriveline`), `ChShaftsGear` and `ChShaftsPlanetary` with `AvoidPhaseDrift(false)`, `ChShaftsMotorSpeed` with `AvoidDrift(false)`, and the speed motors between bodies, `ChLinkMotorRotationSpeed` with `AvoidAngleDrift(false)` and `ChLinkMotorLinearSpeed` with `SetAvoidPositionDrift(false)`. Before, these integrators kept any error of the constrained speeds present at the start of a step: a speed set between steps, a change of transmission ratio, or the error left by a step whose Newton iterations did not converge. A shaft-based transmission on a driveline without shafts, which sets the speed of the transmission driveshaft before each step, passed almost no torque, and a speed motor without drift avoidance ignored its speed function. The linearized Euler integrators (`EULER_IMPLICIT_LINEARIZED`, `EULER_IMPLICIT_PROJECTED`), which solve for the new velocities, already imposed these relations, and their results do not change.

A constraint imposed at velocity level only, with the speed relation `Cq v + b(t) = 0`, adds `c_vel` times its residual `Cq v + b` in `IntLoadConstraint_C`, and `c_vel` times the term `b` in `IntLoadConstraint_Ct`. The linearized Euler integrators, the projection of the explicit integrators, the velocity level of the assembly analysis and the bias of its acceleration level take the term `b` from `LoadConstraint_Ct` (with `c_vel = 1`), and leave the residual out (`c_vel = 0` in `LoadConstraint_C`). Accordingly, `ChLinkField` and `ChLinkFieldField` on first-order fields now load the negated offset as this term, instead of the derivative of the offset, so that their constraints also hold with the linearized Euler integrators and in the assembly analysis. With the constraints as penalties of the explicit integrators (`ChTimestepperExplicit::SetConstraintsAsPenaltyON`), the constraints listed above now act as dampers with the penalty coefficient, as the first-order field constraints already did.

## [Changed] Contact restitution of the M113 and Marder models

The contact materials of the M113 and Marder models, in the C++ classes and in the JSON files (`M113`, `M113_RS` and `Marder` data folders), now have a coefficient of restitution of 0.1 instead of 0.75: track shoes, sprockets, road wheels, idler wheels and support rollers. This is the value used by the other contact materials of the Chrono::Vehicle models. A contact takes the smaller restitution of its two materials, so the materials of the vehicle now set the restitution of the track contacts on any terrain.

With SMC contact, a restitution of 0.75 left the track contacts with little damping (a damping ratio of about 0.08 with the Hertz model). Since the SMC contact forces are evaluated at the start of each step, this kept HHT from running the M113 with steps larger than about 2e-4: at 2.5e-4 the vehicle barely moved, and at 5e-4 the simulation failed. HHT now runs the M113 at 5e-4. The results of these models change with every integrator, since the track contacts dissipate more energy. With SMC contact, the more damped contacts also need smaller steps with the implicit Euler integrators: in a straight-line acceleration test of the M113, the mean speed with a step of 5e-4 is about 10% higher than with steps of 2.5e-4 or less, while HHT at 5e-4 agrees with the smaller steps.

## [Fixed] Driveshaft speed of the simple vehicle drivelines

The simple drivelines of Chrono::Vehicle (`ChSimpleDriveline`, `ChSimpleDrivelineXWD` and `ChSimpleTrackDriveline`) now report to the transmission the driveshaft speed that matches the torques they apply: positive when the vehicle moves forward under a positive torque, as with the shaft-based drivelines, and, for `ChSimpleDriveline`, the axle speed divided by the conical gear ratio. Before, the reported speed had the opposite sign, and `ChSimpleDriveline` multiplied the axle speed by the conical gear ratio instead of dividing it: with the ratio 0.25 of the HMMWV, Polaris, MAN 5t, FMTV, mrole and generic models, the reported speed was 1/16 of the actual one.

Results change for vehicles with these drivelines:
- With the map-based and CVT transmissions, which use the magnitude of the speed, the engine of a vehicle with `ChSimpleDriveline` now runs at its actual speed, 16 times faster than before, and the transmission shifts up. For example, the Polaris of the CRM terrain demos reaches fourth gear in 6 s at half throttle, with its engine between 1700 and 2350 rpm; before, it stayed in first gear with its engine below 500 rpm.
- With the shaft-based transmissions, the torque converter turbine now turns forward with the vehicle. Before, it was driven backward and the converter stayed at stall: an HMMWV with the simple driveline reached 27 m/s in 4 s at half throttle (now 9.5 m/s). This includes the default configuration of the M113 model.
- With `ChSimpleDrivelineXWD` and `ChSimpleTrackDriveline`, only the sign changes, which the map-based and CVT transmissions ignore.

A driveshaft torque within the zero band of `ChSimpleDriveline` (20 N·m by default, `SetZeroTorqueBand()`) is now applied to the wheels as zero. Before, it left the previous axle torques and driveshaft speed in place, so that a vehicle braked to a stop could keep the last drive torque on its wheels.

## [Fixed] Shaft-based transmissions with the HHT, Newmark and implicit Euler integrators

A shaft-based transmission (`ChAutomaticTransmissionShafts`, `ChManualTransmissionShafts`) now drives a shaft-based driveline (`ChShaftsDriveline2WD`, `ChShaftsDriveline4WD`, `ChShaftsDriveline6WD`, `ChShaftsDriveline8WD`, `ChTrackDrivelineBDS`) through a constraint: `ChVehicle::InitializePowertrain` connects the transmission driveshaft to the driveline driveshaft with a 1:1 `ChShaftsGear`. Before, the two exchanged torque and speed at each step: the transmission set the speed of its driveshaft to the driveline speed, and passed the reaction of its gearbox on that shaft to the driveline. Only the linearized Euler integrator turned the speed mismatch into a reaction torque. HHT, Newmark and the implicit Euler integrator (`EULER_IMPLICIT`) iterate from the state with the overwritten speed, so the driveline received only the torque that accelerated the transmission driveshaft: with HHT, an HMMWV with the shaft-based engine and automatic transmission reached 0.1 m/s after 1 s at half throttle, and Newton stopped converging once the unloaded torque converter reached its coupling point.

Results change slightly with the linearized Euler integrator: the speed exchange acted as a viscous coupling (with a coefficient equal to the inertia of the transmission driveshaft divided by the step size), while the shafts are now rigidly connected. The HMMWV above reaches 9.206 m/s after 4 s at half throttle, against 9.160 m/s before (9.205 m/s with HHT).

New functions:
- `ChDriveline::GetDriveshaft()` returns the shaft that receives the transmission torque (null for a driveline without shafts).
- `ChTransmission::ConnectDriveshaft()` connects the transmission to that shaft; it returns false for a transmission without shafts.
- `ChPowertrainAssembly::IsConnectedToDriveline()` reports the connection, and `ChPowertrainAssembly::Initialize()` takes the driveline shaft as an optional argument.
- `ChVehicle::GetDrivelineShaft()` returns the driveline shaft of a vehicle, for `InitializePowertrain`.

Other combinations (map-based transmissions, simple drivelines) still exchange torque and speed at each step, and a shaft-based transmission with a simple driveline still works only with the linearized Euler integrator.

## [Fixed] Clutches, brakes and freewheels with linear solvers

`ChShaftsClutch`, the clutch or brake between two shafts, and `ChShaftsFreewheel` now work with the linear solvers: the direct solvers (SparseLU, SparseQR, Pardiso MKL and MUMPS) and the Krylov solvers (MINRES, GMRES and BiCGSTAB). Until now, only the VI solvers (PSOR, APGD, BB, ADMM and the other `ChSolverVI` solvers) bounded their torque. A linear solver ignored the torque limits and locked the two shafts, even when the clutch was released (modulation 0) or the freewheel should have run free. In Chrono::Vehicle, this locked the wheels on shaft brakes (`ChBrakeShafts`, `ChTrackBrakeShafts`) and, through their lock clutches, the differentials of shaft drivelines: an HMMWV with these subsystems did not move with Pardiso MKL, and SparseLU failed on its singular system matrix.

With a linear solver, the clutch is now either stuck or slipping for a whole step, as decided at the start of the step. A stuck clutch holds the relative rotation of its shafts. A slipping clutch applies its limit torque against the slip and keeps its constraint row, which then has no effect, so that the number of constraints and the sparsity pattern of the system matrix do not change. The clutch starts slipping when its reaction exceeded the same limit in the last two steps, and sticks again when the slip stopped or reversed, unless the torque needed to hold the shafts, estimated from the relative acceleration of the shafts in the last step and from their inertias, exceeds a limit. A weak brake thus keeps slipping when other loads, rather than its own torque, reverse the slip of its shaft, which happens to the sprocket brakes of the M113 while its BDS driveline steers by braking. `ChShaftsClutch::IsSlipping()` returns the state, which checkpoints save. The VI solvers handle the clutch as before.

A freewheel is likewise engaged or free for a whole step. An engaged freewheel holds the relative rotation of its shafts: at the last tooth passed in ratcheting mode, and where it engaged in jamming mode. It engages when the backlash closes within the step (in jamming mode, when shaft 1 stops turning in its free direction), and it is released when its reaction pulled in the last two steps. `ChShaftsFreewheel::IsEngaged()` returns the state.

With a direct solver, stuck clutches and engaged freewheels are slightly compliant, relative to the inertias of their shafts, so that couplings that over-constrain their shafts can still be solved: a locked differential with both brakes of its axle, or a freewheel and a clutch that hold the same shaft while a motor drives the other one. With HHT, the shaft speeds oscillate for some tens of steps after a coupling sticks or engages, strongly so at a ratchet tooth or when an imposed motion acts through the coupling; the implicit Euler integrators show no such oscillation.

The freewheel also changed with every solver:
- Its ratchet starts from the relative rotation of the shafts when the simulation starts (before, from zero, so that shafts that started behind the tooth at zero snapped forward to it), and the Newton iterations of HHT no longer move it.
- `Initialize()` keeps a free direction (`SetFreeBackward()`) and a phase set before it, and a copied or deserialized freewheel keeps its one-sided bounds (it had the two-sided default bounds -1 and 1).
- `GetConstraintViolation()` returns the rotation past the last tooth passed (it always returned zero).
- A system with a freewheel can be saved in a checkpoint (before, saving failed).

## [Added] Sparse matrices in PyChrono

`pychrono.core` now wraps `ChSparseMatrix`. Functions with sparse matrix arguments, such as `ChSystem.GetMassMatrix`, `GetStiffnessMatrix`, `GetDampingMatrix`, and `GetConstraintJacobianMatrix`, were wrapped before but could not be used, since Python could neither create nor read their matrices; they now work.

- `SetFromTriplets(rows, cols, values)` replaces the entries with those given as triplets (lists, tuples, or NumPy arrays; duplicate entries are summed), and `GetTriplets()` returns the stored entries in row-major order.
- `GetItem` and `SetElement`, or indexing (`M[i, j]`), read and set single entries; `GetRows`, `GetColumns`, and `GetNumNonZeros` give the size.
- `to_scipy()` and `ChSparseMatrix.from_scipy()` convert to and from SciPy sparse matrices. SciPy is needed only for these two.

## [Changed] Versions and labels of the PyChrono conda packages

The version of a PyChrono conda package on [anaconda.org](https://anaconda.org/projectchrono/pychrono/files) now tells which code it was built from:
- Packages built from the development code (label `main`) have the upcoming Chrono version followed by `.dev` and the number of commits in the history of their commit, e.g. `11.0.0.dev20346`, and their build string ends with the commit hash, e.g. `py312h98ab86c_gabd95a69b4`. Before, these packages had the version of the last release and a build number that did not identify the commit.
- Packages built from a release (label `release`) have the release version, e.g. `10.0.0`.
- Packages built from a pre-release have a new label, `prerelease`, and the pre-release tag without its dash and dot as version (conda does not allow `-` in a version), e.g. `11.0.0beta2` for `11.0.0-beta.2`.

`conda install projectchrono::pychrono -c conda-forge` still installs the latest development code, and `conda install projectchrono/label/release::pychrono -c conda-forge` installs the latest release. The [PyChrono installation instructions](https://api.projectchrono.org/pychrono_installation.html) show how to install a specific version.

## [Added] Python and C# wrappers for Chrono::Multicore

PyChrono has a new module, `pychrono.multicore`, built when both Chrono::Multicore and the Python module are enabled. It wraps the Chrono::Multicore systems (`ChSystemMulticoreNSC` and `ChSystemMulticoreSMC`), their settings (the `collision` and `solver` groups returned by `GetSettings()`), the solver type and mode enums, and the multicore math types `real3` and `vec3`, which these settings and `GetBodyContactForce` use. Bodies, links and visualization systems come from `pychrono.core` and the visualization modules, as with any other Chrono system. The module also wraps the containers of 3-DOF particles (`ChParticleContainer` and `ChFluidContainer`, added with `ChSystemMulticoreNSC::Add3DOFContainer`) and, when Chrono::VSG is enabled, the Chrono::VSG plugin for Multicore systems (`ChMulticoreVisualizationVSG`), with its force network and its granular bodies drawn as GPU instances. For this plugin, `pychrono.vsg3d` now wraps the shape source and the body color and visibility callbacks of `ChInstancedShapesVSG`, which can be implemented in Python, and the rendering mode of `ChForceNetworkVSG`. The demos in `src/demos/python/multicore` (`demo_MCORE_ballsNSC.py`, `demo_MCORE_mixerSMC.py`, `demo_MCORE_particlesNSC.py` and `demo_MCORE_force_network.py`) show how to set up and run such systems.

The PyChrono conda packages for Windows and Linux include `pychrono.multicore`. The macOS package does not, as Chrono::Multicore needs Thrust and OpenMP, which that build lacks.

The C# wrappers wrap the same classes in a new library, `Chrono_csharp_multicore`, built when both Chrono::Multicore and the C# module are enabled. The C# demo `demo_CS_MCORE_ballsNSC` shows their use.

The Chrono multicore collision system (`ChCollisionSystemMulticore`), which is part of the core module when Chrono is built with Thrust, is now also wrapped in PyChrono and in the C# wrappers. A system that uses `ChCollisionSystem::Type::MULTICORE` can therefore set the broadphase grid, the narrowphase algorithm, the collision envelope and the active bounding box from Python or C#.

## [Fixed] Lifetime of Python callbacks in PyChrono

A Python object derived from a Chrono class and passed to Chrono to be stored, such as a motor function created inline (`motor.SetAngleFunction(MyFunction())`), was garbage-collected once the script dropped its last reference, and the next call from Chrono crashed the program. Chrono now keeps such an object alive for as long as it holds it and releases it afterwards, so a script no longer needs to keep its own reference.

This covers functions (`ChFunction`, `ChFunctionPosition`, `ChFunctionRotation`), spring force and torque functors (`ChLinkTSDA::ForceFunctor`, `ChLinkRSDA::TorqueFunctor`), custom loads and loaders, contact, collision and collision system callbacks, static analysis callbacks, `ChRandomShapeCreator::AddBodyCallback`, `SCMTerrain::SoilParametersCallback`, and the YAML parser load and motor controllers. Callbacks registered through a raw pointer (`ChRobotActuation::RegisterPhaseChangeCallback`, `ChProximityContainer::RegisterAddProximityCallback`) and Python implementations of the `ChLoadable` interfaces still need a Python reference.

A callback that keeps a reference to something that owns it (its system, its link, a vehicle) now forms a reference cycle through C++ that Python cannot free, so the callback and the system stay in memory until the program ends. Hold the system through `weakref.proxy`, or call `ChSystem::Clear()` once it is no longer needed. The PyChrono reference manual (section "Python classes derived from Chrono classes") gives an example.

## [Changed] Refactoring of Chrono::Modal

Chrono::Modal was split along the line between modal analysis and modal reduction. The eigenvalue solvers and the modal analysis classes, which do not depend on any reduction, moved to the core module (namespace `chrono`), and the modal analysis classes were renamed. Chrono::Modal keeps the modal reduction by component mode synthesis (CMS), whose classes now carry a `Cms` prefix, so that "modal" names only classes that compute or show modes. The mode-shape viewers moved next to their visualization systems: a new VSG plugin in Chrono::VSG, and the Irrlicht viewer in Chrono::Irrlicht. Spectra, which the eigenvalue solvers use, is now bundled with Chrono.

The tables below translate the old names to the new ones. There are no aliases or forwarding headers for the old names.

**Header files**

| File                                         | Action                                                  |
| :------------------------------------------- | :------------------------------------------------------ |
| chrono_modal/ChGeneralizedEigenvalueSolver.h | rename: chrono/solver/ChGeneralizedEigenSolverBase.h    |
| chrono_modal/ChKrylovSchurEig.h              | rename: chrono/solver/ChKrylovSchurEig.h                |
| chrono_modal/ChModalAssembly.h               | rename: chrono_modal/ChCmsAssembly.h                    |
| chrono_modal/ChModalDamping.h                | rename: chrono_modal/ChCmsDamping.h                     |
| chrono_modal/ChModalSolver.h                 | rename: chrono/physics/ChModalAnalysis.h                |
| chrono_modal/ChModalSolverDamped.h           | rename: chrono/physics/ChModalAnalysisDamped.h          |
| chrono_modal/ChModalSolverUndamped.h         | rename: chrono/physics/ChModalAnalysisUndamped.h        |
| chrono_modal/ChModalVisualSystemIrrlicht.h   | rename: chrono_irrlicht/ChModalVisualSystemIrrlicht.h   |
| chrono_modal/ChSymGenEigenvalueSolver.h      | rename: chrono/solver/ChGeneralizedEigenSolverSym.h     |
| chrono_modal/ChUnsymGenEigenvalueSolver.h    | rename: chrono/solver/ChGeneralizedEigenSolver.h        |
| chrono_vsg/utils/ChForceNetworkVSG.h         | rename: chrono_vsg/plugins/ChForceNetworkVSG.h          |

**Classes and functions**

The table is sorted by old class name, then by old function name. All eigenvalue solver and modal analysis classes and functions moved from namespace `chrono::modal` to `chrono`, including those whose names did not change.

| Class                               | Function                          | Action                                                                                  |
| :---------------------------------- | :-------------------------------- | :-------------------------------------------------------------------------------------- |
| -                                   | BuildUndampedEigenProblemMatrices | remove                                                                                  |
| -                                   | CountNonZerosForEachRow           | remove (protected member of ChGeneralizedEigenSolverBase)                               |
| -                                   | CountNonZerosForEachRowTransposed | remove (protected member of ChGeneralizedEigenSolverBase)                               |
| -                                   | getColMajorSparseMatrix           | remove                                                                                  |
| -                                   | PlaceMatrix                       | remove (protected member of ChGeneralizedEigenSolverBase)                               |
| -                                   | Solve                             | rename: SolveEigenProblem                                                               |
| callback_Ax                         |                                   | rename: ChKrylovSchurEig::Operator                                                      |
|                                     | compute                           | rename: Apply (input x first, output y second)                                          |
| callback_Ax_sparse_complexshiftinvert |                                 | rename: ChKrylovSchurEig::ShiftInvertOperator                                           |
|                                     | compute                           | rename: Apply                                                                           |
| callback_Ax_sparse_shiftinvert      |                                   | remove                                                                                  |
| ChGeneralizedEigenvalueSolver       |                                   | rename: ChGeneralizedEigenSolverBase                                                    |
|                                     | InsertUniqueRitzPairs             | remove (see Notes)                                                                      |
|                                     | max_iterations                    | replace with: SetMaxIterations, GetMaxIterations                                        |
|                                     | sort_ritz_pairs                   | replace with: SetSortRitzPairs                                                          |
|                                     | tolerance                         | replace with: SetTolerance, GetTolerance                                                |
|                                     | verbose                           | replace with: SetVerbose                                                                |
| ChKrylovSchurEig                    | ChKrylovSchurEig                  | replace with: Solve (see Notes)                                                         |
| ChModalAssembly                     |                                   | rename: ChCmsAssembly                                                                   |
|                                     | operator=                         | remove (copy assignment is not supported)                                               |
| ChModalDamping                      |                                   | rename: ChCmsDamping                                                                    |
| ChModalDampingCustom                |                                   | rename: ChCmsDampingCustom                                                              |
|                                     | reduced_R                         | make protected (set by the constructor)                                                 |
| ChModalDampingFactorAssembly        |                                   | remove (see Notes)                                                                      |
| ChModalDampingFactorRayleigh        |                                   | rename: ChCmsDampingFactorRayleigh                                                      |
|                                     | alpha, beta                       | make protected (set by the constructor)                                                 |
| ChModalDampingFactorRmm             |                                   | rename: ChCmsDampingFactorRmm                                                           |
|                                     | damping_factors                   | make protected (set by the constructor)                                                 |
| ChModalDampingNone                  |                                   | rename: ChCmsDampingNone                                                                |
| ChModalDampingRayleigh              |                                   | rename: ChCmsDampingRayleigh                                                            |
|                                     | alpha, beta                       | make protected (set by the constructor)                                                 |
| ChModalDampingReductionR            |                                   | rename: ChCmsDampingReductionR                                                          |
|                                     | full_R                            | make protected (set by the constructor)                                                 |
| ChModalSolver                       |                                   | rename: ChModalAnalysis                                                                 |
|                                     | ChFreqSpan::nmodes                | rename: ChFreqSpan::num_modes                                                           |
| ChModalSolverDamped                 |                                   | rename: ChModalAnalysisDamped                                                           |
| ChModalSolverUndamped               |                                   | rename: ChModalAnalysisUndamped                                                         |
| ChModalVisualSystemIrrlicht         |                                   | move to namespace chrono::irrlicht                                                      |
| ChSymGenEigenvalueSolver            |                                   | rename: ChGeneralizedEigenSolverSym                                                     |
|                                     | GetOptimalShift                   | remove (the modal analysis classes compute the shift)                                   |
| ChSymGenEigenvalueSolverKrylovSchur |                                   | remove; use ChGeneralizedEigenSolverLanczos or ChGeneralizedEigenSolverKrylovSchur      |
| ChSymGenEigenvalueSolverLanczos     |                                   | rename: ChGeneralizedEigenSolverLanczos                                                 |
| ChUnsymGenEigenvalueSolver          |                                   | rename: ChGeneralizedEigenSolver                                                        |
|                                     | GetOptimalShift                   | remove (the modal analysis classes compute the shift)                                   |
| ChUnsymGenEigenvalueSolverKrylovSchur |                                 | rename: ChGeneralizedEigenSolverKrylovSchur                                             |

**Demos, tests and data**

| Old                                          | New                                          |
| :------------------------------------------- | :------------------------------------------- |
| demos/modal/demo_MOD_analysis                | demos/fea/demo_FEA_modal_analysis            |
| tests/unit_tests/modal/utest_MOD_eigensolver | tests/unit_tests/core/utest_CH_eigensolver   |
| data/testing/modal                           | data/testing/eigensolver                     |

**Notes**

+ Spectra 1.2.0 is bundled in `src/chrono_thirdparty/spectra` and used privately by the core module. The `spectra_INCLUDE_DIR` CMake variable, `FindSpectra.cmake` and the Spectra build scripts were removed, and `find_package(Chrono COMPONENTS Modal)` no longer looks for Spectra. Chrono::Modal has no dependencies beyond the core module.

+ Mode shapes are displayed by the new VSG plugin `ChModalVisualizationVSG` (`chrono_vsg/plugins/ChModalVisualizationVSG.h`, in the Chrono_vsg library) or by the header-only `ChModalVisualSystemIrrlicht` (now in Chrono::Irrlicht). Neither needs Chrono::Modal, and neither does `demo_FEA_modal_analysis`, which shows the modes of five assemblies side by side.

+ The constructor of `ChKrylovSchurEig` no longer runs the computation. Construct the solver, set the iteration limit and tolerance with `SetMaxIterations()` and `SetTolerance()`, and call `Solve(op, v0, num_eigs, subspace_size, eigvects, eigvals)`, which returns true if all requested eigenvalues converged; `GetNumConverged()` and `GetNumIterations()` give the rest. The operator is a `ChKrylovSchurEig::Operator`, such as a `ChKrylovSchurEig::ShiftInvertOperator`.

+ The modal analysis returns each mode once. It used to keep an eigenvalue only if its frequency differed by at least 1e-4 from those already kept, which merged distinct modes: all rigid-body modes of a free structure into one, and the modes of a repeated frequency (e.g., the two bending modes of a beam with a square section) into one. A mode is now dropped only if it is the same mode as one already kept, such as a mode found again by an overlapping frequency span, or, in the damped analysis, the conjugate of one. The damped analysis now returns the requested number of modes (it counted eigenvalues, so an oscillating mode, a conjugate pair, took two), represents each oscillating mode by its eigenvalue with positive imaginary part, and searches around `i 2 pi f`, so that a frequency span targets its frequency. With `ChGeneralizedEigenSolverKrylovSchur`, `ChModalAnalysisUndamped` now searches around `-(2 pi f)^2` and returns natural frequencies (it returned the magnitude of the eigenvalue over 2 pi, that is `omega^2 / (2 pi)`).

+ The undamped modal analysis (`ChModalAnalysisUndamped`) finds all modes closest to the base frequency, which may have any value, including zero for a free structure and the natural frequencies. It could miss modes without any error and return the next higher ones or spurious ones in their place, or fail. This was likely for free structures, especially at a base frequency close to zero such as the default one, for structures with repeated frequencies, such as those with identical parts or with square or round sections, and for small models with many constraints. It now finds the rigid-body modes first, with the new class `ChRigidBodyModes`, and leaves them out of the iteration for the other modes. The new function `SolveUndamped()` of the eigenvalue solvers does this. The eigenvalues of the rigid-body modes are exactly zero. With `ChGeneralizedEigenSolverKrylovSchur` and symmetric matrices, the mode shapes are now real and orthogonal in the mass matrix, as they are with `ChGeneralizedEigenSolverLanczos`, and the position part of each eigenvector has unit norm. If a model has fewer modes than requested, the analysis returns those it has. A user-defined eigenvalue solver that implements only `Solve()` can still be used for the undamped analysis, but the base frequency of a free structure must then be at least about a hundredth of its first elastic frequency.

+ The function `Solve()` of the eigenvalue solvers, for generalized eigenvalue problems, finds all copies of a repeated eigenvalue. It could miss some of them without any error and return the next higher eigenvalues in their place, which also affected the fixed-interface modes of `ChFfrfReduction`. It now looks for missing ones after its iteration, which adds about 10 to 70% to its time. It also no longer fails for small problems with many constraints, and the Lanczos solver no longer fails for very high frequencies.

+ The damped modal analysis (`ChModalAnalysisDamped`) finds all modes of free structures, mechanisms, structures with repeated frequencies, and small models with constraints, whatever the unit of time. It could miss some of them or return others twice without any error, or fail. Like the undamped analysis, it now finds the rigid-body modes first, and then solves the quadratic eigenvalue problem of the damped system with the new function `ChGeneralizedEigenSolver::SolveQuadratic()`, which factors a matrix of half the size: large models take a fraction of the time. The base frequency may have any value, including zero for a free structure. The eigenvalues of the rigid-body modes are exactly zero, and the position part of each eigenvector has unit norm. If the damping resists a rigid-body motion, as with damping proportional to the mass, its decay rate is returned as a further mode. With damping proportional to the stiffness, a request that reaches the overdamped modes of high frequency returns fewer modes than requested. A user-defined eigenvalue solver derived from `ChGeneralizedEigenSolver` must implement `SolveQuadratic()` for the damped analysis.

+ `ChCmsAssembly::DoModalReduction()` also accepts an undamped modal analysis with `ChGeneralizedEigenSolverLanczos`, which did not compile. This solver is now recommended for the reduction of an undeformed assembly, whose matrices are symmetric (except with curved IGA beams): it leads to better conditioned reduced matrices, and is faster than `ChGeneralizedEigenSolverKrylovSchur` when many modes are kept. The Chrono::Modal demos use it.

+ The modal analysis throws `std::runtime_error` if the eigenvalue solver returns an inaccurate mode, one that does not satisfy the equations of the system, projected on the mode, to 100 times the solver tolerance (on the scale of the eigenvalues). This can happen if the Lanczos solver is used for unsymmetric matrices. Such modes used to be returned without any error.

+ A modal analysis right after the setup of the system is now correct also with the shells `ChElementShellReissner4` and `ChElementShellANCF_3423` and with the bricks `ChElementHexaANCF_3813` and `ChElementHexaANCF_3813_9`; the same holds for the modal reduction of Reissner shells and for `ChSystem::GetStiffnessMatrix()`. The stiffness matrices of these elements were zero or undefined until their internal forces had been calculated once, so the analysis failed or returned wrong frequencies without any error.

+ The modal analysis classes no longer call `Setup()` on the analyzed assembly. The variable and constraint offsets that the analysis changes are recomputed by the system at its next solve.

+ `ChModalDampingFactorAssembly` was removed. It was never validated, and it could not work as written: it combined eigenvectors of the damped state-space problem with the reduced mass matrix, whose dimensions differ.

+ The quadratic velocity terms of the inertial forces of a reduced `ChCmsAssembly` are now the projection of those of the full model: the Coriolis and centripetal accelerations of all items (internal ones included) due to the rotation of the floating frame, and the gyroscopic torques of their rotational inertia. They are computed from inertia invariants precomputed after the reduction, so their cost does not depend on the size of the full model. A free reduced assembly in rigid motion now moves as the full model does. The previous terms, built from the reduced mass matrix alone, applied spurious forces of the order of m omega v to a body rotating at the rate omega and translating at the speed v: they made it drift sideways and bend (most in its soft bending plane), doubled its centrifugal stretch, and caused the excess strain of the internal nodes rebuilt by `UpdateInternalState()`. `ChCmsAssembly::SetUseLinearInertialTerm()` was removed, and `SaveReducedModel()` no longer writes its flag (a reduced model saved in a binary archive must be saved again).

+ The section forces and torques of the Euler and tapered Timoshenko beams inside a reduced `ChCmsAssembly` (from `EvaluateSectionForceTorque()`, which the FEA visualization also uses) are now those of the reduced model. These elements used to measure the deformation along axes computed from the recovered nodes, which turn with the bending beam, and therefore reported a large spurious axial force and an inaccurate shear force. The assembly now imposes the rotation of its floating frame on their axes, with the new function `ChElementBeam::SetImposedRotation()`.

+ The verbose mode of `ChCmsAssembly::DoModalReduction()` no longer writes debug files of the reduced matrices into the working directory. The matrices are available through the getters of `ChCmsAssembly` and through `GetSubassemblyMatrices()` and `WriteSubassemblyMatrices()`.

+ Archives written with `ChArchiveOut` that contain a `ChModalAssembly` no longer load, since they record the class name. Files written by `ChCmsAssembly::SaveReducedModel()` are not affected.

+ The modal analysis is documented in the core manual; the Chrono::Modal manual covers the modal reduction.

## [Changed] Assembly analysis

At the velocity level (alone or as part of `FULL`), `ChSystem::DoAssembly()` now projects the velocities onto the velocity-level constraints, with the mass matrix as metric, instead of taking a dynamics step of size 1e-6. A consistent velocity is therefore kept, where the step changed it by about 1e-6 times the acceleration. A constraint violation left by the position level no longer becomes a velocity, where the step turned it into 1e6 times the violation (for a violated unilateral constraint, a push-out velocity; such a constraint now only stops the approach). The states that items keep at velocity level without any constraint on them are no longer advanced: the integrated angle or displacement of `ChLinkMotorRotationSpeed`, `ChLinkMotorLinearSpeed` and `ChShaftsMotorSpeed`, for which `FULL` reported an acceleration of about 1e6 times the commanded speed, and the matching motor torque, when the drift avoidance was on (the default), and the states of ODE items (`ChExternalDynamicsODE`, such as the hydraulic actuators, and the ODE states of `ChLinkTSDA`).

`ChSystem::DoAssembly()` with the acceleration level but without the velocity level (`AssemblyAnalysis::Level::ACCELERATION`, alone or with `POSITION`) now keeps the velocities. The accelerations and reaction forces are computed at the current state directly from the acceleration-level equations, so the residual of an iterative solver is not amplified by the tiny internal step. Previously, this level also performed the velocity-level step, which changed the velocities. An open unilateral constraint would act as closed at acceleration level, so this analysis is not performed on a system with unilateral constraints: `DoAssembly()` then leaves the system state unchanged and returns the new flag `AssemblyAnalysis::ExitFlag::UNSUPPORTED_UNILATERAL`.

On a system without unilateral constraints, `ChSystem::DoAssembly()` with both the velocity and the acceleration levels (as in `FULL`, also through `DoStepKinematics()` and `DoFrameKinematics()`) now also computes the accelerations and reaction forces directly from the acceleration-level equations, after the velocity level. They used to come from a velocity increment over the tiny internal step, which amplified the velocity residual of an iterative solver: for a body that starts at rest under an angle motor, the default PSOR solver gave an acceleration error of 1.6e4, now 0.2. With unilateral constraints, the velocity increment is kept, since it decides at velocity level whether each unilateral constraint acts.

`ChSystem::DoAssembly()` checks the accuracy of its acceleration-level solve and returns the new flag `AssemblyAnalysis::ExitFlag::ACCELERATION_INACCURATE` if it is not accurate enough (the positions and velocities are still assembled). For each acceleration-level constraint equation, the check divides the residual left by the solver by the sum of the magnitudes of the terms of that equation, including a bound on the accelerations along the constraint that the forces on the connected bodies or nodes can produce, so its tolerance is dimensionless and does not depend on the units of the model. Set it with `ChSystem::SetAssemblyAccelerationTolerance()` (default 1e-4); `ChSystem::GetAssemblyAccelerationError()` returns the estimate of the last assembly. Direct solvers and MINRES leave estimates of about 1e-8 or less, while the default PSOR solver exceeds the default tolerance near singular configurations. The flag is also returned if any acceleration or reaction is not finite. In 11.0.0-beta.1 and 11.0.0-beta.2, the check compared the absolute residual with a default tolerance of 1e-2, so a tolerance set for those versions must be revised.

`ChSystem::DoAssembly()` also records the relative residuals of the position- and velocity-level constraints at the state it leaves, without changing it; the new functions `ChSystem::GetAssemblyPositionResidual()` and `ChSystem::GetAssemblyVelocityResidual()` return them. Each position-level violation is compared with the change of its constraint under a displacement of the model by its own size, and each velocity-level residual with the terms of its equation, so both are dimensionless. They can check, for instance, that a state kept by `DoAssembly(AssemblyAnalysis::Level::ACCELERATION)` satisfies the constraints, whatever the units of the model.

`ChSystem::ComputeCollisions()` now initializes the system first, as the analysis functions do, so that it also finds the contacts before the first dynamics step: the collision models are bound to the collision system at the first initialization, so it previously found none until then. To take the contacts of the current state into account in `DoAssembly()`, at any level and also at startup, call `ComputeCollisions()` first: SMC contact forces then enter the analysis, and an NSC system with contacts returns `AssemblyAnalysis::ExitFlag::UNSUPPORTED_CONTACTS` with its state unchanged. Without a collision system, `ComputeCollisions()` now returns 0 instead of crashing.

The quadratic-velocity term of the acceleration-level constraint equations is now obtained from finite differences of the velocity residual (Cq v + Ct), in the mode above, in `DoAssembly()` with the velocity level (as in `FULL`), and in `ChIntegrableIIorder::StateSolveA()`, which the explicit integrators use. This removes the error floor of the previous second differences (documented as about 1e-4 times a characteristic length of the model), and the term now includes the rate of change of Ct, which the previous one missed (for example, the angular acceleration of a speed motor that ramps up). In the assembly, the differences use only states ahead of the current one: where the command of a motor starts or its acceleration jumps, the accelerations and reactions are those just after the current time (for example, for an angle motor with a `ChFunctionConstAcc` at time 0, those of its first acceleration phase). In the explicit integrators and in the kinematic analysis, the differences are over a small fraction of the time step, so that their accuracy does not depend on the time unit of the model.

Two virtual functions were added to `ChIntegrableIIorder`: `LoadConstraint_Cqv()` adds c Cq w to a vector, and `LoadConstraint_Bias()` adds the quadratic-velocity term, computed through `LoadConstraint_Cqv()`. `ChSystem` implements `LoadConstraint_Cqv()`. A custom integrable with constraints must implement it to use the acceleration-level assembly or the explicit integrators, since the default implementation throws.

## [Changed] Renamed ChForce methods

The methods of `ChForce` were renamed to say which quantity they set or return and in which frame. The getters of vector quantities now return const references.

| Old name                                     | New name                                                                              |
| :------------------------------------------- | :------------------------------------------------------------------------------------ |
| `SetAlign`, `GetAlign`                       | `SetAlignment`, `GetAlignment`                                                        |
| `SetVpoint`, `GetVpoint`                     | `SetApplicationPointAbs`, `GetApplicationPointAbs`                                    |
| `SetVrelpoint`, `GetVrelpoint`               | `SetApplicationPointRel`, `GetApplicationPointRel`                                    |
| `SetDir`, `GetDir`                           | `SetDirAbs`, `GetDirAbs`                                                              |
| `SetRelDir`, `GetRelDir`                     | `SetDirRel`, `GetDirRel`                                                              |
| `SetMforce`, `GetMforce`                     | `SetForceMagnitude`, `GetForceMagnitude`                                              |
| `SetModulation`, `GetModulation`             | `SetMagnitudeModulation`, `GetMagnitudeModulation`                                    |
| `SetF_x`, `SetF_y`, `SetF_z` (and getters)   | `SetForceModulationX`, `SetForceModulationY`, `SetForceModulationZ` (and getters)     |
| `SetMove_x`, `SetMove_y`, `SetMove_z` (and getters) | `SetApplicationPointModulationX`, `SetApplicationPointModulationY`, `SetApplicationPointModulationZ` (and getters) |
| `GetForce`, `GetRelForce`                    | `GetTotalForceAbs`, `GetTotalForceRel`                                                |
| `GetForceMod`                                | removed; use `GetTotalForceAbs().Length()`                                            |

The Python and C# wrappers use the new names.

## [Added] Floating frame of reference bodies in the FEA module

`chrono::fea::ChFfrfReduction` builds a Craig-Bampton model from an initialized, unstressed FEA mesh with displacement nodes or Euler beams. It also accepts assembled mass and stiffness matrices. `chrono::fea::ChFfrfBody` simulates the reduced component with a mean-axis floating frame and absolute-coordinate boundary nodes, which the body creates and owns, for joints, loads, and SMC contact. The reduced body uses inertia invariants computed once from the mass matrix of the FE model, so its simulation cost is independent of the source mesh size.

The classes are part of the core library when FEA is enabled. They include Nastran model import, versioned JSON component files, offline field recovery, CSV time histories, and Python bindings in `pychrono.fea`, matrix input and Nastran import included. The VSG plugin `chrono::vsg3d::ChFfrfVisualizationVSG`, also in `pychrono.vsg3d`, draws the deformed bodies at run time, with the elastic displacement, the stress of tetrahedra, or the section loads of beams in colors. A mass-independent SMC force law, `ChContactForcePhysicalSMC`, joins the core physics classes. See the floating frame of reference page of the FEA manual and the `demo_FEA_ffrf_*` examples.

## [Added] Prescribed frame acceleration for FSI and preCICE simulations

A problem in a moving container, such as a tank shaken along a horizontal axis, can now be simulated in the frame of the container. The frame is translating and non-inertial with a prescribed acceleration a(t) = f(t) d; at each step, the solvers use the effective gravity g - a(t) instead of the gravitational acceleration g.

- `ChFsiSystem::SetFrameAcceleration` sets the frame acceleration for both the fluid and the multibody systems (Chrono::FSI-SPH, which accepts gravity changes after initialization).
- `ChPreciceAdapter::SetFrameAcceleration` sets it for a preCICE participant; it is supported by the Chrono MBS and SPH participants, and all participants of a coupled simulation must use the same frame acceleration.
- In YAML, the optional `frame_acceleration` object of the `simulation` settings (MBS, FSI-SPH, and FSI simulation files) specifies the `direction` d and the `function` f(t), like any other Chrono YAML function.

## [Changed] Newton convergence test of implicit integrators

The residual part of the Newton convergence test in the HHT, Newmark, Euler implicit, and trapezoidal integrators now checks the constraint violation at the position level, against the state absolute tolerance. Previously, it compared the scaled constraint residual (`C/(beta*h^2)` for HHT and Newmark, `C/h` for Euler implicit and trapezoidal) against the multiplier absolute tolerance, so the effective limit on the constraint violation depended on the step size and became unreachable (below round-off) for small steps or for models far from the origin.

- The residual test is now `|R| < abstolS` and `|C| < abstolS`, with `R` the dynamics residual and `C` the position-level constraint violation. The HHT update test (`|Ds|_WRMS < 1` and `|Dl|_WRMS < 1`) is unchanged.
- The multiplier absolute tolerance (second argument of `SetAbsTolerances`) now applies only to the Lagrange multiplier update in HHT. The Newmark, Euler implicit, and trapezoidal integrators, which use only the residual test, no longer use it.
- The Newmark, Euler implicit, and trapezoidal integrators now count Newton solves that do not converge (`GetNumTerminated`) and honor `AcceptTerminatedStep(false)`, by throwing an exception.
- The Newmark, Euler implicit, and trapezoidal integrators no longer apply the residual test at the starting point of the Newton iteration, where the dynamics residual measures the forces of the step rather than an error: every step now takes at least one Newton correction. Before, a step whose forces gave a residual below `abstolS` (`h*|f|` for Euler implicit and trapezoidal, `|f|` for Newmark) was accepted without changing the velocities, so a light body under gravity did not move, and a body near rest kept a force imbalance of up to `abstolS/h` with Euler implicit.
- When Newton fails to converge, the exception message (or the verbose output, if the terminated step is accepted) reports the norms and tolerances at the last iteration.
- The quantities and tolerances used in the convergence tests are documented in each integrator class.

For HHT and Newmark at typical step sizes, the residual test is now less strict on the constraint violation than before (for example, with `abstolS = 1e-6` and `h = 2e-4`, it previously required a violation below about 1e-14). Simulations that relied on the residual test to keep constraint drift very small may need a smaller `abstolS`. For Euler implicit and trapezoidal, the limit on the constraint violation changes from `abstolL*h` to `abstolS`.

## [Changed] Frame convention and reference point for hydrodynamic added mass

`ChLoadHydrodynamics` now applies added mass coefficients according to an explicit frame convention and
reference point. Previously, the coefficients were applied unchanged to Chrono's velocity coordinates (the
COM velocity in absolute axes and the angular velocity in body axes), which is consistent with
coefficients from a BEM code (given in inertial axes) only while a body stays close to its reference
orientation.

- `ChLoadHydrodynamics::SetAddedMassFrame` selects the axes in which the coefficients are expressed:
  `INERTIAL` (default, the convention of BEM data) or `BODY`. The coefficients are transformed to Chrono's
  velocity coordinates using the current body orientations, so the added mass is constant in the selected
  axes.
- The coefficients refer to the velocity of the origin of the body reference frame: the COM for a `ChBody`,
  the auxiliary reference frame for a `ChBodyAuxRef`. Coefficients about another point must be shifted to
  that origin; `ChLoadHydrodynamics::ComputeShiftTransformation` and `ChLoadHydrodynamics::ShiftBlocks`
  perform this shift.
- If the origin of the body reference frame is not the COM, `ChLoadHydrodynamics` also applies the
  velocity-dependent force from the centripetal acceleration of that origin, so that the coefficients multiply
  its absolute acceleration. This term matters for bodies that rotate quickly (e.g., spinning blades); a
  coupled solver that added it on its own must no longer do so.
- Hydrodynamic data files do not record the point about which their coefficients were computed (the BEM
  rotation center, which need not be the center of gravity stored in the file). If it is not the origin of
  the body reference frame, provide it, in the body reference frame, with the `h5_reference_points` list of
  a TDPF model specification (or `ChFsiSystemTDPF::SetHydroReferencePoints`) for Chrono::FSI-TDPF, or with
  the `reference_points` list of the `added_mass` entry of a preCICE MBS participant specification. The
  coefficients are then shifted at initialization.
- Explicit added mass blocks in a preCICE MBS participant specification may be declared in body axes with
  `frame: BODY`.
- With the APGD and Barzilai-Borwein solvers, the inverse of the total mass matrix is now recomputed
  whenever a hydrodynamic body rotates.

Results of simulations in which hydrodynamic bodies rotate change accordingly; for the small rotations
typical of linear potential-flow models, the differences are small.

## [Added] Chrono::VSG plugin for Chrono::Multicore, force networks, and instanced granular bodies

Chrono::VSG has two new components for plugins that visualize granular systems, and Chrono::Multicore
has a VSG plugin that uses them.

- `ChInstancedShapesVSG` draws granular bodies as GPU instances of shape templates: one unit template
  per primitive type (sphere and ellipsoid, box, cylinder, cone), scaled per instance, and one template
  per distinct geometry for capsules, rounded boxes and cylinders, triangle meshes, and convex hulls.
  Bodies are decomposed into their collision shapes (or, optionally, their visual shapes). The bodies
  drawn as instances are selected automatically by size (at most 10 times the median body size, among
  the bodies active at initialization) or explicitly; larger bodies, such as walls, keep the default
  binding. Per-body color and visibility callbacks are supported; inactive bodies are hidden by default.
- `ChForceNetworkVSG` draws a force network as segments between arbitrary points, either as lines or
  as lit cylinders, colored from a per-segment value (through a colormap or a two-color ramp) or with
  explicit colors, with a constant, value-mapped, or explicit radius in world units. Its capacity is
  fixed at construction; segments beyond it are dropped and counted.
- `ChVisualSystemVSG::ExcludeFromBinding` excludes a body from the default binding of visual assets,
  so that a plugin can draw it by other means.
- `ChMulticoreVisualizationVSG`, in the new library `Chrono_multicore_vsg` (built when Chrono::VSG is
  enabled, and linked by `find_package(Chrono)` when both the MULTICORE and VSG components are
  requested), draws the granular bodies of a Chrono::Multicore system as instances and the contact
  force network, walls included. The network is colored by the normal force, the Coulomb ratio, or the
  magnitude of the stored tangential displacement (SMC, MultiStep model), with a force threshold and
  slab and box region filters for section cuts. The plugin shows a panel with the Multicore timers,
  contact counts, NSC iterations and residual, number of threads, and contact history overflows, and
  can write an image of every n-th rendered frame (`SetImageOutput`, off by default). See the new demo
  `demo_MCORE_force_network`.
- `ChDemVisualizationVSG`, the VSG plugin for Chrono::DEM, draws the contact force network too, with the
  same coloring, threshold, and region options, from the new bulk accessor `ChSystemDem::GetContacts`
  (frictional simulations with contact recording; contacts with boundary conditions require the
  material-based contact model). See the new demo `demo_DEM_force_network`.

## [Added] Checkpointing of FEA meshes and internal state

Checkpoints now save, besides coordinates and velocities, the data that physics items carry from step
to step outside the system state vectors, so that a restart reproduces a continuous run. The design is
described in the developer manual "Physics Item Lifecycle".

- Physics items, FEA elements and FEA nodes can save and restore their internal state through the new
  virtual functions `SaveInternalState` and `LoadInternalState`, using the format-independent
  `ChCheckpointWriter` and `ChCheckpointReader` classes. An item that cannot save its internal state
  reports it through `SupportsCheckpoint`, and saving a checkpoint that includes it fails with an error.
- The internal state of the following elements is saved: plasticity data of `ChElementBeamIGA`, plastic
  strains of `ChElementHexaANCF_3813_9`, and the enhanced assumed strain parameters of
  `ChElementHexaANCF_3813`.
- SYSTEM checkpoints also save the accelerations (used, for example, by the inertial terms of IGA beams)
  and the internal state of all items. Checkpoint files written before this change can still be loaded.
- COMPONENT checkpoints support whole FEA meshes (`ChAssembly::Components::meshes`) and any other
  physics item (`ChAssembly::Components::items`), including their accelerations, reactions (for
  example, the multipliers of a `ChExternalDynamicsDAE`) and internal state.
- COMPONENT checkpoints can also hold blocks of data that are not part of a physics item, saved with
  `ChCheckpoint::SaveBlock` and loaded with `LoadBlock`. Chrono::Vehicle steering mechanisms use them to
  save the steering input they apply.
- Chrono::Vehicle deformable tires (ANCF, Reissner and solid FEA tires) implement `WriteCheckpoint` and
  `ReadCheckpoint`.
- The checkpoint time and states are now written with full precision. Previously, the time was written
  with 6 significant digits, so time-dependent inputs did not match after a restart.
- SYSTEM checkpoints also save the Lagrange multipliers of the assembly constraints and the timestepper
  state (the step size control state of the implicit integrators), and bodies and rotational FEA nodes
  save the derivatives of their rotation quaternion, so that restarts with HHT and the other implicit
  integrators reproduce a continuous run exactly.
- The HHT integrator now evaluates the constraint Jacobians at the beginning of each step for the term
  that involves the previous Lagrange multipliers, instead of reusing the Jacobians cached by the last
  linear solve. Results of HHT simulations of constrained systems change slightly.
- `SupportsCheckpoint` now returns false by default for physics items, FEA elements, FEA nodes and
  loads. Classes opt in once everything they carry from step to step is in the state vectors or saved
  as internal state; the built-in classes that do so return true. Saving a checkpoint of a system that
  contains a class that does not support checkpoints (for example a user-defined physics item, or a
  `ChExternalDynamicsODE` subclass) now fails with an error that lists the offending items. A
  user-defined class must override `SupportsCheckpoint` to return true (after saving any internal
  state) to be checkpointed. The list of classes that return false is in the developer manual.
- The enhanced assumed strain parameters of `ChElementShellANCF_3423` are saved as internal state.

## [Changed] Initialization of physics items

The one-time initialization of physics items was redesigned. The design is described in a new
developer manual, "Physics Item Lifecycle", in the new "Developer Manuals" section of the
documentation.

- Each physics item is initialized once, on its own. Items added to a system (and nodes or elements
  added to an FEA mesh) after the simulation started are initialized alone; the items already in the
  system are left untouched. Previously, adding a mesh, a node, an element, or a batch of items
  re-ran the initialization of *every* item in the system, so FEA meshes that were already deformed
  recorded their deformed shape as their new stress-free reference configuration.
- `ChMesh::ComputeMassProperties` no longer re-records the reference configuration of the mesh
  elements. Previously, every call (including calls made during a simulation, for example to
  report the inertia properties of a Chrono::Vehicle FEA tire or ANCF track shoe) made the elements
  treat their current shape as stress free.
- Initialization runs in two phases, each across all items before the next one starts:
  `SetupInitial` (data allocation and reference configuration) and the new `SetupInitialState`
  (initial conditions). A physics item can override `SetupInitialState` to set initial conditions
  that require all other items to have recorded their reference configuration (for example, to
  pretension an FEA mesh).
- `ChPhysicsItem::ResetInitialization` marks an item (and, for an assembly or mesh, all its
  contents) as not initialized, so that it records a new reference configuration from its current
  state at the next step. `ChPhysicsItem::IsInitialized` reports whether an item was initialized.
- `ChExternalDynamicsODE`, `ChExternalDynamicsDAE`, the hydraulic actuators, and `ChExternalFmu`
  are initialized automatically by the containing system. Their `Initialize()` function is
  deprecated and no longer needs to be called; existing calls keep working.
- The number of active coordinates of FEA nodes is recomputed every time the mesh is set up, so it
  stays correct for nodes fixed or released at any time.
- Loading a SYSTEM checkpoint into a system that was not yet initialized now initializes the system
  first, so that reference configurations are recorded from the system as built, not from the
  loaded state.

## [Added] Force accumulators for FEA nodes

FEA nodes now provide the same force accumulator mechanism as rigid bodies. Any number of accumulators
can be added to a node, each identified by the index returned when it is created, and each owned by
the code that created it. The accumulated loads are applied *in addition to* the force (and torque)
set directly on the node with `SetForce` (and `SetTorque`), so independent sources of applied loads
no longer overwrite one another.

- `ChNodeFEAxyz` (and derived node types such as `ChNodeFEAxyzD` and `ChNodeFEAxyzDD`) provides
  force-only accumulators: `AddAccumulator`, `EmptyAccumulator`, `AccumulateForce(idx, force)`, and
  `GetAccumulatedForce(idx)`. Forces are expressed in the absolute frame.
- `ChNodeFEAxyzrot` provides the full rigid-body API: `AccumulateForce(idx, force, point, local)` and
  `AccumulateTorque(idx, torque, local)`.
- `ChMesh::AddAccumulators` adds a new accumulator to every mesh node that supports one and returns
  the per-node accumulator indices (in the order of `ChMesh::GetNodes`); `ChMesh::EmptyAccumulators`
  clears them. Nodes without position degrees of freedom are marked with `ChMesh::NO_ACCUMULATOR`.

The accumulator implementation was moved from `ChBody` to its base class `ChBodyFrame`, which is
shared by `ChBody` and `ChNodeFEAxyzrot`. The `ChBody` API is unchanged. Accumulators are not copied
when a body or node is copied or assigned.

Loads applied through accumulators on internal nodes of a `ChModalAssembly` are included in the
reduced model, as are those set with `SetForce` and `SetTorque`.

Chrono::FSI now applies fluid forces on FEA nodes through a dedicated node accumulator (created when
the FEA mesh is added to the FSI system), mirroring how fluid forces are applied on rigid bodies.
Previously, the FSI interfaces set the fluid force with `SetForce`, overwriting any other force set on
FSI mesh nodes; such forces are now added to the fluid forces. This also fixes the generic FSI
interface (`ChFsiInterfaceGeneric`), which applied the 2-D mesh forces to the nodes of 1-D meshes.

## [Changed] Chrono::Sensor appearance of shapes with no visual material

A visual shape that carries no `ChVisualMaterial` is now rendered by Chrono::Sensor with
`ChVisualMaterial::Default()`, the same material `ChVisualShape::GetColor()` reports for an empty
material list and the same one the Irrlicht and VSG run-time visualization systems use. The OptiX
backend previously built its own default from literals, a 0.5 grey with roughness 1, which had
drifted from the shared default and made a material-less shape render about twice as dark under
Chrono::Sensor as under the other visualization systems.

**This changes rendered output.** Any scene containing a shape with no explicit material, including
a scene deserialized from a file saved with an empty material list, now renders brighter (diffuse
1.0 white instead of 0.5 grey) and glossier (roughness 0 instead of 1). Two standard helpers were
also inconsistent with each other and are now consistent: `chrono::utils::AddBoxGeometry` attaches
`ChVisualMaterial::Default()` through a default argument, while `ChBodyEasyBox` attaches nothing, so
the same box rendered white through one path and grey through the other.

To keep the previous appearance, attach an explicit material rather than relying on the default:

```cpp
auto mat = chrono_types::make_shared<ChVisualMaterial>();
mat->SetDiffuseColor({0.5f, 0.5f, 0.5f});
mat->SetRoughness(1.0f);
shape->AddMaterial(mat);
```

Note that the material the OptiX backend uploads is a snapshot taken when the device-side material
pool is built, not a live reference to the singleton. That happens when the sensor scene is
constructed, on the first sensor update, and not again, so mutating `ChVisualMaterial::Default()`
after that point has no effect on what a sensor renders. Mutating it at all is unsupported and
always was: it is shared by every material-less shape in the scene.

## [Added] Chrono::FEA multiphysics framework

A new FEA framework was added alongside the existing Chrono::FEA classes. It is built on the idea
that node states, element geometry, constitutive laws, and material-point data are orthogonal and
can be combined freely, which makes it possible to solve coupled problems (e.g., thermo-elasticity)
on a single discretization and to add new physics without modifying existing elements or materials.

The building blocks are:
- `ChField` - a collection of scalar or vector properties attached to each discretization point
  (`ChFieldScalar`, `ChFieldTemperature`, `ChFieldDisplacement3D`);
- `ChFEModel` - a collection of finite elements operating on one or more fields
  (`ChFEModelDeformation`, `ChFEModelThermal`, `ChFEModelThermoDeformation`);
- `ChFieldElement` - element geometry and shape functions, independent of the physics
  (`ChFieldElementTetrahedron4`, `ChFieldElementHexahedron8`, and their face wrappers);
- `ChMaterial3D...` - constitutive laws: St.Venant-Kirchhoff, Neo-Hookean and Ogden
  hyperelasticity, linear and nonlinear thermal materials, viscous damping
  (`ChMaterial3DStressViscoLinear`, `ChMaterial3DStressViscoNewton`), and arbitrary composition of
  two stress laws through `ChMaterial3DStressParallel` (e.g., to assemble a Kelvin-Voigt model);
- `ChDrawer` and `ChVisualDataExtractor` - a modular postprocessing system that extracts nodal or
  Gauss-point data (including tensor invariants and von Mises measures, optionally extrapolated to
  nodes) and renders it as glyphs or false-color meshes.

Loads and boundary conditions are applied with FEA-specific loaders (pressure, volumetric heat
source, imposed surface heat flux, convection, Stefan-Boltzmann radiation) and constraints
(`ChLinkField` to fix or drive field values, including rheonomic ones, `ChLinkFieldField` between
field nodes, and `ChLinkFieldFrame` to attach a field node to a `ChBody`). Collision of deformable
bodies is supported through both node clouds and extracted surface meshes. The helper class
`ChBuilderVolumeBox` generates regular grids of tetrahedra or hexahedra together with the
corresponding face lists, for easy application of surface loads.

```cpp
// A field of xyz displacements, a deformation model operating on it, and its material
auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
sys.Add(field);

auto model = chrono_types::make_shared<ChFEModelDeformation>(field);
model->SetAutomaticGravity(true);
sys.Add(model);

auto material = chrono_types::make_shared<ChMaterial3DStressNeoHookean>();
material->SetDensity(1000);
material->SetYoungModulus(3e6);
material->SetPoissonRatio(0.39);
model->material = material;

// Discretize a box with a regular grid of elements and fix one end
ChBuilderVolumeBox builder;
builder.BuildVolume(ChFrame<>(), 8, 3, 3,  // number of elements in x,y,z
                    3.0, 0.5, 0.5);        // dimensions in x,y,z
builder.AddToModel(model);
for (auto& node : builder.nodes.list())
    if (node->x() <= 0)
        field->NodeData(node).SetFixed(true);
```

These classes are provided by a new FEA-MULTIPHYSICS module (sources under
`src/chrono/fea/multiphysics/`), enabled by default and controlled through the CMake option
`CH_ENABLE_MODULE_FEA_MULTIPHYSICS`, itself conditional on the new option `CH_ENABLE_MODULE_FEA`.

Note that the default `EULER_IMPLICIT_LINEARIZED` timestepper should not be used with these
classes, since it omits the stiffness and damping contributions on the right-hand side. Use
`EULER_IMPLICIT` or `HHT` instead.

See `demo_FEA_multiphysics`, `demo_FEA_multiphysics_viscous` (structural damping and node-to-frame
constraints), `demo_FEA_multiphysics_contacts` (collision between deformable shapes), and
`demo_FEA_multiphysics_custom` (how to write a custom element, field, field data, and FE model).

## [Added] Chrono::PRECICE module

A new module provides adapters that expose a Chrono simulation as a
[preCICE](https://precice.org/) participant, for co-simulation with external solvers (e.g., CFD).
`ChPreciceAdapter` is the base class implementing the preCICE coupling loop, data exchange, and
optional run-time visualization, output, and soft real-time enforcement; `ChPreciceAdapterMbs` and
`ChPreciceAdapterSph` specialize it for a Chrono MBS system and for a Chrono::FSI-SPH fluid system,
respectively.

Coupling interfaces are described by a mesh type (`CouplingMeshType`: `GENERIC`, `RIGID_BODY_REFS`,
`RIGID_BODY_POINTS`, `FEA_MESH_NODES`, `FEA_MESH_POINTS`) and a data type (`CouplingDataType`:
`POSITIONS`, `ROTATIONS`, `DISPLACEMENTS`, `LINEAR_VELOCITIES`, `ANGULAR_VELOCITIES`,
`LINEAR_ACCELERATIONS`, `ANGULAR_ACCELERATIONS`, `FORCES`, `TORQUES`, `GENERIC`). Coupling mesh
vertices on rigid bodies can be specified either through a
triangular mesh (OBJ or STL) or as an explicit list of 3D points, and callbacks are available for
user-defined operations before and after each dynamics advance. A generic driver program is also
provided, which runs an arbitrary Chrono preCICE adapter defined entirely through a YAML
specification file.

FEA meshes can be coupled through `FEA_MESH_NODES` interfaces: the MBS adapter exchanges the nodes of
its FEA meshes (applying the received forces through node force accumulators), and the SPH adapter
represents 1-D FEA meshes (e.g., cables) with proxy meshes built from node positions and segments given
in its own specification.

See `demo_PRECICE_sphere_drop` (Chrono MBS coupled with Chrono::FSI-SPH),
`demo_PRECICE_flexible_cable` (Chrono FEA cable coupled with Chrono::FSI-SPH), and
`demo_PRECICE_flap_openfoam` (Chrono MBS coupled with OpenFOAM, matching the corresponding preCICE
tutorial).

## [Changed] Velocity-level constraints and end-of-step state updates

Two related changes were made to the `ChIntegrable` and `ChPhysicsItem` interfaces. Both affect user
code that implements custom physics items or custom integrable objects.

The functions `LoadConstraint_C`, `LoadConstraint_Ct`, `IntLoadConstraint_C`, and
`IntLoadConstraint_Ct` take an additional scaling factor `c_vel`, to be used in place of the usual
factor `c` when the constraint acts at the velocity level (nonholonomic constraints, constraints
imposing motor velocities, etc.). This also allows constraints on the coordinates of first-order
ODEs, which are stored in the "velocity" part of the usual second-order ODE state. The Chrono
timesteppers were updated to exploit this mechanism.

```cpp
void MyItem::IntLoadConstraint_C(const unsigned int off,
                                 ChVectorDynamic<>& Qc,
                                 const double c,      // scaling at the position level
                                 const double c_vel,  // scaling if constraint is at velocity level
                                 bool do_clamp,
                                 double recovery_clamp) override;
```

New functions `ChIntegrable::StateOnEndStep()`, `ChPhysicsItem::IntStateOnEndStep()`, and
`ChElementBase::ElementUpdateEndStep()` provide a hook that is invoked once per completed time step
(and, in static analysis, after each incremental outer step) rather than at every state scatter and
update. This is what constitutive models with internal history - plasticity, damage, creep - need,
since those must not be advanced during the Newton iterations of an implicit or static solver. The
default implementations do nothing, so existing elements and physics items are unaffected.

## [Changed] Refactoring of Chrono output and checkpointing

The output and checkpointing classes introduced in Chrono 10.0.0 were refactored and relocated to
`src/chrono/input_output/`. The main user-visible changes are:

- `ChOutput::Type` was renamed to `ChOutput::Format` (`ASCII`, `HDF5`, `NONE`), to distinguish the
  output file format from the new output organization mode.
- A new `ChOutput::Mode`, set in the `ChOutput` constructor, selects how output is organized:
  `FRAMES` groups data frame by frame and is suited for postprocessing and rendering, while the new
  `SERIES` mode groups data component-by-component, producing time histories for individual
  quantities. `SERIES` is supported for both the ASCII and HDF5 formats.
- Output and visualization settings were collected in `Settings` structures owned by the respective
  classes, and are used consistently by the Chrono YAML parsers and the Chrono preCICE adapters.
- Various output and checkpointing functions were renamed for consistency, the functions that write
  the time stamp and section of an output database were exposed in the public API, and functions
  were added to set and get the time associated with a checkpoint and to write and read custom state
  information to and from a checkpoint database (`COMPONENT`-type checkpoints only).
- `ChAssembly::Components` now also reports shaft-body constraints.
- All `ChObj` instances receive a default name, so that output and checkpoint databases always have
  usable section identifiers.

Chrono::Vehicle output was updated accordingly. See `demo_MBS_checkpoint`, `demo_FEA_checkpoint`, and
`demo_VEH_Checkpoint`.

## [Changed] Chrono::FSI-SPH API and terminology

The Chrono::FSI-SPH public API was reworked for consistency, and the "elastic SPH" terminology was
replaced throughout by "CRM" (Continuum Representation Model):

- The boolean flag `elastic_SPH` was replaced by an enum `PhysicsProblem` (`CFD` or `CRM`).
  Accordingly, `SetElasticSPH(const ElasticMaterialProperties&)` was replaced by
  `SetCrmSPH(const SoilProperties&)`, alongside the existing `SetCfdSPH(const FluidProperties&)`.
  Numerous functions, member variables, and printed diagnostics were renamed to match; only the
  parameters relevant to the current physics problem and rheology model are now reported.
- The active-domain (CRM) API was redesigned to use explicit per-solid axis-aligned bounding boxes:
  `SetActiveDomainBody()`, `SetActiveDomainMesh1D()`, and `SetActiveDomainMesh2D()` now take a
  `ChAABB`, with corresponding wrappers on `ChFsiProblemSPH` that accept a `ChBody` or a
  `fea::ChMesh`. `SetActiveDomainDelay()` was renamed `SetFreeFlowDuration()`.
- Configuration setters now throw if called after `Initialize()`, instead of being silently ignored,
  and post-initialization updates of the computational domain are propagated to the device.
- Functions to add SPH particles and BCE markers were reorganized, an FSI body can be added with
  user-specified BCE markers, utility functions were added to query whether a rigid body or FEA mesh
  was declared as an FSI solid, and an FSI system or interface may now be created with no associated
  MBS system.
- Chrono::FSI-TDPF functions needed outside the Chrono::FSI framework were exposed as public.
- The particle and marker getters of `ChFsiFluidSystemSPH` (`GetParticlePositions`,
  `GetParticleVelocities`, `GetParticleAccelerations`, `GetParticleForces`,
  `GetParticleFluidProperties`, their `Real3` and NumPy variants, `GetFreeSurfaceFlags`, and
  `FindParticlesInBox`) take a `MarkerGroup` argument (`FLUID`, `SOLID`, or `ALL`, the default) and
  return markers in the same order. Accelerations and forces now include BCE markers, so by default
  they have one entry per marker instead of one per SPH particle. For a BCE marker on a solid, the
  acceleration is that of the solid at the marker and the force is the fluid force on the marker
  (summed over the markers of a solid, these give the fluid force on the solid); BCE markers on fixed
  boundaries report zero. `FindParticlesInBox` returns indices in the `ALL` order, as expected by
  the indexed getters, and no longer writes past the end of its output. With implicit SPH, the
  accelerations and forces are no longer off by a factor equal to the particle mass.
- The new getters `GetParticleStressDiagonal` and `GetParticleStressOffDiagonal` (CRM only) return
  the diagonal and off-diagonal Cauchy stress components of the markers in a `MarkerGroup`; for a
  BCE marker, this is the stress extrapolated from the neighboring SPH particles.

Configuration and run-time issues with double-precision Chrono::FSI-SPH builds were also fixed. See
`demo_FSI-SPH_PlateSinkage` and the YAML-driven `demo_YAML_fsi`.

## [Added] AMD GPU support and vendor-agnostic GPU layer

Chrono modules that offload to the GPU can now be built against the AMD ROCm/HIP stack in addition
to CUDA, on both Linux and native Windows. Internally, CUDA-specific names were replaced by
architecture-agnostic ones (wrapper functions carrying a `gpu` prefix) across Chrono::FSI-SPH and
Chrono::DEM, GPU backends are resolved from the hardware actually present rather than from the SDKs
that happen to be installed, and the exported Chrono CMake package configuration is aware of the HIP
backend. A `CHRONO_HAS_HIP` configuration macro is defined when building with HIP, and the ROCm
version actually found is reported instead of the one Chrono was built with.

Chrono was also updated for CUDA 13.x (including Thrust/CCCL 3.x), GCC 15, and the IntelLLVM
compiler. Documentation was added covering ROCm/HIP installation, Chrono::FSI CUDA/HIP requirements,
and tuning of the Chrono::FSI-SPH demos on AMD Instinct hardware.

## [Added] Metal ray-tracing backend in Chrono::Sensor

Chrono::Sensor gained a third rendered-sensor backend, built on Apple's Metal ray-tracing API and
enabled with the CMake option `CH_USE_SENSOR_METAL_RT` (on by default on Apple platforms, where it is
the only option: OptiX requires CUDA and MoltenVK does not implement the Vulkan ray-tracing
extensions). It covers the RGB, depth, normal, segmentation and physical cameras, lidar and radar.

`ChMetalRTScene` mirrors the public surface of `ChOptixScene`, so a program that configures lights,
background, fog and environment maps through `manager->scene` compiles unchanged against whichever
backend the build selected. Shading targets parity with the OptiX backend rather than a separate
look, including rectangle and disk area lights and the shared `ChVisualMaterial::Default()` shading
of shapes that carry no material.

The sensor demos, the sensor-equipped Viper and Curiosity SCM demos, and the sensor unit tests that
only exercise the public API now build on any render backend rather than on OptiX alone, gated on
the new `CH_SENSOR_HAS_RENDER_BACKEND` rather than on a particular one. `verify_render_math` checks
rendered images against analytically computed ground truth, and `utest_SEN_metal_stochastic` asserts
statistically on the features that are stochastic by construction.

## [Added] Vulkan ray-tracing backend in Chrono::Sensor

Chrono::Sensor gained a Vulkan ray-tracing camera backend, validated for parity against the OptiX
backend and enabled with the CMake option `CH_USE_SENSOR_VULKAN_RT` (with
`CH_USE_SENSOR_VULKAN_RT_GPU` selecting the GPU renderer, falling back to a CPU renderer when no
Vulkan RT device is available). Being vendor-neutral, this backend also makes Chrono::Sensor usable
on AMD hardware.

Related changes: `ChScene` was renamed and relocated as `ChOptixScene` for consistency; run-time
shader compilation uses OptiX-IR instead of PTX, with shaders staged at build time and guarded
against going stale; every RNG buffer receives its own stream under a fixed seed, and the
reproducibility contract for stochastic sensors is now documented. Chrono::Sensor can also render
Chrono::FSI-SPH particle systems.

## [Added] Rounded shapes and visual shape type queries

`ChVisualShape` now exposes an enum `ChVisualShape::Type` and a `GetType()` accessor, which replaces
chains of `dynamic_cast` when dispatching on shape type. Visualization and collision backends use it
to report, rather than silently ignore, visual and collision shapes they cannot handle.

Rounded boxes and rounded cylinders are now supported end to end: tessellation was added for rounded
visualization shapes and rendering enabled in Chrono::VSG, and rounded box and cylinder collision
shapes are supported by the Bullet-based collision system. Support-point computation for rounded
shapes was fixed in both the Bullet-based and multicore collision systems. See
`demo_MBS_object_drop` and `demo_VSG_assets`.

## [Added] New geometry and collision utilities

- `ChDelaunay2D` performs a 2D Delaunay triangulation of a set of points, either returning a new mesh
  or filling an existing `ChTriangleMeshConnected`:
  ```cpp
  auto mesh = ChDelaunay2D::CreateMesh(points);
  ```
- `ChConvexDecompositionVHACD` provides volumetric convex decomposition of complex triangle meshes,
  based on the modern V-HACD 4.1 library. The original HACD implementation was deprecated and
  removed. See `demo_MBS_convex_decomp` and `demo_IRR_decomposition`.
- `ChTriangleMeshConnected::WriteSTL()` writes a mesh to a binary STL file, and the documentation and
  behavior of `RepairDuplicateVertices()` were clarified.
- `ChAABB` and `ChIntAABB` were separated into their own header and implementation files.
- `ChBodyGeometry::Combine()` merges several body geometry objects, each defined relative to its own
  reference frame, into a single object; `CreateVisualizationAssets()` and `CreateCollisionShapes()`
  accept an optional body-relative frame.
- Utility functions were added for inertia and gyration calculations, for creating output
  directories, and for reading a `ChVector2d` from JSON and YAML specification files.
- `ChConvexHullLibraryWrapper::ComputeHull()` is now static and returns a success flag,
  `ChCollisionModel::GetPhysicsItem()` was obsoleted, `ChIrrTools` methods were properly capitalized,
  and const correctness was improved across the geometry, asset, and collision classes.
- `ChSystem` gained an option to skip the collision detection phase for a given dynamics advance
  step, functions to query whether the system is initialized and updated, and getters for the
  registered collision callbacks.

## [Changed] Chrono::Vehicle API updates

- The vehicle chassis initialization callback `ChChassis::Construct` was renamed `OnInitialize`, and
  a mechanism was added to overwrite the collision geometry of a rigid chassis.
- New functions return the linear and angular velocities of a `ChVehicle`, collect all bodies in a
  wheeled or tracked vehicle, and relocate a vehicle after initialization
  (`ChVehicle::Relocate(const ChVector2d& xy_pos, double yaw_angle)`). Accessors were added for the
  shaft-body axle connections of a suspension subsystem, and TSDA and RSDA force and torque functor
  parameters can now be modified after construction.
- The lateral and longitudinal vehicle controllers and the path-follower driver models were
  refactored.
- `ChInteractiveDriver` supports game-style driving through a new `KeyboardMode::HELD` mode, in which
  inputs follow the keys currently held down; the historical incremental behavior remains available
  as `KeyboardMode::CUMULATIVE`.
- The single-wheel test rig was refactored, including a new mechanism for using CRM terrain and for
  setting active domains for the wheel parts.
- `SCMTerrain` gained an optional GPU backend for ray casting and contact forces (guarded by
  `CHRONO_HAS_SCM_GPU`, with a CPU reference implementation available for validation).
- A `ChJoint` can now be of type `CYLINDRICAL`, and this joint type is exposed in the YAML parser.
- The M113, `M113_Vehicle`, and derived classes were redesigned to properly guard FEA-based options.
  A RoboSimian model constructed from a URDF file was added, together with a Chrono::VSG plugin for
  URDF models. `ChRobotActuation` was moved to the Chrono robot models library, which can now be
  excluded from the build.
- The Chrono::Vehicle FMUs and demos were updated to reflect the current Chrono::Vehicle API.
- The deformable tire class hierarchy was refactored. `ChFEATire` is now the base class for all tires
  built on an FEA mesh (`ChANCFTire`, `ChReissnerTire`, and `ChSolidFEATire`), and the FEA mesh
  specific functions (`GetMesh`, `GetLoadContainer`, `AddVisualShapeFEA`, `EnableRimConnection`) moved
  from `ChDeformableTire` to `ChFEATire`. The former co-rotational solid-element tire classes
  `ChFEATire` and `FEATire` were renamed `ChSolidFEATire` and `SolidFEATire` (JSON template
  `SolidFEATire`). Every deformable tire provides a triangle surface mesh over its nodes
  (`ChDeformableTire::GetSurfaceMesh`), which is used for coupling with CRM terrain through the new
  `ChFsiProblemSPH::AddFeaSurface` function.

## [Added] Extended YAML and JSON model specification support

Basic utilities for parsing YAML and JSON files were implemented in the core Chrono library, along
with `ChYamlFileHandler`, a utility class for handling data files referenced from a YAML
specification (and which can also be defined programmatically). The Chrono YAML parsers were
extended and made consistent:

- Initial support for specifying FEA models (see `demo_YAML_fea`) and Chrono::FSI-SPH problems (see
  `demo_YAML_fsi`).
- FEA meshes defined in the multibody model can be declared as FSI solids in a Chrono::FSI-SPH
  problem through the `fsi_meshes` list of the FSI specification file, with optional settings for the
  BCE marker patterns and FEA node directions. See the flexible cable models (CRM and CFD) in
  `demo_YAML_fsi`.
- Selected nodes of FEA beams can be included in the simulation output through the `output_nodes`
  key of a beam (`all` or a list of node indices). Node positions and velocities, as well as node
  orientations and angular velocities or node slopes (depending on the node type), are written by
  `ChOutputASCII` and `ChOutputHDF5` in both output modes, including from the Chrono::PRECICE
  multibody adapter. See `demo_YAML_fea`.
- Output and run-time visualization settings now use the common `Settings` definitions shared with
  `ChOutput` and the visualization systems. Note that the default visualization type is now `NONE`,
  which disables run-time visualization altogether.
- Thread counts can be set from an MBS YAML simulation file.
- Generic functions for reading body geometry eliminate duplication across parsers, errors while
  opening a JSON file now throw, and a command line parsing error is rethrown rather than exiting.

The YAML schema documentation was audited against the parser code, and several documented settings
that were unreachable in practice were fixed.

## [Added] YAML specification of single-wheel test rig simulations

The Chrono::Vehicle single-wheel test rig (`ChWheelTestRig`) was extended, and test rig simulations
can now be fully specified through YAML files (simulation type `WHEEL_RIG`), run with `run_chrono` or
from a user program (see `demo_YAML_wheel_rig`):

- Wheel assemblies: besides a Chrono::Vehicle wheel and tire, optionally attached to a
  Chrono::Vehicle suspension, the rig accepts wheel assemblies built outside Chrono::Vehicle (derived
  from `ChWheelTestRig::WheelAssembly`). In YAML, such custom assemblies are created by factories that
  the application registers with `ChParserWheelRigYAML::RegisterWheelAssembly` (see the Viper wheel in
  `demo_YAML_wheel_rig`).
- Steering: a wheel on a steerable suspension is steered about its kingpin through a steering actuator
  (for a Chrono::Vehicle suspension, a rig steering rack attached to the tierods). Either the actuator
  coordinate or the steering angle can be prescribed; a steering angle is converted to the actuator
  input through a kinematic map computed at initialization, with an optional feedback correction.
  Steering angles are measured from the loaded configuration, so a zero steering angle retains the
  static toe of the suspension under the normal load.
- Drop phase: with a suspension, the suspension travel is held at its static equilibrium under the
  normal load while the wheel is lowered, and released once the tire carries the normal load. The
  suspension mass is now included in the load supported by the wheel.
- Settling phase: the drop is preceded by a terrain settling phase (by default 0.5 s for CRM and
  granular terrain, none for rigid and SCM terrain), during which CRM active domains are disabled so
  that the entire terrain patch settles.
- Terrain: rigid, SCM, granular, or CRM terrain. A CRM terrain is specified through an SPH simulation
  file, using the same SPH model and solver schemas as an FSI simulation, and the SPH and multibody
  systems can use different step sizes.
- Output: the rig reports its measurements and kinematics as named output channels
  (`ChWheelTestRig::GetOutputChannels`), which are written to the Chrono output database through the
  new named scalar channels of `ChOutput`. A YAML specification can also request Gnuplot plots of
  these channels.
  Positions and forces are reported at the wheel center. The channels include the vertical load
  applied to the wheel hub, the vertical motion of the rig chassis, and the horizontal wheel force
  along and normal to the wheel heading. A custom wheel assembly can add its own channels and provide
  the lowest point of the wheel, for a direct measure of sinkage.
- A simulation can end when the wheel reaches the end of the terrain patch
  (`ChWheelTestRig::PatchEndReached`), and a test specification can override the normal load of the
  rig model.

The new YAML schemas are documented in the Chrono::Parsers manual.

## [Added] Chrono::Modal reduced model serialization and applied loads

A reduced modal model can now be saved and reloaded through the Chrono archive system, using
`ChModalAssembly::SaveReducedModel()` and `ChModalAssembly::LoadReducedModel()`. Serialization
support was added for real and complex sparse matrices to make this possible.

`ChModalAssembly` also supports applied loads (`ChLoad` subclasses through a `ChLoadContainer`).
Currently, only loads derived from `ChLoadBodyForce`, `ChLoadBodyTorque`, and `ChLoadBodyBody` are
supported. Stiff loads contribute to the reduced stiffness and damping matrices, so they can be used
as internal bushings, while non-stiff loads are treated as external forces projected onto the modal
basis. Gravity handling in modal assemblies was also fixed.

See the Chrono::Modal demos and the corresponding unit tests.

## [Changed] Build requirements and third-party dependencies

- Chrono now requires a C++17-capable compiler, and this is enforced throughout the build.
- The bundled `filesystem` and `variant` implementations were removed and replaced with
  `std::filesystem` and `std::variant`. Note that `std::filesystem::path::extension()` includes the
  leading `.` character, unlike the previous custom implementation.
- The bundled GIMPACT and Easy_BMP third-party libraries, as well as the original HACD convex
  decomposition code, were removed.
- Chrono::Multicore now uses Eigen instead of Blaze for its linear algebra.
- The HDF5 dependency was bumped to version 2.0.0, the Chrono::VSG library versions were updated, and
  the VSG build scripts now use assimp 6.0.5.
- New CMake options allow disabling the FEA (`CH_ENABLE_MODULE_FEA`), FEA-MULTIPHYSICS
  (`CH_ENABLE_MODULE_FEA_MULTIPHYSICS`), and robot models libraries, all enabled by default.
- A precompiled header was added to `Chrono_core` to reduce build times, and the unused CMake
  variable `CH_COMPILER` was eliminated.
- The obsolete AppVeyor configuration scripts were removed.

## [Removed] Chrono::Matlab module

The Chrono::Matlab module, which allowed exchanging matrices and variables with a running Matlab
engine and provided the `ChSolverMatlab` linear solver wrapper, was obsoleted and removed, together
with its demos (`demo_MTLB_matlab`, `demo_MTLB_functions_plot`, `demo_FEA_cablesMATLAB`), its
installation guide, and its tutorials. The CMake option `CH_ENABLE_MODULE_MATLAB`, the configuration
macro `CHRONO_MATLAB`, and the `Matlab` component of the exported Chrono CMake package no longer
exist.

Note that the Chrono::Cosimulation module, which supports co-simulation with Simulink over TCP/IP
sockets, is unaffected and still available.

## [Fixed] Miscellaneous bug fixes and stability improvements

Notable fixes since the 10.0.0 release:

- Tapered Timoshenko beam sections used shear correction factors computed from a mismatched section
  length.
- The approximate Jacobian evaluation of `ChHexahedronFace` was four times larger than the correct
  value, which affected simulations applying a pressure load to a hexahedron face. A related indexing
  error when generating the hexahedron face in the `-eta_1` direction was also fixed.
- Meshing of box shapes with tetrahedra now uses a Kuhn decomposition (6 tetrahedra per cell) instead
  of the previous 5-tetrahedra decomposition, which was not conformal on interior faces.
- The joint locking feature (link-lock formulation) now correctly keeps the bodies in their current
  relative configuration.
- Several mesh-mesh collision issues were fixed in the Bullet-based collision system, and
  uninitialized memory was fixed in the Chrono::Multicore MINRES solver.
- In Chrono::FSI-SPH: an fp32 overflow in the MCC plastic return mapping that poisoned the
  consolidation pressure and produced NaN particle densities; a mu(I) cohesion term that destabilized
  statics and bearing response (now with a zero-tension cutoff); the normalization factor of the
  quintic spline SPH kernel; handling of markers outside the computational domain; and the
  rheology-failure error flag, which never actually reported.
- In Chrono::FSI-SPH, `CreatePointsCylinderExterior` placed one BCE layer too many on the cylinder
  side wall (the end caps were correct), and `CreatePointsTruncatedConeExterior` (also used by
  `CreatePointsConeExterior`) changed the cone slope when adding layers, created no base cap, and
  with Cartesian points cut the layers off at the base radius. Both now create the configured number
  of layers on every surface, starting at the surface. Containers built with
  `CreatePointsCylinderExterior` therefore have one side-wall layer fewer than before.
- In Chrono::FSI-SPH, the fluid loads on rigid bodies and flexible solids are now summed in a fixed
  order instead of with floating-point atomics, so repeated runs with the same GPU and build give
  bit-identical results.
- In Chrono::FSI-SPH, 1D flexible solids (cables and beams) used swapped interpolation weights between
  the two nodes of a segment: a BCE marker placed at a fraction t along the segment gave the share t
  of its fluid force to the first node and 1-t to the second, the reverse of its position, and its
  acceleration was interpolated from the nodes with the same swapped weights. Both now use the weights
  (1-t, t). Results of simulations with 1D FSI solids change; for example, the final cable displacement
  in `demo_FSI-SPH_Flexible_Cable` changes by about 1%.
- Transparent objects did not cast shadows, and Chrono::VSG rendering was incorrect when physics
  items were bound after visualization initialization or when body frame visibility was set
  beforehand. `ChColormap` crashed on NaN values (now rendered black), Irrlicht node lifetime
  management was reworked (fixing a debug crash with multiple cameras), and glyph rendering and
  scaling were corrected in Irrlicht.
- `ChObjectExplorer` leaked every `ChValue` allocated by a search, and an out-of-bounds access was
  fixed in the `ChVector3::GetDirectionAxes()` fallback.
- Point transformation from local to absolute frame was incorrect for `ChBodyAuxRef`, the `ChBox`
  constructor taking individual lengths was fixed, and the AABB calculation for `ChBodyGeometry` was
  corrected.
- Materials loaded from an MTL file are now stored in the order referenced by the associated OBJ
  file, and only materials actually referenced are retained.
- FMU resource directories resolved to a relative path on POSIX systems.
- `ChSystem::DoAssembly()` at the acceleration level reported the velocity increment of a small
  linearized step as the acceleration. That increment satisfies `Cq a = 0`, so it omitted the
  quadratic-velocity term (for a swinging pendulum, the entire centripetal acceleration) from both
  the accelerations and the reactions it scattered; at rest the result was correct, which is how it
  went unnoticed. The acceleration level now takes a second linearized step whose constraint
  right-hand side carries the quadratic-velocity term (obtained by central differencing of the
  constraints), so bilateral constraints get the correct acceleration-level solution while unilateral
  constraints and frictional contacts keep their velocity-level treatment. The differencing (step
  1e-6) puts a roundoff floor on the reported accelerations, also at rest where they were previously
  exact, of about 1e-4 times the constraint's length scale (SI units), and on the reactions of that
  times the mass involved. With active contacts, resting and separating cases are unchanged; for a
  sliding frictional contact the relaxed cone complementarity of the velocity-level step already
  alters the sliding velocity, so the reported acceleration is not meaningful there, before or after
  (a pre-existing limitation of assembly with active contacts, to be addressed separately). Also,
  `DoAssembly()` no longer leaves its internal 1e-6 step in the system, so `DoFrameKinematics()`
  advances by the requested step. Unit tests check a pendulum against its closed form at two lengths
  (#846).
- In the Bullet collision system, cone shapes collided as if larger than the cone by the collision
  margin (radially by the envelope plus the safe margin, at the base and apex by half the envelope
  plus the safe margin), capsule ends extended one envelope too far, and capsule-box contacts used
  the wrong capsule axis, so that, for example, a capsule standing on or lying across a box generated
  no contacts.
- All implicit integrators now skip the analyze phase of a sparse direct solver when the system
  structure did not change (previously only HHT did), which reduces the cost of each step with, for
  example, the linearized Euler integrator and Pardiso MKL. The ADMM solver also skips it when it
  refactorizes after updating its penalty parameter. In addition, the direct solvers now perform
  the analyze phase whenever the problem size or the number of matrix nonzeros changed: some changes
  made during a simulation (such as fixing a body or disabling a link) are not flagged as structural
  changes, and skipping the analysis in those cases could produce wrong results or a crash.
- In the single-wheel test rig (`ChWheelTestRig`) without a suspension, the slip angle rotated the
  wheel about a vertical axis 0.3 m to the side of the wheel center, which moved the wheel fore and aft
  relative to the carrier. With a time-varying slip angle, the hub speed therefore differed from the
  prescribed longitudinal speed, and the longitudinal slip oscillated (for example, between 0.10 and
  0.54 instead of a constant 0.28 for the Viper wheel YAML demo). The slip angle is now imposed about
  the vertical axis through the wheel center. In addition, the reported steering angle of a wheel
  without a suspension is now zero; it previously repeated the imposed slip angle with opposite sign.
- Stiff `ChExternalDynamicsODE` and `ChExternalDynamicsDAE` items (and therefore `ChHydraulicActuator`
  and stiff `ChExternalFmu` models) counted their mass twice in the Newton matrix of the implicit
  integrators: their Jacobian blocks repeated the mass that the solver already takes from the item's
  variables. Newton now converges in far fewer iterations (about 5 times fewer for
  `demo_MBS_hydraulic_actuator`), and the results of `EULER_IMPLICIT_LINEARIZED` and of runs with a
  fixed number of Newton iterations change: these lagged the internal state rates, for example by
  about 8% in the cylinder pressures of the hydraulic actuator demo with 3 Newton iterations per step.

# Release 10.0.0 (2026-03-27)

## [Changed] Python support in conda packages

Conda packages (see the [anaconda project page](https://anaconda.org/channels/projectchrono/packages/pychrono/overview)) are provided for Python versions 3.12 and 3.13 for all supported platforms (Linux, Windows, and MacOS).

Note that, because of incompatibilities between SWIG versions used in Chrono and the `pythonocc-core` dependency currently available on `conda-forge`, support for the Chrono::Cascade module is not included in PyChrono 10.0 conda packages.

User who want to target a different Python version or use Chrono::Cascade support through PyChrono need to build PyChrono from the Chrono sources (see the [documentation](https://api.projectchrono.org/module_python_installation.html)).

## [Added] PyChrono-NumPy integration

PyChrono now provides optional NumPy integration (enabled when NumPy is detected at build time) for convenient and efficient data exchange between Chrono types and the Python ecosystem.

Key additions include:
- `to_numpy()` helpers for core math types (`ChVector3d`, `ChQuaterniond`, `ChMatrix33d`, `ChMatrixDynamicd`, `ChMatrix66d`).
- `__array__` support so Chrono objects can be used directly with NumPy APIs (e.g., `np.asarray(obj)`), with optional dtype conversion.
- Constructors from NumPy arrays for `ChMatrix33d` and `ChMatrixDynamicd`.
- New SPH FSI convenience getters returning NumPy arrays (e.g., particle positions/velocities/properties), enabling vectorized post-processing.

The original numpy-sensor integration is re-organized to align with the new framework. 
- When NumPy is detected at build time, ``Get*Data()`` functions will be made available. 
- When NumPy is not available, PyChrono continues to build normally, with NumPy-specific features excluded. With this, the sensor PyChrono module is now able to build without NumPy.

## [Added] Chrono::Sensor features and updates

The Chrono::Sensor module can now be built without OptiX support, on platforms where that is not installed or not available. 
OptiX use and the corresponding ray tracing-based sensor models (camera, lidar, radar) can be enabled at configuration time by setting the CMake variable `CH_USE_SENSOR_OPTIX` to `ON`.  
With this, sensor models that do not rely on OptiX (e.g., GPS or IMU) are now available on all platforms. 

New features added to the camera sensor in the Chrono::Sensor module are listed below. 
See [demo_SEN_camera](https://github.com/projectchrono/chrono/blob/main/src/demos/sensor/demo_SEN_camera.cpp) and [demo_SEN_cornell_box](https://github.com/projectchrono/chrono/blob/main/src/demos/sensor/demo_SEN_cornell_box.cpp) for usage and rendering examples.

- Chrono::Sensor now provides multiple types of lights, including Point Light, Spot Light, Directional Light, Rectangle Area Light, Disk Area Light, and Environment Light.
- A new rendering algorithm, `Integrator::PATH`, was added to the camera sensor. <br>
  Users can choose the rendering algorithm (the previous `Integrator::LEGACY` or the new `Integrator::PATH`) by changing the `Integrator` flag in the ChCameraSensor constructor.
- A new auxiliary map generator, `ChNormalCamera`, allows generation of normal maps.
- A new type of camera sensor, `ChPhysCameraSensor`, was added. This is a physics-based camera sensor and additionally considers multiple optical artifacts, including defocus blur, vignetting, exposure triangle, noises, and camera response function (CRF). <br>
  Users can change the camera setting parameters, including aperture number, exposure time, ISO, float focal length, and focus distance. See [demo_SEN_phys_cam](https://github.com/projectchrono/chrono/blob/main/src/demos/sensor/demo_SEN_phys_cam.cpp) for an example.

The `TensorRT` feature was removed. With PyChrono now wrapping the Chrono::Sensor module, this feature was superfluous. Users can now transfer data to Python nodes through Chrono::ROS or directly use PyChrono.

## [Added] Support for output and checkpointing

A set of new classes were added to the core Chrono module to support simulation output and checkpointing. Output databases can be created in ASCII text or HDF-5 format. Currently, only the ASCII text format is supported for checkpint database files.

A Chrono checkpoint database can be of `SYSTEM` type (in which case it contains all states associated with a given system) or of `COMPONENT` tpe (in which case it contains states for specific subsets of Chrono phsics items). The latter option is useful in checkpointing and initializing from a checkpoint sub-assemblies, for example vehicle systems.
Note that, when importing a checkpoint to initialize a give system (`SYSTEM`-type checkpoint) or a subset of physics items (`COMPONENT`-type checkpoint), it is the caller's responsibility to ensure that the target objects (system or component lists) match the number and order in the system from which the checkpoint was generated.

Support for checkpointing was also added to Chrono::Vehicle. A vehicle checkpoint database is always of type `COMPONENT`, thus allowing exporting a checkpoint with the state of vehicle from a larger Chrono simulation, as well as initializing a single vehicle from a checkpoint file within a larger Chrono simulation.

## [Added] New Python and CSharp wrappers

Additional Chrono modules were wrapped for use in Python (through PyChrono) or in C#:

- new PyChrono wrapped modules: Chrono::VSG and Chrono::FSI-SPH.
- new C# wrapped modules: Chrono::Sensor, Chrono::VSG, Chrono::ROS, and the Chrono robot models library.

In addition, more capabilities from the Chrono::Vehicle module are now also available through PyChrono:
- the `ChTireTestRig` model is now available to Python users.
- the `GetModifiedNodes` and `SetModifiedNodes` SCMTerrain functions are now exposed in PyChrono.


Note that PyChrono now supports multi-threading in Project Chrono. Callbacks from co-simulated systems (e.g., SPH and MBS via the Chrono::FSI-SPH module) are now work in PyChrono. 

## [Changed] Refactor Jacobian update strategy for implicit integrators

These changes allow lagging Jacobian evaluation and factorization across multiple time steps. This is an extension of the previous "modified Newton" strategy where it was possible to use the same Jacobian matrix for all iterations of the Newton process at a given integration step.

Previously, the two options (full Newton and modified Newton) were controlled through a boolean, such that `modified_Newton = true` resulted in the Jacobian evaluation and factorization happening once per step and `modified_Newton = false` resulted in Jacobian evaluations and factorizations at every Newton iteration.

With the new strategy, there are 4 options provided through the `ChTimestepperImplicit::JacobianUpdate` enum:

| Option             | Strategy                                         |
| :----------------- | :----------------------------------------------- |
| `EVERY_ITERATION`  | Full Newton: Jacobian updated at every iteration |
| `EVERY_STEP`       | Jacobian updated at every step                   |
| `NEVER`            | Jacobian never updated                           |
| `AUTOMATIC`        | Automatic Jacobian update                        |

The options `EVERY_ITERATION` and `EVERY_STEP` correspond to the previous two available options. 
The option `NEVER` instructs the code to use the same Jacobian factorization from the very first step throughout the entire simulation.
The option `AUTOMATIC` leads to reusing a Jacobian factorization until there’s a Newton convergence failure with an out-of-date Jacobian.

The Jacobian update strategy method is set through the function `ChTimestepperImplicit::SetJacobianUpdateMethod` (default value EVERY_STEP).
This function can also be called during half-way through the simulation, including a change to the option `NEVER` (for example, for a case where things “settle down” and the caller knows when that happens).

These changes also come with a refactoring of the class hierarchy for the implicit integrators in Chrono.
One outcome of that is that the logic for Jacobian evaluations and factorizations, step size control, convergence testing, and integrator behavior was moved to the ChTimestepperImplicit base class.
This means that any of the Chrono implicit integrators can leverage it (with the exception of the linearized and projected Euler schemes which have their own decisions about solving the non-linear system).
For now, only the HHT integrator uses this mechanism, with others (in particular implicit Euler) to follow.  

To further improve the overall performance of Chrono simulations that use an implicit integrator, we implemented logic to fine control the phases required for a matrix factorization for a sparse direct linear solver. 
In particular, a so-called `analyze` phase (including a call to Chrono's sparsity patter learner, as well as any other operations a particular solver may require) is performed only if a structural change in the problem matrix is detected (for example, upon addition or deletion of a physical item in the Chrono system).

## [Changed] Upgrade of 3rd-party dependencies

- Chrono now supports both Eigen3 version 5.0, as well as the older 3.* versions.
  <br>
  Priority is given to Eigen3 5.0, with fallback on Eigen3 3.3 or 3.4.
- Chrono::VSG now requires newer versions of the VSG libraries.
  <br>
  See the Chrono::VSG [installation instructions](https://api.projectchrono.org/module_vsg_installation.html).
- Ray-tracing sensor models in Chrono::Sensor now require OptiX 9.0 or 9.1 (and corresponding NVIDIA driver versions).
- Chrono::Cascade was updated to use OCCT versions 7.9.2 or 7.9.3
  <br>
  Older versions are **not** supported anymore.
- Chrono was also tested with the current latest Intel oneAPI release, version 2025.3 (for MKL support, as well as optional MPI).

## [Added] YAML parsers for Chrono models and simulations

A first set of YAML parsers were added to the Chrono::Parsers module to allow full specification of Chrono models and simulations through YAML specification files.

Currently, we provide support for:

- Rigid multibody systems with support for a limited set of joints.
- SPH-based FSI problems.
- Chrono::Vehicle models.
- Simulation settings for multibody dynamics and for SPH-based FSI problems.

See the Chrono::parsers [manual](https://api.projectchrono.org/manual_parsers.html) for more details, including schema of the YAML specification files.

## [Changed] Refactoring of Chrono::FSI and Chrono fluid solvers

The Chrono::FSI module was redesigned in order to:
- separate the interface between the multibody solver and a fluid solver; 
- redesign the Chrono SPH solver to seamlessly support different equations of motion (Navier-Stokes for fluid dynamics and continuous representation of granular dynamics);
- enhance accuracy, robustness, and performance of the Chrono::SPH solver;
- extend the Chrono::SPH FSI interface to improve its modeling, visualization, and post-processing capabilities.

Enabling the Chrono::FSI module, now creates the generic FSI interface library, which allows coupling Chrono rigid and flexible multibody systems to an arbitrary hydrodynamics solver.
Two separate FSI-aware fluid solver libraries can be built:
1. Chrono::FSI-SPH, which provides SPH capabilities for modeling incompressible Navier-Stokes fluid systems, as well as homogenized granular systems (CRM for deformable soil);
2. Chrono::FSI-TDPF, which provides a Time-Dependent Potential Flow fluid solver.

For details on the new code structure and the two fluid solvers, see the [documentation](https://api.projectchrono.org/manual_fsi.html) page.

## [Changed] Renamed data path functions in Chrono::Vehicle and Chrono::Synchrono

The functions that set and query the location of data files in Chrono::Vehicle and Chrono::Synchrono were renamed to follow the pattern of the core Chrono functions (`SetChronoDataPath`, `GetChronoDataPath`, and `GetChronoDataFile`):

| Old name                  | New name                            |
| :------------------------ | :---------------------------------- |
| `vehicle::SetDataPath`    | `vehicle::SetVehicleDataPath`       |
| `vehicle::GetDataPath`    | `vehicle::GetVehicleDataPath`       |
| `vehicle::GetDataFile`    | `vehicle::GetVehicleDataFile`       |
| `synchrono::SetDataPath`  | `synchrono::SetSynchronoDataPath`   |
| `synchrono::GetDataPath`  | `synchrono::GetSynchronoDataPath`   |
| `synchrono::GetDataFile`  | `synchrono::GetSynchronoDataFile`   |

The Python and C# wrappers use the new names; for example, `veh.SetDataPath` in older PyChrono scripts is now `veh.SetVehicleDataPath`.
Note that PyChrono sets the Chrono and Chrono::Vehicle data paths when the package is imported, so Python scripts need these functions only to look up data files (e.g., `veh.GetVehicleDataFile`) or to override the default location.

## [Added] Chrono::Peridynamics module

The new Chrono::Peridynamics module allows the simulation of meshless materials within the peridynamics approach. The peridynamics formulation is especially useful when simulating fractures in brittle materials. 

This initial release of the peridynamics module offers the following types of materials: 
- bond-based:
  - the ChMatterPeriBB material: computational efficient, elasticity but with fixed Poisson (0.25), supports fracturing. 
  - the ChMatterPeriBBimplicit material: as ChMatterPeriBB but more efficient for quasi static analysis.
- state-based:
  - the ChMatterPeriLinearElastic material: elasticity with generic Poisson, supports fracturing.
  
In the future more material models might be added, for instance the implicit version of ChMatterPeriLinearElastic, the correspondence material class, fluids, plasticity etc.  


## [Added] Chrono::VSG plugins for FSI and granular dynamics visualization

The Chrono::VSG run-time visualization system now supports "plugins" which can be used to add domain- or simulation-specific information to the visualization and/or the GUI. 

A custom visualization plugin must derive from `vsg3d::ChVisualSystemVSGPlugin` and implement any or all of the following virtual methods:
1. `OnAttach()` which allows the plugin to perform any operations when it is attached to a VSG visual system.
2. `OnInitialize()` which allows the plugin to perform any pre-initialization operations. This function is called before the initialization of the associated VSG visual system.
3. `OnBindAssets()` which allows the plugin to perform any pre-binding operations. This function is called during initialization of the associated VSG visual system, after the scene was created and before binding assets for the associated VSG visual system. A plugin can create and populate its own children in the VSG scene.
4. `OnRender()` which allows the plugin to perform any pre-rendering operations. This function is called before updating and rendering the associated VSG 

The Chrono::VSG plugin mechanism is used internally for Chrono::FSI-SPH particle and marker rendering, Chrono::FSI-TDPF wave surface rendering, and for Chrono::DEM granular material rendering.

For Chrono::FSI-SPH simulations, the custom VSG plugin:

- renders SPH particles, boundary BCE markers, and solid BCE markers.
- allows enabling/disabling rendering of any of the above.
- optionally renders the computational domain boundary and (for CRM only) any user-defined active boxes.
- displays the colormap used for color-coding SPH particles (if used). 

For Chrono::FSI-TDPF simulations, the custom VSG plugin:

- renders the water surface as a transparent mesh with user-specified color-coding.
- allows enabling/disabling rendering of the water surface.
- displays the colormap used for color-coding water surface (if used).

## [Added] Chrono::VSG features and capabilities

New features in the Chrono::VSG run-time visualization system now allow to:

- enable/disable rendering of physics items based on their type (bodies, links, FEA meshes, or spring-dampers).
- display labels with the name of bodies and links
- render the global frame, body reference and centroidal frames, as well as link frames; additionally the body center of mass can be marked with a camera-facing symbol.
- render collision and contact information, including the collision shapes (rendered with wireframe), as well as contact normals and forces.

New features in the Chrono::Vehicle custom VSG visualization allow to:

- enable/disable rendering of vehicle components at the sub-system level (e.g., chassis, suspension, steering, wheels for a wheeled vehicle).
- display tire-terrain information for handling tire models, including the contact patch frame and the normal tire-terrain force.

Chrono::VSG can now use a sky box or a sky dome. When using a sky dome, if the information is provided for the current sky texture, the texture is rotated so that the position of the light source (sun) in the sky texture matches the direction of the light and hence shadows (if enabled).

## [Changed] Refactoring of Chrono CMake build system

The Chrono CMake system was rewritten to use modern cmake. This streamlines the Chrono configuration process, provides consistency across the entire Chrono configuration and build, and eliminates changes to global CMake variables, thus allowing incorporating the Chrono repository into external projects (e.g., as a git submodule).

Some of the more important changes related to this refactoring are as follows:
- CUDA is a first class language.
- Checks for availability of features required by more than one Chrono module are performed at top-level; these include the check for Eigen3 (the only dependency of the core Chrono module), as well as tests for SIMD optimization level support, OpenMP and MPI availability, CUDA and Thrust support.
- Checks for availability of module-specific prerequisites are performed by each Chrono module separately (e.g., Vulkan and vsg libraries for the Chrono::VSG run-time visualization module).
- Availability of prerequisites is preferentially done through project configuration scripts; for dependencies that do not provide a cmake-based configuration system (e.g., Irrlicht), Chrono provides custom "Find" CMake scripts that make available the necessary CMake targets.

From the Chrono user perspective, the main implications of these changes are:
- Chrono-related CMake variables were renamed to have prefix `CH_` (e.g., `CH_ENABLE_MODULE_IRRLICHT` and `CH_USE_SIMD`); this helps grouping all Chrono (e.g., in `cmake-gui`) and disambiguate from similarly-named CMake variables introduced by dependency packages.
- CMake variables necessary to specify location of dependency packages were renamed for consistency and to follow common practice (e.g., `Eigen3_DIR`).
- The Chrono CMake project configuration script (used to find a build or install version of Chrono when configuring an external project) was rewritten to be more robust and allow a relocatable Chrono package; among other things, the new `chrono configuration script will (i) identify all explicit and implicit Chrono module inter-dependencies; and (ii) default to using the dependency package locations specified during build while allowing their redefinition. 

For Windows users, note that the new Chrono CMake system will no longer copy _any_ dependency DLLs to the build directory. Instead, it is the user's responsibility to ensure these DLLs are discoverable at run-time (either by manually copying them next to the binaries or else by editing the PATH environment variable).

## [Added] Support for modeling components with internal dynamics (DAE)

The new base class `ChExternalDynamicsDAE` allows modeling and inclusion in a Chrono system of a physics item that carries its own dynamics, described as a set of 2nd order, index-3 Differential Algebraic Equations (DAE). The states and constraints of such components are appended to those of the containing system and are integrated simultaneously with the system's equations of motion. These states can be accessed and used coupled with other components.

The general form of the initial value DAE problem is:
```math
\begin{array}{l} 
M\ddot y + C_y^T \lambda = F(t,y,\dot y)\\
C(t,y) = 0
\end{array}
```
with
```math
\begin{array}{l}
y_0 = y(t_0)\\
\dot y_0 = \dot y(t_0)
\end{array}
```

A user-provided modeling element inherits from `ChExternalDynamicsDAE` and defines the DAE initial value problem by implementing, at a minimum, the functions `SetInitialConditions` (to provide the DAE initial conditions), `CalculateMassMatrix` (to provide the DAE mass matrix $M$), `CalculateForce` (to provide the generalized force vector $F$), `CalculateConstraintViolation` (to provide the vector of constraint violations $C$), and `CalculateConstraintJacobian` (to provide the constraint Jacobian $C_y$). Optionally, for stiff DAE systems, a derived class may also implement `CalculateForceJacobian` to provide the Jacobian of the generalized force with respect to the DAE states and state derivatives and, if the system is rheonomous, the function `CalculateConstraintDerivative` to provide the partial derivative with respect to time of the constrain violations. 
If needed and not provided, these derivatives are approximated using forward finite-differences.

This mechanism can be used to include external, black-box dynamics components into a Chrono simulation (e.g., controllers, actuators, ADAS vehicle components, etc.).

A simple illustration of using this new feature is provided in `demo_MBS_external_dynamics_DAE` for solving the equations of motion of a simple rigid pendulum in various forms.  For example, the full definition of the user-provided derived class for a 2D simple pendulum is:

```cpp
/// Simple 2D pendulum modeled as a DAE.
/// - 3 states: (x,y) and pendulum angle.
/// - 3 state derivatives.
/// - 2 constraints.
class Pendulum2D_DAE : public ChExternalDynamicsDAE {
  public:
    Pendulum2D_DAE(double L, double mass) : g(9.8), L(L), m(mass), I(mass * L * L / 3) {}

    virtual Pendulum2D_DAE* Clone() const override { return new Pendulum2D_DAE(*this); }

    virtual unsigned int GetNumStates() const override { return 3; }
    virtual unsigned int GetNumStateDerivatives() const override { return 3; }
    virtual unsigned int GetNumAlgebraicConstraints() const override { return 2; }

    virtual bool InExplicitForm() const override { return false; }
    virtual bool IsStiff() const override { return false; }

    virtual void SetInitialConditions(ChVectorDynamic<>& y0, ChVectorDynamic<>& yd0) override {
        y0(0) = L;  // x
        y0(1) = 0;  // y
        y0(2) = 0;  // theta

        yd0.setZero();
    }

    virtual void CalculateMassMatrix(ChMatrixDynamic<>& M) override {
        M.setZero();
        M(0, 0) = m;
        M(1, 1) = m;
        M(2, 2) = I;
    }

    virtual bool CalculateMassTimesVector(const ChVectorDynamic<>& v, ChVectorDynamic<>& Mv) override {
        Mv(0) = m * v(0);
        Mv(1) = m * v(1);
        Mv(2) = I * v(2);

        return true;
    }

    virtual void CalculateForce(double time,
                                const ChVectorDynamic<>& y,
                                const ChVectorDynamic<>& yd,
                                ChVectorDynamic<>& F) override {
        F(0) = 0;
        F(1) = -m * g;
        F(2) = 0;
    }

    virtual void CalculateConstraintViolation(double time, const ChVectorDynamic<>& y, ChVectorDynamic<>& c) override {
        c(0) = y(0) - L * std::cos(y(2));  // x = L * cos(theta)
        c(1) = y(1) - L * std::sin(y(2));  // y = L * sin(theta)
    }

    virtual void CalculateConstraintJacobian(double time,
                                             const ChVectorDynamic<>& y,
                                             const ChVectorDynamic<>& c,
                                             ChMatrixDynamic<>& J) override {
        J(0, 0) = 1;
        J(0, 1) = 0;
        J(0, 2) = L * std::sin(y(2));

        J(1, 0) = 0;
        J(1, 1) = 1;
        J(1, 2) = -L * std::cos(y(2));
    }

  private:
    double g;  // gravitational acceleration
    double L;  // pendulum half-length
    double m;  // pendulum mass
    double I;  // pendulum moment of inertia
};
```
Note: for consistency, the previous `ChExternalDynamics` was renamed to `ChExternalDynamicsODE`.

## [Changed] Eigensolvers refactoring

All Chrono eigensolvers share some common features:
- solve *generalized* eigenvalue problems i.e. `A*v = lambda*B*v`
- are iterative and based on shift-and-invert methods
- deal with real-valued matrices, but may have complex shifts and/or eigenpairs

but they differ depending if the `A` and `B` matrices are *symmetric* (`ChSym____`) or not (`ChUnsym____`).

The name pattern is now changed to `Ch[Sym|Unsym]GenEigenvalueSolver` to clarify this difference.

These eigenvalue solvers are meant to deal directly with *matrices*, not with Chrono `ChSystem`s nor with `ChAssembly`s. This is indeed a task for `ChModalSolver` classes.

The modal solvers are split into undamped and damped versions but, while the undamped case can generate either symmetric or unsymmetric problems, the damped case matrices are always unsymmetric. Because of this, different modal solvers may be equipped with different eigensolvers.

Further details are explained in the documentation.

## [Fixed] Miscellaneous fixes 

- The pressure angle "alpha" in ChLinkLockGear was tilted in the opposite direction for external gears, but it was correct in the case of internal gears. Now it is correct for both cases. Also a unit test has been added.

## [Removed] Obsoleted modules and features

The following Chrono modules and features were obsoleted:

- Chrono::Distributed (MPI-based, domain decomposition for granular simulations using Chrono::Multicore).
- Chrono::Pardiso (Pardiso direct sparse linear solver based on the Pardiso code from https://www.pardiso-project.org/). <br>
  Note: Chrono::PardisoMKL is still available.
- Chrono::OpenGL (simple OpenGL run-time visualization). <br>
  Note: use Chrono::VSG for comparable performance and significantly richer set of features.
- MPM solver in Chrono::Multicore.
- Custom optimization solvers from the core Chrono module.
- SPH support in core Chrono module.

# Release 9.0.1 (2024-07-03)

## [Fixed] Bug fixes in FSI solver 

- Use different formulas for computing BCE marker forces for the explicit and implicit SPH solvers (intermediate vector represents particle accelerations in the explicit solver, but represents particle forces in the implicit solvers).
- Fix GridSampler to generate points fully covering the specified sampling domain.
- Fix Chrono::FSI demos related to solid inertia properties, collision shapes, and BCE marker generation.
- Add missing velocity setting for FSI particle visualization.

## [Fixed] Miscellaneous bug fixes

- Add checks for CUDA and Thrust versions at configuration time (latest supported versions are CUDA 12.3.2 and Thrust 2.2.0). Disable Chrono::Multicore and GPU-based Chrono modules for newer versions.
- Fix calculation of relative position, velocity, and acceleration for `ChLinkMate`.
- Fix calculation of relative frames on connected bodies for `ChLinkDistance`.
- Implement tolerance-based stopping criteria for the Barzilai-Borwein solver.
- Fix bug in inflating the axis-aligned bounding box for a `ChGeometry` object.
- Fix bug in `ChTimer::GetTimeMilliseconds` which was previously reporting the elapsed time in microseconds.

# Release 9.0.0 (2024-05-20)

## [Changed] Default number of threads

The default values for the number of OpenMP threads used in various parts of Chrono were changed to be always 1.
The user is responsible to adjust these settings to values that are appropriate to their problem and hardware.

This affects OpenMP settings for the Chrono system and the PardisoMKL direct sparse linear solver.  
- the function `ChSystem::SetNumThreads` controls the following values:
  + *num_threads_chrono*: number of OpenMP threads used in FEA (for parallel evaluation of internal forces and their Jacobians) and in the SCM deformable terrain (for parallel ray casting).
  + *num_threads_collision*: number of OpenMP threads used by the collision detection algorithms (Bullet or Multicore).
  + *num_threads_eigen*: number of threads used in the Eigen sparse direct solvers (SparseLU and SparseQR) and a few linear algebra operations. Note that Eigen enables multi-threaded execution only under certain conditions (consult the Eigen documentation).

- the constructor for `ChSolverPardisoMKL` takes as an argument the number of OpenMP threads passed to MKL (default: 1) and used during the setup and solve phases.

## [Changed] Refactoring of class and function names

For consistency and uniformity, many classes and functions were renamed, modified, or even obsoleted.
Note that this represents a major public API change and we expect most user code will need to be updated to reflect these changes.

The main changes are collected in the following tables. These can serve as a "dictionary" for converting existing user codes to the new Chrono API.
Please make sure to also read the notes at the end of this log entry where we provide more details on changes that went beyond simple class or function renaming.

**Header files**

| File                                | Action                                    |
| :---------------------------------- | :---------------------------------------- |
| ChBitmaskEnums.h                    | remove                                    |
| ChController.h                      | rename: ChControllers.h                   |
| ChDistribution.h                    | rename: ChRandom.h                        |
| ChException.h                       | remove                                    |
| ChFunction_Const.h                  | rename: ChFunctionConst.h                 |
| ChFunction_BSpline.h                | rename: ChFunctionBSpline.h               |
| ChFunction_ConstAcc.h               | rename: ChFunctionConstAcc.h              |
| ChFunction_DoubleS.h                | rename: ChFunctionConstJerk.h             |
| ChFunction_Cycloidal.h              | rename: ChFunctionCycloidal.h             |
| ChFunction_Derive.h                 | rename: ChFunctionDerivative.h            |
| ChFunction_Fillet3.h                | rename: ChFunctionFillet3.h               |
| ChFunction_Integrate.h              | rename: ChFunctionIntegral.h              |
| ChFunction_Lambda.h                 | rename: ChFunctionLambda.h                |
| ChFunction_Mirror.h                 | rename: ChFunctionMirror.h                |
| ChFunction_Mocap.h                  | remove                                    |
| ChFunction_Noise.h                  | remove                                    |
| ChFunction_Operation.h              | rename: ChFunctionOperator.h              |
| ChFunction_Oscilloscope.h           | remove                                    |
| ChFunction_Poly345.h                | rename: ChFunctionPoly345.h               |
| ChFunction_Poly.h                   | rename: ChFunctionPoly.h                  |
| ChFunction_Ramp.h                   | rename: ChFunctionRamp.h                  |
| ChFunction_Recorder.h               | rename: ChFunctionInterp.h                |
| ChFunction_Repeat.h                 | rename: ChFunctionRepeat.h                |
| ChFunction_Sequence.h               | rename: ChFunctionSequence.h              |
| ChFunction_Sigma.h                  | rename: ChFunctionPoly23.h                |
| ChFunction_Sine.h                   | rename: ChFunctionSine.h                  |
| ChFunction_Setpoint.h               | rename: ChFunctionSetpoint.h              |
| ChFunctionPosition_line.h           | rename: ChFunctionPositionLine.h          |
| ChFunctionPosition_setpoint.h       | rename: ChFunctionPositionSetpoint.h      |
| ChFunctionPosition_XYZfunctions.h   | rename: ChFunctionPositionXYZFunctions.h  |
| ChFunctionRotation_ABCfunctions.h   | rename: ChFunctionRotationABCFunctions.h  |
| ChFunctionRotation_axis.h           | rename: ChFunctionRotationAxis.h          |
| ChFunctionRotation_setpoint.h       | rename: ChFunctionRotationSetpoint.h      |
| ChFunctionRotation_spline.h         | rename: ChFunctionRotationBSpline.h       |
| ChFunctionRotation_SQUAD.h          | rename: ChFunctionRotationSQUAD.h         |
| ChFx.h                              | remove                                    |
| ChKblock.h                          | remove                                    |
| ChKblockGeneric.h                   | rename: ChKRMBlock.h                      |
| ChLimit.h                           | rename: ChLinkLimit.h                     |
| ChLineBspline.h                     | rename: ChLineBSpline.h                   |
| ChLinkBeamIGAslider.h               | rename: ChLinkBeamIGAFrame.h              |
| ChLinkBrake.h                       | rename: ChLinkLockBrake.h                 |
| ChLinkClearance.h                   | rename: ChLinkLockClearance.h             |
| ChLinkDirFrame.h                    | rename: ChLinkNodeSlopeFrame.h            |
| ChLinkGear.h                        | rename: ChLinkLockGear.h                  |
| ChLinkLinActuator.h                 | rename: ChLinkLockLinActuator.h           |
| ChLinkPointFrame.h                  | rename: ChLinkNodeFrame.h                 |
| ChLinkPointPoint.h                  | rename: ChLinkNodeNode.h                  |
| ChLinkPointSpline.h                 | rename: ChLinkLockPointSpline.h           |
| ChLinkPointTriface.h                | rename: ChLinkNodeFace.h                  |
| ChLinkPulley.h                      | rename: ChLinkLockPulley.h                |
| ChLinkRackpinion.h                  | remove: merged into ChLinkMate.h          |
| ChLinkScrew.h                       | rename: ChLinkLockScrew.h                 |
| ChLinkTrajectory.h                  | rename: ChLinkLockTrajectory.h            |
| ChLists.h                           | remove                                    |
| ChLoadsXYZnode.h                    | rename: ChLoadsNodeXYZ.h                  |
| ChLoadsZYZROTnode.h                 | rename: ChLoadsNodeXYZRot.h               |
| ChLog.h                             | remove                                    |
| ChMaterialSurface.h                 | rename: ChContactMaterial.h               |
| ChMaterialSurfaceNSC.h              | rename: ChContactMaterialNSC.h            |
| ChMaterialSurfaceSMC.h              | rename: ChContactMaterialSMC.h            |
| ChMath.h                            | remove                                    |
| ChMathematics.h                     | remove and replace with:                  |
|                                     |         ChConstants.h                     |
|                                     |         ChUtils.h                         |
| ChShaftsBody.h                      | rename: ChShaftBodyConstraint.h           |
| ChShaftsMotorAngle.h                | rename: ChShaftsMotorPosition.h           |
| ChShaftsMotorTorque.h               | rename: ChShaftsMotorLoad.h               |
| ChSolvmin.h                         | remove                                    |
| ChStream.h                          | remove                                    |
| ChUpdateFlags.h                     | remove                                    |
| ChVector.h                          | rename: ChVector3.h                       |


**Classes and functions**

The following table summarizes all changes in class and member function names.
The table is sorted in alphabetical order of the old class name (in the 1st column) and then in alphabetical order of the old member function name (in the 2nd column).
The 3rd column specifies the action taken on that class or function: remove (indicating obsoleted functionality) or renamed (in which case the new class or function name is provided).
In some instances, the reader is directed to the "Notes" section for more details.

| Class                             | Function                      | Action                                           |
| :-------------------------------- | :--------------------------   | :----------------------------------------------- |
| -                                 | make_ChFunctionLambda         | remove                                           |
| -                                 | make_shared_ChFunctionLambda  | remove                                           |
| -                                 | ChAtan2                       | remove                                           |
| -                                 | ChClamp                       | relocate to utils/ChUtils.h                      |
| -                                 | ChClampValue                  | relocate to utils/ChUtils.h                      |
| -                                 | ChGetRandomSeed               | remove                                           |
| -                                 | ChMax                         | remove                                           |
| -                                 | ChMin                         | remove                                           |
| -                                 | ChPeriodicPar                 | remove                                           |
|                                   | ChRandom                      | replace with: ChRandom::Get                      |
| -                                 | ChSetRandomSeed               | replace with: ChRandom::SetSeed                  |
| -                                 | ChSignum                      | relocate to utils/ChUtils.h                      |
| -                                 | ChSineStep                    | implemented in ChFunctionSineStep                |
| -                                 | GetUniqueIntID                | remove                                           |
| -                                 | GetLog                        | remove                                           |
| -                                 | SetFirstIntID                 | remove                                           |
| -                                 | SetLog                        | remove                                           |
| -                                 | SetLogDefault                 | remove                                           |
| -                                 | StreamInDenseMAtlabFormat     | remove                                           |
| -                                 | StreamOutDenseMatlabFormat    | rename: ChStreamOut                              |
| -                                 | StreamOutSparseMatlabFormat   | rename: ChStreamOut (0- or 1- indexed option)    |
| -                                 | XdirToDxDyDz                  | remove                                           |
| ChAbsorbed_Power_Vertical         |                               | rename: ChAbsorbedPowerVertical                  |
| ChAparticle                       |                               | rename: ChParticle                               |
| ChArchiveFmu                      |                               | rename: ChOutputFMU                              |
| ChArchiveAsciiDump                |                               | rename: ChOutputASCII                            |
| ChArchiveExplorer                 |                               | rename: ChObjectExplorer                         |
| ChAssembly                        |                               |                                                  |
|                                   | Get_bodylist                  | rename: GetBodies                                |
|                                   | Get_linklist                  | rename: GetLinks                                 |
|                                   | Get_meshlist                  | rename: GetMeshes                                |
|                                   | Get_otherphysicslist          | rename: GetShafts                                |
|                                   | Get_shaftslist                | rename: GetOtherPhysicsItems                     |
|                                   | GetForceList                  | rename: GetForces                                |
|                                   | GetMarkerList                 | rename: GetMarkers                               |
|                                   | GetNbodies                    | rename: GetNumBodiesActive                       |
|                                   | GetNbodiesFixed               | rename: GetNumBodiesFixed                        |
|                                   | GetNbodiesSleeping            | rename: GetNumBodiesSleeping                     |
|                                   | GetNbodiesTotal               | rename: GetNumBodies                             |
|                                   | GetNcontacts                  | rename: GetNumContacts                           |
|                                   | GetNcoords                    | rename: GetNumCoordsPosLevel                     |
|                                   | GetNcoords_w                  | rename: GetNumCoordsVelLevel                     |
|                                   | GetNdoc                       | remove: no constraints at position level         |
|                                   | GetNdoc_w                     | rename: GetNumConstraints                        |
|                                   | GetNdoc_w_C                   | rename: GetNumConstraintsBilateral               |
|                                   | GetNdoc_w_D                   | rename: GetNumConstraintsUnilateral              |
|                                   | GetNdof                       | remove: it was a rough estimate                  |
|                                   | GetNlinks                     | rename: GetNumLinksActive                        |
|                                   | GetNmeshes                    | rename: GetNumMeshes                             |
|                                   | GetNphysicsItems              | rename: GetNumOtherPhysicsItemsActive            |
|                                   | GetNshafts                    | rename: GetNumShafts                             |
|                                   | GetNshaftsFixed               | rename: GetNumShaftsFixed                        |
|                                   | GetNshaftsSleeping            | rename: GetNumShaftsSleeping                     |
|                                   | GetNshaftsTotal               | rename: GetNumShaftsTotal                        |
|                                   | GetNsysvars                   | remove                                           |
|                                   | GetNsysvars_w                 | remove                                           |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
| ChAssemblyAnalysis                |                               |                                                  |
|                                   | get_L                         | rename: GetLagrangeMultipliers                   |
|                                   | get_X                         | rename: GetStatePos                              |
|                                   | get_V                         | rename: GetStateVel                              |
|                                   | get_A                         | rename: GetStateAcc                              |
| ChBasisToolsBspline               |                               | rename: ChBasisToolsBSpline                      |
| ChBasisToolsBsplineSurfaces       |                               | rename: ChBasisToolsBSplineSurfaces              |
| ChBeamSectionCable                |                               |                                                  |
|                                   | GetBeamRayleighDamping        | rename: GetRayleighDamping                       |
|                                   | GetI                          | rename: GetInertia                               |
|                                   | SetBeamRayleighDamping        | rename: SetRayleighDamping                       |
|                                   | SetI                          | rename: SetInertia                               |
| ChBeamSectionEuler                |                               |                                                  |
|                                   | GetBeamRayleighDampingAlpha   | rename: GetRayleighDampingAlpha                  |
|                                   | GetBeamRayleighDampingBeta    | rename: GetRayleighDampingBeta                   |
|                                   | SetBeamRayleighDampingAlpha   | rename: SetRayleighDampingAlpha                  |
|                                   | SetBeamRayleighDampingBeta    | rename: SetRayleighDampingBeta                   |
| ChBeamSectionEulerAdvancedGeneric |                               |                                                  |
|                                   | SetXtorsionRigidity           | rename: SetTorsionRigidityX                      |
|                                   | SetYbendingRigidity           | rename: SetBendingRigidityY                      |
|                                   | SetZbendingRigidity           | rename: SetBendingRigidityZ                      |
| ChBeamSectionEulerSimple          |                               |                                                  |
|                                   | GetGshearModulus              | rename: GetShearModulus                          |
|                                   | GetXtorsionRigidity           | rename: GetTorsionRigidityX                      |
|                                   | GetYbendingRigidity           | rename: GetBendingRigidityY                      |
|                                   | GetZbendingRigidity           | rename: GetBendingRigidityZ                      |
|                                   | SetGshearModulus              | rename: SetShearModulus                          |
|                                   | SetGwithPoissonRatio          | rename: SetShearModulusFromPoisson               |
| ChBeamSectionShape                |                               |                                                  |
|                                   | GetNofLines                   | rename: GetNumLines                              |
|                                   | GetNofPoints                  | rename: GetNumPoints                             |
| ChBeamSectionTimoshenkoAdvancedGeneric  |                         |                                                  |
|                                   | GetYshearRigidity             | rename: GetShearRigidityY                        |
|                                   | GetZshearRigidity             | rename: GetShearRigidityZ                        |
|                                   | SetYshearRigidity             | rename: SetShearRigidityY                        |
|                                   | SetZshearRigidity             | rename: SetShearRigidityZ                        |
| ChBezierCurve                     |                               |                                                  |
|                                   | calcClosestPoint              | rename: CalcClosestPoint                         |
|                                   | eval                          | rename: Eval                                     |
|                                   | evalD                         | rename: EvalDer                                  |
|                                   | evalDD                        | rename: EvalDer2                                 |
|                                   | getNumPoints                  | rename: GetNumPoints                             |
|                                   | getNumSegments                | rename: GetNumSegments                           |
|                                   | getPoint                      | rename: GetPoint                                 |
|                                   | getPoints                     | rename: GetPoints                                |
|                                   | read                          | rename: Read                                     |
|                                   | reset                         | rename: Reset                                    |
|                                   | write                         | rename: Write                                    |
| ChBinaryArchive                   |                               | remove                                           |
| ChBody                            |                               |                                                  |
|                                   | Accumulate_force              | rename: AccumulateForce                          |
|                                   | Accumulate_torque             | rename: AccumulateTorque                         |
|                                   | Dir_Body2World                | remove                                           |
|                                   | Dir_World2Body                | remove                                           |
|                                   | Empty_forces_accumulators     | rename: EmptyAccumulators                        |
|                                   | Get_accumulated_force         | rename: GetAccumulatedForce                      |
|                                   | Get_accumulated_torque        | rename: GetAccumulatedTorque                     |
|                                   | GetBodyFixed                  | rename: IsFixed                                  |
|                                   | GetCollide                    | rename: IsCollisionEnabled                       |
|                                   | GetFrame_COG_to_abs           | rename: GetFrameCOMToAbs                         |
|                                   | GetGid                        | remove                                           |
|                                   | GetId                         | rename: GetIndex (internal use only)             |
|                                   | GetMaxSpeed                   | rename: GetMaxLinVel                             |
|                                   | GetMaxWvel                    | rename: GetMaxAngVel                             |
|                                   | GetSleeping                   | rename: IsSleeping                               |
|                                   | GetSleepMinSpeed              | rename: GetSleepMinLinVel                        |
|                                   | GetSleepMinWvel               | rename: GetSleepMinAngVel                        |
|                                   | GetUseSleeping                | rename: IsSleepingAllowed                        |
|                                   | Point_Body2World              | remove                                           |
|                                   | Point_World2Body              | remove                                           |
|                                   | RelPoint_AbsAcc               | remove                                           |
|                                   | RelPoint_AbsSpeed             | remove                                           |
|                                   | SetBodyFixed                  | rename: SetFixed                                 |
|                                   | SetCollide                    | rename: EnableCollision                          |
|                                   | SetGid                        | remove                                           |
|                                   | SetId                         | remove                                           |
|                                   | SetMaxSpeed                   | rename: SetMaxLinVel                             |
|                                   | SetMaxWvel                    | rename: SetMaxAngVel                             |
|                                   | SetNoGyroTorque               | rename: SetUseGyroTorque                         |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
|                                   | SetSleepMinSpeed              | rename: SetSleepMinLinVel                        |
|                                   | SetSleepMinWvel               | rename: SetSleepMinAngVel                        |
|                                   | SetUseSleeping                | rename: SetSleepingAllowed                       |
| ChBodyAuxRef                      |                               |                                                  |
|                                   | GetFrame_COG_to_REF           | rename: GetFrameCOMToRef                         |
|                                   | GetFrame_REF_to_abs           | rename: GetFrameRefToAbs                         |
|                                   | GetFrame_REF_to_COG           | rename: GetFrameRefToCOM                         |
|                                   | SetFrame_COG_to_REF           | rename: SetFrameCOMToRef                         |
|                                   | SetFrame_REF_to_abs           | rename: SetFrameRefToAbs                         |
|                                   | SetFrame_REF_to_COG           | rename: SetFrameRefToCOM                         |
| ChBodyFrame                       |                               |                                                  |
|                                   | To_abs_forcetorque            | remove                                           |
|                                   |                               | added: AppliedForceLocalToWrenchParent           |
|                                   |                               | added: AppliedForceParentToWrenchParent          |
| ChButterworth_Highpass            |                               | rename: ChButterworthHighpass                    |
| ChButterworth_Lowpass             |                               | rename: ChButterworthLowpass                     |
| ChCollisionModel                  |                               |                                                  |
|                                   | GetFamilyMaskDoesCollisionWithFamily | rename: CollidesWith                      |
|                                   | GetShape                      | rename: GetShapeInstance                         |
|                                   | GetShapes                     | rename: GetShapeInstances                        |
|                                   | SetFamilyMaskDoCollisionWithFamily   | rename: AllowCollisionsWith               | 
|                                   | SetFamilyMaskNoCollisionWithFamily   | rename: DisallowCollisionsWith            |
| ChConstraint                      |                               |                                                  |
|                                   | Build_Cq                      | rename: PasteJacobianInto                        |
|                                   | Build_CqT                     | rename: PasteJacobianTransposedInto              |
|                                   | Compute_c_i                   | rename: ComputeResidual                          |
|                                   | Compute_Cq_q                  | rename: ComputeJacobianTimesState                |
|                                   | Get_b_i                       | rename: GetRightHandSide                         |
|                                   | Get_c_i                       | rename: GetResidual                              |
|                                   | Get_cfm_i                     | rename: GetComplianceTerm                        |
|                                   | Get_g_i                       | rename: GetSchurComplement                       |
|                                   | Get_l_i                       | rename: GetLagrangeMultiplier                    |
|                                   | Set_b_i                       | rename: SetRightHandSide                         |
|                                   | Set_c_i                       | rename: SetResidual                              |
|                                   | Set_cfm_i                     | rename: SetComplianceTerm                        |
|                                   | Set_g_i                       | rename: SetSchurComplement                       |
|                                   | Set_l_i                       | rename: SetLagrangeMultiplier                    |
|                                   | Increment_q                   | rename: IncrementState                           |
|                                   | MultiplyAndAdd                | rename: AddJacobianTimesVectorInto               |
|                                   | MultiplyTandAdd               | rename: AddJacobianTransposedTimesScalarInto     |
| ChContactable                     |                               |                                                  |
|                                   | ContactableGet_ndof_x         | rename: GetContactableNumCoordsPosLevel          |
|                                   | ContactableGet_ndof_w         | rename: GetContactableNumCoordsVelLevel          |
|                                   | ContactableGetStateBlock_x    | rename: ContactableGetStateBlockPosLevel         |
|                                   | ContactableGetStateBlock_w    | rename: ContactableGetStateBlockVelLevel         |
|                                   | GetCsysForCollisionModel      | rename: GetCollisionModelFrame                   |
| ChContactNodeXYZROT               |                               | rename: ChContactNodeXYZRot                      |
| ChContactNodeXYZROTsphere         |                               | rename: ChContactNodeXYZRotSphere                |
| ChContactSurfaceMesh              |                               |                                                  |
|                                   | GetTriangleList               | rename: GetTrianglesXYZ                          |
|                                   | GetTriangleListRot            | rename: GetTrianglesXYZROT                       |
| ChContactSurfaceNodeCloud         |                               |                                                  |
|                                   | GetNnodesRot                  | rename: GetNumNodesRot                           |
|                                   | GetNodeList                   | rename: GetNodes                                 |
|                                   | GetNodeListRot                | rename: GetNodesRot                              |
| ChContactTriangleXYZROT           |                               | rename: ChContactTriangleXYZRot                  |
|                                   | GetTrianglesXYZROT            | rename: GetTrianglesXYZRot                       |
| ChContinuumElastic                |                               |                                                  |
|                                   | Get_BulkModulus               | rename: GetBulkModulus                           |
|                                   | Get_density                   | rename: GetDensity                               |
|                                   | Get_E                         | rename: GetYoungModulus                          |
|                                   | Get_G                         | rename: GetShearModulus                          |
|                                   | Get_l                         | rename: GetLameFirstParam                        |
|                                   | Get_StressStrainMatrix        | rename: GetStressStrainMatrix                    |
|                                   | Get_RayleighDampingK          | rename: GetRayleighDampingBeta                   |
|                                   | Get_RayleighDampingM          | rename: GetRayleighDampingAlpha                  |
|                                   | Get_WaveModulus               | rename: GetPWaveModulus                          |
|                                   | Get_v                         | rename: GetPoissonRatio                          |
|                                   | Set_density                   | rename: SetDensity                               |
|                                   | Set_E                         | rename: SetYoungModulus                          |
|                                   | Set_G                         | rename: SetShearModulus                          |
|                                   | Set_RayleighDampingK          | rename: SetRayleighDampingBeta                   |
|                                   | Set_RayleighDampingM          | rename: SetRayleighDampingAlpha                  |
|                                   | Set_v                         | rename: SetPoissonRatio                          |
| ChContinuumDruckerPrager          |                               |                                                  |
|                                   | Get_alpha                     | rename: GetInternalFriction                      |
|                                   | Get_dilatancy                 | rename: GetDilatancy                             |
|                                   | Get_hardening_limit           | rename: GetHardeningLimit                        |
|                                   | Get_hardening_speed           | rename: GetHardeningSpeed                        |
|                                   | Set_alpha                     | rename: SetInternalFriction                      |
|                                   | Set_dilatancy                 | rename: SetDilatancy                             |
|                                   | Set_from_MohrCoulomb          | rename: SetFromMohrCoulomb                       |
|                                   | Set_hardening_limit           | rename: SetHardeningLimit                        |
|                                   | Set_hardening_speed           | rename: SetHardeningSpeed                        |
| ChContinuumElastoplastic          |                               |                                                  |
|                                   | ComputeYeldFunction           | rename: ComputeYieldFunction                     |
|                                   | Get_flow_rate                 | rename: GetPlasticFlowRate                       |
|                                   | Set_flow_rate                 | rename: SetPlasticFlowRate                       |
| ChContinuumElectrostatics         |                               |                                                  |
|                                   | Get_PermittivityEmatrix       | rename: GetPermittivityMatrix                    |
| ChContinuumMaterial               |                               |                                                  |
|                                   | Get_density                   | rename: GetDensity                               |
|                                   | Set_density                   | rename: SetDensity                               |
| ChContinuumPlasticVonMises        |                               |                                                  |
|                                   | Get_elastic_yeld              | rename: GetElasticYield                          |
|                                   | Get_plastic_yeld              | rename: GetPlasticYield                          |
|                                   | Set_elastic_yeld              | rename: SetElasticYield                          |
|                                   | Set_plastic_yeld              | rename: SetPlasticYield                          |
| ChContinuumPoisson3D              |                               |                                                  |
|                                   | Get_ConstitutiveMatrix        | rename: GetConstitutiveMatrix                    |
| ChContinuumThermal                |                               |                                                  |
|                                   | GetThermalConductivityK       | rename: GetThermalConductivity                   |
|                                   | GetMassSpecificHeatCapacity   | rename: GetSpecificHeatCapacity                  |
|                                   | Get_ThermalKmatrix            | rename: GetConductivityMatrix                    |
|                                   | SetThermalConductivityK       | rename: SetThermalConductivity                   |
|                                   | SetMassSpecificHeatCapacity   | rename: SetSpecificHeatCapacity                  |
| ChControllerPID                   |                               |                                                  |
|                                   | Get_Out                       | rename: GetOutput                                |
|                                   | Get_Pcomp                     | remove                                           |
|                                   | Get_Icomp                     | remove                                           |
|                                   | Get_Dcomp                     | remove                                           |
|                                   | Get_In_int                    | remove                                           |
|                                   | Get_In_dt                     | remove                                           |
|                                   | Get_In                        | remove                                           |
| ChElasticityCosseratAdvancedGenericFPM |                          |                                                  |
|                                   | GetEMatrix                    | rename: GetStiffnessMatrix                       |
|                                   | SetEMatrix                    | rename: SetStiffnessMatrix                       |
|                                   | UpdateEMatrix                 | rename: UpdateStiffnessMatrix                    |
| ChElasticityKirchhoffIsothropic   |                               |                                                  |
|                                   | Get_nu                        | rename: GetPoissonRatio                          |
| ChElasticityKirchhoffOrthotropic  |                               |                                                  |
|                                   | Get_E_x                       | rename: GetYoungModulusX                         |
|                                   | Get_E_y                       | rename: GetYoungModulusY                         |
|                                   | Get_G_xy                      | rename: GetShearModulusXY                        |
|                                   | Get_nu_xy                     | rename: GetPoissonRatioXY                        |
|                                   | Get_nu_yx                     | rename: GetPoissonRatioYX                        |
| ChElasticityReissnerIsothropic    |                               |                                                  |
|                                   | Get_alpha                     | rename: GetShearFactor                           |
|                                   | Get_beta                      | rename: GetTorqueFactor                          |
| ChElasticityReissnerOrthotropic   |                               |                                                  |
|                                   | Get_G_xz                      | rename: GetShearModulusXZ                        |
|                                   | Get_G_yz                      | rename: GetShearModulusYZ                        |
| ChElementBar                      |                               |                                                  |
|                                   | GetBarArea                    | rename: GetArea                                  |
|                                   | GetBarDensity                 | rename: GetDensity                               |
|                                   | GetBarRayleighDamping         | rename: GetRayleighDamping                       |
|                                   | GetBarYoungModulus            | rename: GetYoungModulus                          |
|                                   | SetBarArea                    | rename: SetArea                                  |
|                                   | SetBarDensity                 | rename: SetDensity                               |
|                                   | SetBarRayleighDamping         | rename: SetRayleighDamping                       |
|                                   | SetBarYoungModulus            | rename: SetYoungModulus                          |
| ChElementBase                     |                               |                                                  |
|                                   | GetNdofs                      | rename: GetNumCoordsPosLevel                     |
|                                   | GetNdofs_active               | rename: GetNumCoordsPosLevelActive               |
|                                   | GetNodeN                      | rename: GetNode                                  |
|                                   | GetNodeNdofs                  | rename: GetNodeNumCoordsPosLevel                 |
|                                   | GetNodeNdofs_active           | rename: GetNodeNumCoordsPosLevelActive           |
|                                   | GetNnodes                     | rename: GetNumNodes                              |
|                                   | InjectKRMmatrices             | rename: InjectKRMMatrices                        |
|                                   | KRMmatricesLoad               | rename: LoadKRMMatrices                          |
| ChElementBeamEuler                |                               |                                                  |
|                                   | GetField_dt                   | rename: GetFieldDt                               |
|                                   | GetField_dtdt                 | rename: GetFieldDt2                              |
| ChElementShellANCF                |                               |                                                  |
|                                   | Get_rho                       | rename: GetDensity                               |
| ChElementShellBST                 |                               |                                                  |
|                                   | Get_theta                     | rename: GetFiberAngle                            |
|                                   | Get_thickness                 | rename: GetThickness                             |
|                                   | GetNodeNeighbourN             | rename: GetNodeNeighbour                         |
|                                   | GetNodeTriangleN              | rename: GetNodeMainTriangle                      |
| ChElementSpring                   |                               |                                                  |
|                                   | GetDamperR                    | rename: GetDampingCoefficient                    |
|                                   | GetSpringK                    | rename: GetSpringCoefficient                     |
|                                   | SetDamperR                    | rename: SetDampingCoefficient                    |
|                                   | SetSpringK                    | rename: SetSpringCoefficient                     |
| ChException                       |                               | remove                                           |
| ChFrame                           |                               |                                                  |
|                                   | GetA                          | rename: GetRotMat                                |
|                                   | GetCoord                      | rename: GetCoordsys                              |
|                                   | operator%=                    | remove                                           |
|                                   | SetCoord                      | rename: SetCoordsys                              |
|                                   | TransformLocalToParent        | see Notes                                        |
|                                   | TransformParentToLocal        | see Notes                                        |
| ChFrameMoving                     |                               |                                                  |
|                                   | Compute_Adt                   | rename: ComputeRotMatDt                          |
|                                   | Compute_Adtdt                 | rename: ComputeRotMatDt2                         |
|                                   | GetA_dt                       | rename: GetRotMatDt                              |
|                                   | GetA_dtdt                     | rename: GetRotMatDt2                             |
|                                   | GetCoord_dt                   | rename: GetCoordsysDt                            |
|                                   | GetCoord_dtdt                 | rename: GetCoordsysDt2                           |
|                                   | GetPos_dt                     | rename: GetPosDt                                 |
|                                   |                               | added: GetLinVel                                 |
|                                   | GetPos_dtdt                   | rename: GetPosDt2                                |
|                                   |                               | added: GetLinAcc                                 |
|                                   | GetRot_dt                     | rename: GetRotDt                                 |
|                                   | GetRot_dtdt                   | rename: GetRotDt2                                |
|                                   | GetWacc_loc                   | rename: GetAngAccLocal                           |
|                                   | GetWacc_par                   | rename: GetAngAccParent                          |
|                                   | GetWvel_loc                   | rename: GetAngVelLocal                           |
|                                   | GetWvel_par                   | rename: GetAngVelParent                          |
|                                   | operator%=                    | remove                                           |
|                                   | SetCoord_dt                   | rename: SetCoordsysDt                            |
|                                   | SetCoord_dtdt                 | rename: SetCoordsysDt2                           |
|                                   | SetPos_dt                     | rename: SetPosDt                                 |
|                                   |                               | added: SetLinVel                                 |
|                                   | SetPos_dtdt                   | rename: SetPosDt2                                |
|                                   |                               | added: SetLinAcc                                 |
|                                   | SetRot_dt                     | rename: SetRotDt                                 |
|                                   | SetRot_dtdt                   | rename: SetRotDt2                                |
|                                   | SetWacc_loc                   | rename: SetAngAccLocal                           |
|                                   | SetWacc_par                   | rename: SetAngAccParent                          |
|                                   | SetWvel_loc                   | rename: SetAngVelLocal                           |
|                                   | SetWvel_par                   | rename: SetAngVelParent                          |
| ChFunction                        |                               |                                                  |
|                                   | Compute_int                   | rename: GetIntegral                              |
|                                   | Compute_max                   | rename: GetMax                                   |
|                                   | Compute_mean                  | rename: GetMean                                  |
|                                   | Compute_min                   | rename: GetMin                                   |
|                                   | Compute_sqrmean               | rename: GetSquaredMean                           |
|                                   | Estimate_x_range              | remove                                           |
|                                   | Estimate_y_range              | remove: use GetMin, GetMax                       |
|                                   | EvaluateIntervaldN            | rename: SampleUpToDerN                           |
|                                   | Get_Ca_neg                    | rename: GetNegativeAccelerationCoeff             |
|                                   | Get_Ca_pos                    | rename: GetPositiveAccelerationCoeff             |
|                                   | Get_Cv                        | rename: GetVelocityCoeff                         |
|                                   | Get_Type                      | rename: GetType                                  |
|                                   | Get_weight                    | rename: GetWeight                                |
|                                   | Get_y                         | rename: GetVal                                   |
|                                   | Get_y_dN                      | rename: GetDerN                                  |
|                                   | Get_y_dx                      | rename: GetDer                                   |
|                                   | Get_y_dxdx                    | rename: GetDer2                                  |
|                                   | Get_y_dxdxdx                  | rename: GetDer3                                  |
|                                   | FileAsciiPairsSave            | rename: OutputToASCIIFile                        |
|                                   | HandleAccess                  | remove                                           |
|                                   | HandleNumber                  | remove                                           |
|                                   | FilePostscriptPlot            | remove                                           |
| ChFunction_Const                  |                               | rename: ChFunctionConst                          |
|                                   | Get_yconst                    | rename: GetConstant                              |
|                                   | Set_yconst                    | rename: SetConstant                              |
| ChFunction_BSpline                |                               | rename: ChFunctionBSpline                        |
|                                   | Get_Basis_Tool                | rename: GetBasisTool                             |
|                                   | Get_Control_Points            | rename: GetControlPoints                         |
|                                   | Get_Control_Points_Abscissae  | rename: GetControlPointsAbscissae                |
|                                   | Get_Knots                     | rename: GetKnots                                 |
|                                   | Get_Order                     | rename: GetOrder                                 |
|                                   | Recompute_Constrained         | rename: ApplyInterpolationConstraints            |
|                                   | Setup_Data                    | rename: Setup                                    |
| ChFunction_ConstAcc               |                               | rename: ChFunctionConstAcc                       |
|                                   | Get_end                       | rename: GetDuration                              |
|                                   | Get_h                         | rename: GetDisplacement                          |
|                                   | Get_av                        | rename: GetFirstAccelerationEnd                  |
|                                   | Get_aw                        | rename: GetSecondAccelerationStart               |
|                                   | Set_av                        | rename: SetFirstAccelerationEnd                  |
|                                   | Set_avw                       | rename: SetAccelerationReferencePoints           |
|                                   | Set_aw                        | rename: SetSecondAccelerationStart               |
|                                   | Set_end                       | rename: SetDuration                              |
|                                   | Set_h                         | rename: SetDisplacement                          |
| ChFunction_Derive                 |                               | rename: ChFunctionDerivative                     |
|                                   | Get_order                     | rename: GetOrder                                 |
|                                   | Set_fa                        | rename: SetOperandFunction                       |
|                                   | Get_fa                        | rename: GetOperandFunction                       |
|                                   | Set_order                     | rename: SetOrder                                 |
| ChFunction_DoubleS                |                               | rename: ChFunctionConstJerk                      |
|                                   | Get_Bounds                    | rename: GetBoundaryConditions                    |
|                                   | Get_Constraints               | rename: GetImposedLimits                         |
|                                   | Get_Limits                    | rename: GetReachedLimits                         |
|                                   | Get_Times                     | rename: GetTimes                                 |
| ChFunction_Cycloidal              |                               | rename: ChFunctionCycloidal                      |
|                                   | Set_end                       | rename: SetWidth                                 |
|                                   | Set_h                         | rename: SetHeight                                |
|                                   | Get_end                       | rename: GetWidth                                 |
|                                   | Get_h                         | rename: GetHeight                                |
| ChFunction_Fillet3                |                               | rename: ChFunctionFillet3                        |
|                                   | Get_dy1                       | rename: GetStartDer                              |
|                                   | Get_dy2                       | rename: GetEndDer                                |
|                                   | Get_y1                        | rename: GetStartVal                              |
|                                   | Get_y2                        | rename: GetEndVal                                |
|                                   | Set_dy1                       | rename: SetStartDer                              |
|                                   | Set_dy2                       | rename: SetEndDer                                |
|                                   | Set_y1                        | rename: SetStartVal                              |
|                                   | Set_y2                        | rename: SetEndVal                                |
|                                   | SetupCoefficients             | rename: Setup                                    |
| ChFunction_Integrate              |                               | rename: ChFunctionIntegral                       |
|                                   | ComputeIntegral               | rename: Setup                                    |
|                                   | Get_C_start                   | rename: GetOffsetVal                             |
|                                   | Get_num_samples               | rename: GetNumSamples                            |
|                                   | Get_x_end                     | rename: GetStart                                 |
|                                   | Get_x_start                   | rename: GetEnd                                   |
|                                   | Set_C_start                   | rename: SetOffsetVal                             |
|                                   | Set_num_samples               | rename: SetNumSamples                            |
|                                   | Set_x_end                     | rename: SetEndArg                                |
|                                   | Set_x_start                   | rename: SetStartArg                              |
| ChFunction_Lambda                 |                               | rename: ChFunctionLambda                         |
| ChFunction_Mirror                 |                               | rename: ChFunctionMirror                         |
|                                   | Get_mirror_axis               | rename: GetMirrorAxis                            |  
|                                   | Set_mirror_axis               | rename: SetMirrorAxis                            |  
| ChFunction_Mocap                  |                               | remove                                           |
| ChFunction_Noise                  |                               | remove                                           |
| ChFunction_Operation              |                               | rename: ChFunctionOperator                       |
|                                   | Get_fa                        | rename: GetFirstOperandFunction                  |
|                                   | Get_fb                        | rename: GetSecondOperandFunction                 |
|                                   | Get_optype                    | rename: GetOperationType                         |
|                                   | Set_fa                        | rename: SetFirstOperandFunction                  |
|                                   | Set_fb                        | rename: SetSecondOperandFunction                 |
|                                   | Set_optype                    | rename: SetOperationType                         |
| ChFunction_Oscilloscope           |                               | remove                                           |
| ChFunction_Poly                   |                               | rename: ChFunctionPoly                           |
|                                   | Get_coeff                     | rename: GetCoefficients                          |
|                                   | Set_coeff                     | rename: SetCoefficients                          |
| ChFunction_Poly345                |                               | rename: ChFunctionPoly345                        |
|                                   | Set_end                       | rename: SetWidth                                 |
|                                   | Set_h                         | rename: SetHeight                                |
|                                   | Get_end                       | rename: GetWidth                                 |
|                                   | Get_h                         | rename: GetHeight                                |
| ChFunction_Ramp                   |                               | rename: ChFunctionRamp                           |
|                                   | Set_ang                       | rename: SetAngularCoeff                          |
|                                   | Set_y0                        | rename: SetStartVal                              |
|                                   | Get_ang                       | rename: GetAngularCoeff                          |
|                                   | Get_y0                        | rename: GetStartVal                              |
| ChFunction_Recorder               |                               | rename: ChFunctionInterp                         |
|                                   | GetPoints                     | rename: GetTable                                 |
| ChFunction_Repeat                 |                               | rename: ChFunctionRepeat                         |
|                                   | Get_window_length             | rename: GetSliceLength                           |
|                                   | Get_window_phase              | rename: GetSliceShift                            |
|                                   | Get_window_start              | rename: GetSliceStart                            |
|                                   | Set_window_length             | rename: SetSliceWidth                            |
|                                   | Set_window_phase              | rename: SetSliceShift                            |
|                                   | Set_window_start              | rename: SetSliceStart                            |
| ChFunction_Sequence               |                               | rename: ChFunctionSequence                       |
|                                   | Get_list                      | rename: GetFunctions                             |
|                                   | GetNthDuration                | rename: GetDuration                              |
|                                   | GetNthFunction                | rename: GetFunction                              |
|                                   | GetNthNode                    | rename: GetNode                                  |
|                                   | KillFunct                     | rename: RemoveFunct                              |
| ChFunction_Sigma                  |                               | rename: ChFunctionPoly23                         |
|                                   | Get_amp                       | rename: GetAmplitude                             |
|                                   | Set_amp                       | rename: SetAmplitude                             |
| ChFunction_Sine                   |                               | rename: ChFunctionSine                           |
|                                   | (constructor)                 | changed args order to ampl, freq, phase          |
|                                   | Get_phase                     | rename: GetPhase                                 |
|                                   | Set_phase                     | rename: SetPhase                                 |
|                                   | SetFreq                       | rename: SetFrequency                             |
|                                   | Get_w                         | rename: GetAngularRate                           |
|                                   | Set_freq                      | rename: SetFrequency                             |
|                                   | Set_w                         | rename: SetAngularRate                           |
| ChFunction_SineStep               | SetP1                         | rename: SetFirstPoint                            |
|                                   | SetP2                         | rename: SetSecondPoint                           |
| ChFunction_Setpoint               |                               | rename: ChFunctionSetpoint                       |
| ChFunctionPosition                |                               |                                                  |
|                                   | Get_p                         | rename: GetPos                                   |
|                                   | Get_p_ds                      | rename: GetLinVel                                |
|                                   | Get_p_dsds                    | rename: GetLinAcc                                |
| ChFunctionPosition                |                               |                                                  |
|                                   | Get_q                         | rename: GetQuat                                  |
|                                   | Get_w_loc                     | rename: GetAngVel                                |
|                                   | Get_a_loc                     | rename: GetAngAcc                                |
| ChFunctionPosition_line           |                               | rename: ChFunctionPositionLine                   |
| ChFunctionPosition_setpoint       |                               | rename: ChFunctionPositionSetpoint               |
| ChFunctionPosition_XYZfunctions   |                               | rename: ChFunctionPositionXYZFunctions           |
| ChFunctionRotation_ABCfunctions   |                               | rename: ChFunctionRotationABCFunctions           |
|                                   | SetAngleset                   | rename: SetRotationRepresentation                |
|                                   | GetAngleset                   | rename: GetRotationRepresentation                |
| ChFunctionRotation_axis           |                               | rename: ChFunctionRotationAxis                   |
| ChFunctionRotation_setpoint       |                               | rename: ChFunctionRotationSetpoint               |
| ChFunctionRotation_spline         |                               | rename: ChFunctionRotationBSpline                |
| ChFunctionRotation_SQUAD          |                               | rename: ChFunctionRotationSQUAD                  |
| ChImplicitTimestepper             |                               |                                                  |
|                                   | GetMaxiters                   | rename: GetMaxIters                              |
|                                   | SetMaxiters                   | rename: SetMaxIters                              |
| ChIndexedParticles                |                               |                                                  |
|                                   | GetNparticles                 | rename: GetNumParticles                          |
|                                   | GetParticle                   | rename: Particle                                 |
| ChIntegrable                      |                               |                                                  |
|                                   | GetNconstr                    | rename: GetNumConstraints                        |
|                                   | GetNcoords_dy                 | remove: split in GetNumCoordsVelLevel/Acc        |
|                                   | GetNcoords_x                  | rename: GetNumCoordsPosLevel                     |
|                                   | GetNcoords_v                  | rename: GetNumCoordsVelLevel                     |
|                                   | GetNcoords_y                  | remove: split in GetNumCoordsPosLevel/Vel        |
| ChIntegrable1D                    |                               | rename: ChIntegrand1D                            |
| ChIntegrable2D                    |                               | rename: ChIntegrand2D                            |
| ChIntegrable3D                    |                               | rename: ChIntegrand3D                            |
| ChIterativeSolver                 |                               |                                                  |
|                                   | SaveMatrix                    | rename: WriteMatrices                            |
| ChKblock                          |                               | remove                                           |
| ChKblockGeneric                   |                               | rename: ChKRMBlock                               |
|                                   | Build_K                       | rename: PasteMatrixInto (see Notes)              |
|                                   | Get_K                         | rename: GetMatrix                                |
|                                   | GetVariableN                  | rename: GetVariable                              |
|                                   | MultiplyAndAdd                | rename: AddMatrixTimesVectorInto                 |
| ChLine                            |                               |                                                  |
|                                   | Get_closed                    | rename: IsClosed                                 |
|                                   | Get_complexity                | rename: GetComplexity                            |
|                                   | Set_closed                    | rename: SetClosed                                |
|                                   | Set_complexity                | rename: SetComplexity                            |
| ChLineBspline                     |                               | rename: ChLineBSpline                            |
| ChLineCam                         |                               |                                                  |
|                                   | Get_b0                        | rename: GetFollowerInitPhase                     |
|                                   | Get_center                    | rename: GetCenter                                |
|                                   | Get_d                         | rename: GetFollowerDistance                      |
|                                   | Get_e                         | remove                                           |
|                                   | Get_internal                  | rename: IsInternal                               |
|                                   | Get_motion_law                | rename: GetMotionLaw                             |
|                                   | Get_negative                  | rename: IsNegative                               |
|                                   | Get_Phase                     | rename: GetPhase                                 |
|                                   | Get_Rb                        | rename: GetCamRadius                             |
|                                   | Get_Rr                        | rename: GetWheelRadius                           |
|                                   | Get_s                         | remove                                           |
|                                   | Get_type                      | rename: GetCamType                               |
|                                   | Set_center                    | rename: SetCenter                                |
|                                   | Set_flat_oscillate            | rename: SetFlatOscillate                         |
|                                   | Set_internal                  | rename: SetInternal                              |
|                                   | Set_motion_law                | rename: SetMotionLaw                             |
|                                   | Set_negative                  | rename: SetNegative                              |
|                                   | Set_Phase                     | rename: SetPhase                                 |
|                                   | Set_Rb                        | rename: SetCamRadius                             |
|                                   | Set_Rr                        | rename: SetWheelRadius                           |
|                                   | Set_rotating_follower         | rename: SetRotatingFollower                      |
|                                   | Set_sliding_eccentrical       | rename: SetSlidingEccentrical                    |
|                                   | Set_type                      | rename: SetCamType                               |
| ChLinePoly                        |                               |                                                  |
|                                   | Get_degree                    | rename: GetDegree                                |
|                                   | Get_numpoints                 | rename: GetNumPoints                             |
|                                   | Set_point                     | rename: SetPoint                                 |
| ChLink                            |                               |                                                  |
|                                   | GetLeftDOF                    | remove                                           |
|                                   | GetLinkRelativeCoords         | remove (see Notes)                               |
|                                   |                               | add: GetFrame1Rel                                |
|                                   |                               | add: GetFrame2Rel                                |
|                                   | ResetRedundant                | remove                                           |
| ChLinkBase                        |                               |                                                  |
|                                   | GetLinkAbsoluteCoords         | remove                                           |
|                                   |                               | add: ChFrameAbs1                                 |
|                                   |                               | add: ChFrameAbs2                                 |
|                                   | GetNumCoords                  | rename: GetNumAffectedCoords                     |
|                                   | Get_react_force               | remove                                           |
|                                   | Get_react_torque              | remove                                           |
|                                   |                               | add: GetReaction1 (see Notes)                    |
|                                   |                               | add: GetReaction2 (see Notes)                    |
| ChLinkBeamIGAslider               |                               | rename: ChLinkBeamIGAFrame                       |
| ChLinkBrake                       |                               | rename: ChLinkLockBrake                          |
| ChLinkClearance                   |                               | rename: ChLinkLockClearance                      |
| ChLinkDirFrame                    |                               | rename: ChLinkNodeSlopeFrame                     |
| ChLinkForce                       |                               |                                                  |
|                                   | GetF                          | rename: GetActuatorForceTorque                   |
|                                   | GetFcurrent                   | rename: GetCurrentActuatorForceTorque            |
|                                   | GetForce                      | rename: GetForceTorque                           |
|                                   | GetK                          | rename: GetSpringCoefficient                     |
|                                   | GetKcurrent                   | rename: GetCurrentSpringCoefficient              |
|                                   | GetModulationActuator         | rename: GetActuatorModulation                    |
|                                   | GetModulationK                | rename: GetSpringModulation                      |
|                                   | GetModulationR                | rename: GetDamperModulation                      |
|                                   | GetR                          | rename: GetDampingCoefficient                    |
|                                   | GetRcurrent                   | rename: GetCurrentDampingCoefficient             |
|                                   | SetF                          | rename: SetActuatorForceTorque                   |
|                                   | SetModulationF                | rename: SetActuatorModulation                    |
|                                   | SetModulationK                | rename: SetSpringModulation                      |
|                                   | SetModulationR                | rename: SetDamperModulation                      |
| ChLinkGear                        |                               | rename: ChLinkLockGear                           |
| ChLinkLimit                       |                               |                                                  |
|                                   | GetKmax                       | rename: GetSpringCoefficientMax                  |
|                                   | GetKmin                       | rename: GetSpringCoefficientMin                  |
|                                   | GetMaxPolarAngle              | rename: GetPolarAngleMax                         |
|                                   | GetModulationKmax             | rename: GetSpringModulationMax                   |
|                                   | GetModulationKmin             | rename: GetSpringModulationMin                   |
|                                   | GetModulationRmax             | rename: GetDamperModulationMax                   |
|                                   | GetModulationRmin             | rename: GetDamperModulationMin                   |
|                                   | GetPolarMax                   | rename: GetPolarAngleModulationMax               |
|                                   | GetRmax                       | rename: GetDampingCoefficientMax                 |
|                                   | GetRmin                       | rename: GetDampingCoefficientMin                 |
|                                   | SetKmax                       | rename: SetSpringCoefficientMax                  |
|                                   | SetKmin                       | rename: SetSpringCoefficientMin                  |
|                                   | SetModulationKmax             | rename: SetSpringModulationMax                   |
|                                   | SetModulationKmin             | rename: SetSpringModulationMin                   |
|                                   | SetModulationRmax             | rename: SetDamperModulationMax                   |
|                                   | SetModulationRmin             | rename: SetDamperModulationMin                   |
|                                   | SetPolarMax                   | rename: SetPolarAngleModulationMax               |
|                                   | SetRmax                       | rename: SetDampingCoefficientMax                 |
|                                   | SetRmin                       | rename: SetDampingCoefficientMin                 |
| ChLinkLinActuator                 |                               | rename: ChLinkLockLinActuator                    |
| ChLinkLock                        |                               |                                                  |
|                                   | ChangeLinkType                | rename: ChangeType                               |
|                                   | GetConstraintViolation_dt     | rename: GetConstraintViolationDt                 |
|                                   | GetConstraintViolation_dtdt   | rename: GetConstraintViolationDt2                |
|                                   | GetForce_D                    | rename: ForceD                                   |
|                                   | GetForce_R                    | rename: ForceRp                                  |
|                                   | GetForce_Rx                   | rename: ForceRx                                  |
|                                   | GetForce_Ry                   | rename: ForceRy                                  |
|                                   | GetForce_Rz                   | rename: ForceRz                                  |
|                                   | GetForce_X                    | rename: ForceX                                   |
|                                   | GetForce_Y                    | rename: ForceY                                   |
|                                   | GetForce_Z                    | rename: ForceZ                                   |
|                                   | GetLimit_D                    | rename: LimitD                                   |
|                                   | GetLimit_Rp                   | rename: LimitRp                                  |
|                                   | GetLimit_Rx                   | rename: LimitRx                                  |
|                                   | GetLimit_Ry                   | rename: LimitRy                                  |
|                                   | GetLimit_Rz                   | rename: LimitRz                                  |
|                                   | GetLimit_X                    | rename: LimitX                                   |
|                                   | GetLimit_Y                    | rename: LimitY                                   |
|                                   | GetLimit_Z                    | rename: LimitZ                                   |
|                                   | GetRelM                       | rename: GetRelCoordsys                           |
|                                   | GetRelM_dt                    | rename: GetRelCoordsysDt                         |
|                                   | GetRelM_dtdt                  | rename: GetRelCoordsysDt2                        |
|                                   | SetUpMarkers                  | rename: SetupMarkers                             |
| ChLinkLockBrake                   |                               |                                                  |
|                                   | Get_brake_mode                | rename: GetBrakeMode                             |
|                                   | Get_brake_torque              | rename: GetBrakeTorque                           |
|                                   | Get_stick_ratio               | rename: GetStickingCoeff                         |
|                                   | Set_brake_mode                | rename: SetBrakeMode                             |
|                                   | Set_brake_torque              | rename: SetBrakeTorque                           |
|                                   | Set_stick_ratio               | rename: SetStickingCoeff                         |
| ChLinkLockClearance               |                               |                                                  |
|                                   | Get_axis_eccentricity         | rename: GetEccentricity                          |
|                                   | Get_axis_phase                | rename: GetAxisAngularLocation                   |
|                                   | Get_c_friction                | rename: GetFriction                              |
|                                   | Get_c_restitution             | rename: GetRestitution                           |
|                                   | Get_c_tang_restitution        | remove                                           |
|                                   | Get_c_viscous                 | remove                                           |
|                                   | Get_clearance                 | rename: GetClearance                             |
|                                   | Get_contact_F_abs             | rename: GetContactForceAbs                       |
|                                   | Get_contact_F_n               | rename: GetContactForceNormal                    |
|                                   | Get_contact_F_t               | rename: GetContactForceTangential                |
|                                   | Get_contact_N_abs             | rename: GetContactNormalAbs                      |
|                                   | Get_contact_P_abs             | rename: GetContactPosAbs                         |
|                                   | Get_contact_V_t               | rename: GetContactSpeedTangential                |
|                                   | Get_diameter                  | rename: GetDiameter                              |
|                                   | Get_is_in_contact             | remove                                           |
|                                   | Get_rotation_angle            | rename: GetRotationAngle                         |
|                                   | GetC_force                    | rename: GetAccumulatedForce                      |
|                                   | GetC_torque                   | rename: GetAccumulatedTorque                     |
|                                   | GetRelRotaxis                 | rename: GetRelAngleAxis                          |
|                                   | Set_c_friction                | rename: SetFriction                              |
|                                   | Set_c_restitution             | rename: SetRestitution                           |
|                                   | Set_c_tang_restitution        | remove                                           |
|                                   | Set_c_viscous                 | remove                                           |
|                                   | Set_clearance                 | rename: SetClearance                             |
|                                   | Set_diameter                  | rename: SetDiameter                              |
| ChLinkLockLock                    |                               |                                                  |
|                                   | GetMotion_ang                 | rename: GetMotionAng1                            |
|                                   | GetMotion_ang2                | rename: GetMotionAng2                            |
|                                   | GetMotion_ang3                | rename: GetMotionAng3                            |
|                                   | GetMotion_axis                | rename: GetMotionAxis                            |
|                                   | GetMotion_X                   | rename: GetMotionX                               |
|                                   | GetMotion_Y                   | rename: GetMotionY                               |
|                                   | GetMotion_Z                   | rename: GetMotionZ                               |
|                                   | GetRelC                       | rename: GetRelCoordsysViolation                  |
|                                   | GetRelC_dt                    | rename: GetRelCoordsysViolationDt                |
|                                   | GetRelC_dtdt                  | rename: GetRelCoordsysViolationDt2               |
|                                   | SetMotion_ang                 | rename: SetMotionAng1                            |
|                                   | SetMotion_ang2                | rename: SetMotionAng2                            |
|                                   | SetMotion_ang3                | rename: SetMotionAng3                            |
|                                   | SetMotion_axis                | rename: SetMotionAxis                            |
|                                   | SetMotion_X                   | rename: SetMotionX                               |
|                                   | SetMotion_Y                   | rename: SetMotionY                               |
|                                   | SetMotion_Z                   | rename: SetMotionZ                               |
| ChLinkLockGear                    |                               |                                                  |
|                                   | Get_a1                        | rename: GetRotation1                             |
|                                   | Get_a2                        | rename: GetRotation2                             |
|                                   | Get_alpha                     | rename: GetPressureAngle                         |
|                                   | Get_beta                      | rename: GetPitchAngle                            |
|                                   | Get_checkphase                | rename: GetEnforcePhase                          |
|                                   | Get_epicyclic                 | rename: GetEpicyclic                             |
|                                   | Get_local_shaft1              | rename: GetFrameShaft1                           |
|                                   | Get_local_shaft2              | rename: GetFrameShaft2                           |
|                                   | Get_phase                     | rename: GetPhase                                 |
|                                   | Get_r1                        | rename: GetRadius1                               |
|                                   | Get_r2                        | rename: GetRadius2                               |
|                                   | Get_shaft_dir1                | rename: GetDirShaft1                             |
|                                   | Get_shaft_dir2                | rename: GetDirShaft2                             |
|                                   | Get_shaft_pos1                | rename: GetPosShaft1                             |
|                                   | Get_shaft_pos2                | rename: GetPosShaft2                             |
|                                   | Get_tau                       | rename: GetTransmissionRatio                     |
|                                   | Reset_a1a2                    | rename: ResetRotations                           |
|                                   | Set_alpha                     | rename: SetPressureAngle                         |
|                                   | Set_beta                      | rename: SetPitchAngle                            |
|                                   | Set_checkphase                | rename: SetEnforcePhase                          |
|                                   | Set_local_shaft1              | rename: SetFrameShaft1                           |
|                                   | Set_local_shaft2              | rename: SetFrameShaft2                           |
|                                   | Set_epicyclic                 | rename: SetEpicyclic                             |
|                                   | Set_tau                       | rename: SetTransmissionRatio                     |
| ChLinkLockPointSpline             |                               |                                                  |
|                                   | Get_trajectory_line           | rename: GetTrajectory                            |
|                                   | Set_trajectory_line           | rename: SetTrajectory                            |
| ChLinkLockPulley                  |                               |                                                  |
|                                   | Get_belt_up1                  | rename: GetBeltUpPos1                            |
|                                   | Get_belt_up2                  | rename: GetBeltUpPos2                            |
|                                   | Get_belt_low1                 | rename: GetBeltBottomPos1                        |
|                                   | Get_belt_low2                 | rename: GetBeltBottomPos2                        |
|                                   | Set_r1                        | rename: SetRadius1                               |
|                                   | Set_r2                        | rename: SetRadius2                               |
| ChLinkLockScrew                   |                               |                                                  |
|                                   | Get_thread                    | rename: GetThread                                |
|                                   | Set_thread                    | rename: SetThread                                |
| ChLinkLockTrajectory              |                               |                                                  |
|                                   | Get_space_fx                  | rename: GetTimeLaw                               |
|                                   | Set_space_fx                  | rename: SetTimeLaw                               |
|                                   | Set_modulo_one_fx             | rename: WrapTimeLaw                              |
| ChLinkMask                        |                               |                                                  |
|                                   | Constr_N                      | rename: GetConstraint                            |
|                                   | GetActiveConstrByNum          | rename: GetActiveConstraint                      |
|                                   | GetMaskDoc                    | rename: GetNumConstraintsActive                  |
|                                   | GetMaskDoc_c                  | rename: GetNumConstraintsBilateralActive         |
|                                   | GetMaskDoc_d                  | rename: GetNumConstraintsUnilateralActive        |
|                                   | nconstr                       | rename: GetNumConstraints                        |
|                                   | ResetNconstr                  | rename: SetNumConstraints                        |
|                                   | ResetRedundant                | remove                                           |
|                                   | SetActiveRedundantByArray     | remove                                           |
| ChLinkMarkers                     |                               |                                                  |
|                                   | GetDist                       | rename: GetDistance                              |
|                                   | GetDist_dt                    | rename: GetDistanceDt                            |
|                                   | GetRelWvel                    | rename: GetRelativeAngVel                        |
|                                   | GetRelWacc                    | rename: GetRelativeAngAcc                        |
| ChLinkMate                        |                               |                                                  |
|                                   | RestoreRedundant              | rename: ResetRedundant                           |
| ChLinkMateCoaxial                 |                               | rename: ChLinkMateCylindrical                    |
| ChLinkMateGeneric                 |                               |                                                  |
|                                   | GetSeparation                 | rename: GetDistance                              |
| ChLinkMatePlane                   |                               | rename: ChLinkMatePlanar                         |
|                                   | GetLagrangeMultiplier_f       | remove                                           |
|                                   | GetLagrangeMultiplier_m       | remove                                           |
| ChLinkMatePrismatic               |                               |                                                  |
|                                   | GetRelativePos_dt             | rename: GetRelativePosDt                         |
|                                   | GetRelativePos_dtdt           | rename: GetRelativePosDt2                        |
| ChLinkMateRevolute                |                               |                                                  |
|                                   | GetRelativeAngle_dt           | rename: GetRelativeAngleDt                       |
|                                   | GetRelativeAngle_dtdt         | rename: GetRelativeAngleDt2                      |
| ChLinkMateXdistance               |                               | rename: ChLinkMateDistanceZ                      |
| ChLinkMotorLinearDriveline        |                               |                                                  |
|                                   | GetInnerShaft1lin             | rename: GetInnerShaft1Lin                        |
|                                   | GetInnerShaft2lin             | rename: GetInnerShaft2Lin                        |
|                                   | GetInnerShaft2rot             | rename: GetInnerShaft2Rot                        |
| ChLinkMotorPosition               |                               |                                                  |
|                                   | GetMotorPos_dt                | rename: GetMotorPosDt                            |
|                                   | GetMotorPos_dtdt              | rename: GetMotorPosDt2                           |
| ChLinkMotorRotation               |                               |                                                  |
|                                   | GetMotorRot                   | rename: GetMotorAngle                            |
|                                   | GetMotorRot_dt                | rename: GetMotorAngleDt                          |
|                                   | GetMotorRot_dtdt              | rename: GetMotorAngleDt2                         |
|                                   | GetMotorRotPeriodic           | rename: GetMotorAngleWrapped                     |
|                                   | GetMotorRotTurns              | rename: GetMotorNumTurns                         |
| ChLinkMotorRotationSpeed          |                               |                                                  |
|                                   | GetAvoidAngleDrift            | remove                                           |
|                                   | SetAvoidAngleDrift            | rename: AvoidAngleDrift                          |
| ChLinkPointFrame                  |                               | rename: ChLinkNodeFrame                          |
| ChLinkPointPoint                  |                               | rename: ChLinkNodeNode                           |
|                                   | GetConstrainedNodeA           | rename: GetNode1                                 |
|                                   | GetConstrainedNodeB           | rename: GetNode2                                 |
| ChLinkPointTriface                |                               | rename: ChLinkNodeFace                           |
|                                   | GetConstrainedNodeA           | rename: GetNode                                  |
|                                   | GetConstrainedTriangle        | rename: GetTriangle                              |
| ChLinkPointTrifaceRot             |                               | rename: ChLinkNodeFaceRot                        |
|                                   | GetConstrainedNodeA           | rename: GetNode                                  |
|                                   | GetConstrainedTriangle        | rename: GetTriangle                              |
| ChLinkPointSpline                 |                               | rename: ChLinkLockPointSpline                    |
| ChLinkPulley                      |                               | rename: ChLinkLockPulley                         |
| ChLinkRackpinion                  |                               | rename: ChLinkMateRackPinion                     |
|                                   | GetAlpha                      | rename: GetPressureAngle                         |
|                                   | GetBeta                       | rename: GetPitchAngle                            |
|                                   | GetCheckphase                 | rename: GetEnforcePhase                          |
|                                   | SetAlpha                      | rename: SetPressureAngle                         |
|                                   | SetBeta                       | rename: SetPitchAngle                            |
|                                   | SetCheckphase                 | rename: SetEnforcePhase                          |
|                                   | Reset_a1                      | rename: ResetRotation1                           |
| ChLinkScrew                       |                               | rename: ChLinkLockScrew                          |
| ChLinkTrajectory                  |                               | rename: ChLinkLockTrajectory                     |
| ChList                            |                               | remove                                           |
| ChLoad                            |                               | replaced with non-templated class (see Notes)    |
|                                   | LoadGet_ndof_x                | rename: LoadGetNumCoordsPosLevel                 |
|                                   | LoadGet_ndof_w                | rename: LoadGetNumCoordsVelLevel                 |
| ChLoadable                        |                               |                                                  |
|                                   | Get_field_ncoords             | rename: GetNumFieldCoords                        |
|                                   | GetSubBlocks                  | rename: GetNumSubBlocks                          |
|                                   | LoadableGet_ndof_x            | rename: GetLoadableNumCoordsPosLevel             |
|                                   | LoadableGet_ndof_w            | rename: GetLoadableNumCoordsVelLevel             |
|                                   | LoadableGetStateBlock_x       | rename: LoadableGetStateBlockPosLevel            |
|                                   | LoadableGetStateBlock_w       | rename: LoadableGetStateBlockVelLevel            |
| ChLoadBase                        |                               |                                                  |
|                                   | LoadGet_field_ncoords         | rename: LoadGetNumFieldCoords                    |
| ChLoadBodyBodyBushingPlastic      |                               |                                                  |
|                                   | GetYeld                       | rename: GetYield                                 |
|                                   | SetYeld                       | rename: SetYield                                 |
| ChLoaderGravity                   |                               |                                                  |
|                                   | Get_G_acc                     | rename: GetGravitationalAcceleration             |
|                                   | Set_G_acc                     | rename: SetGravitationalAcceleration             |
| ChLoaderXYZnode                   |                               | rename: ChLoaderNodeXYZ                          |
| ChLoadXYZnode                     |                               | rename: ChLoadNodeXYZ                            |
| ChLoadXYZnodeBody                 |                               | rename: ChLoadNodeXYZBody                        |
|                                   | GetBodyB                      | rename: GetBody                                  |
|                                   | GetNodeA                      | rename: GetNode                                  |
| ChLoadXYZnodeBodyBushing          |                               | rename: ChLoadNodeXYZBodyBushing                 |
| ChLoadXYZnodeBodySpring           |                               | rename: ChLoadNodeXYZBodySpring                  |
| ChLoadXYZnodeForce                |                               | rename: ChLoadNodeXYZForce                       |
| ChLoadXYZnodeForceAbsolute        |                               | rename: ChLoadNodeXYZForceAbs                    |
| ChLoadXYZnodeXYZnode              |                               | rename: ChLoadNodeXYZNodeXYZ                     |
| ChLoadXYZnodeXYZnodeBushing       |                               | rename: ChLoadNodeXYZNodeXYZBushing              |
| ChLoadXYZnodeXYZnodeSpring        |                               | rename: ChLoadNodeXYZNodeXYZSpring               |
| ChLoadXYZROTnodeBody              |                               | rename: ChLoadNodeXYZRotBody                     |
|                                   | GetBodyB                      | rename: GetBody                                  |
|                                   | GetNodeA                      | rename: GetNode                                  |
| ChLoadXYZROTnodeBodyBushingGeneric   |                            | rename: ChLoadNodeXYZRotBodyBushingGeneric       |
| ChLoadXYZROTnodeBodyBushingMate      |                            | rename: ChLoadNodeXYZRotBodyBushingMate          |
| ChLoadXYZROTnodeBodyBushingPlastic   |                            | rename: ChLoadNodeXYZRotBodyBushingPlastic       |
| ChLoadXYZROTnodeBodyBushingSpherical |                            | rename: ChLoadNodeXYZRotBodyBushingSpherical     |
| ChLoadXYZROTnode                  |                               | rename: ChLoadNodeXYZRot                         |
| ChLoadXYZROTnodeForceAbsolute     |                               | rename: ChLoadNodeXYZRotForceAbs                 |
| ChLoadXYZROTnodeXYZROTnode        |                               | rename: ChLoadNodeXYZRotNodeXYZRot               |
| ChLoadXYZROTnodeXYZROTnodeBushingGeneric   |                      | rename: ChLoadNodeXYZRotNodeXYZRotBushingGeneric   |
| ChLoadXYZROTnodeXYZROTnodeBushingMate      |                      | rename: ChLoadNodeXYZRotNodeXYZRotBushingMate      |
| ChLoadXYZROTnodeXYZROTnodeBushingPlastic   |                      | rename: ChLoadNodeXYZRotNodeXYZRotBushingPlastic   |
| ChLoadXYZROTnodeXYZROTnodeBushingSpherical |                      | rename: ChLoadNodeXYZRotNodeXYZRotBushingSpherical |
| ChLog                             |                               | remove                                           |
| ChLogConsole                      |                               | remove                                           |
| ChMarker                          |                               |                                                  |
|                                   | Dir_Ref2World                 | remove                                           |
|                                   | Dir_World2Ref                 | remove                                           |
|                                   | GetAbsWvel                    | rename: GetAngVelAbs                             |
|                                   | GetAbsWacc                    | rename: GetAngAccAbs                             |
|                                   | GetAbsCoord                   | rename: GetAbsCoordsys                           |
|                                   | GetAbsCoord_dt                | rename: GetAbsCoordsysDt                         |
|                                   | GetAbsCoord_dtdt              | rename: GetAbsCoordsysDt2                        |
|                                   | GetMotionAng1                 | rename: GetMotionAngle                           |
|                                   | GetMotion_axis                | rename: GetMotionAxis                            |
|                                   | GetMotionX                    | rename: GetMotionX                               |
|                                   | GetMotionY                    | rename: GetMotionY                               |
|                                   | GetMotionZ                    | rename: GetMotionZ                               |
|                                   | GetRest_Coord                 | rename: GetRestCoordsys                          |
|                                   | Impose_Rel_Coord              | rename: ImposeRelativeTransform                  |
|                                   | Impose_Abs_Coord              | rename: ImposeAbsoluteTransform                  |
|                                   | Point_Ref2World               | remove                                           |
|                                   | Point_World2Ref               | remove                                           |
|                                   | SetAbsCoord                   | rename: SetAbsCoordsys                           |
|                                   | SetAbsCoord_dt                | rename: SetAbsCoordsysDt                         |
|                                   | SetAbsCoord_dtdt              | rename: SetAbsCoordsysDt2                        |
|                                   | SetMotion_ang                 | rename: SetMotionAngle                           |
|                                   | SetMotion_axis                | rename: SetMotionAxis                            |
|                                   | SetMotion_X                   | rename: SetMotionX                               |
|                                   | SetMotion_Y                   | rename: SetMotionY                               |
|                                   | SetMotion_Z                   | rename: SetMotionZ                               |
| ChMaterialSurface                 |                               | rename: ChContactMaterial                        |
|                                   | SetSfriction                  | rename: SetStaticFriction                        |
|                                   | GetSfriction                  | rename: GetStaticFriction                        |
|                                   | SetKfriction                  | rename: SetSlidingFriction                       |
|                                   | GetKfriction                  | rename: GetSlidingFriction                       |
| ChMaterialComposite               |                               | rename: ChContactMaterialComposite               |
| ChMaterialCompositeNSC            |                               | rename: ChContactMaterialCompositeNSC            |
| ChMaterialCompositeSMC            |                               | rename: ChContactMaterialCompositeSMC            |
| ChMaterialCompositionStrategy     |                               | rename: ChContactMaterialCompositionStrategy     |
| ChMatrix33                        |                               |                                                  |
|                                   | Get_A_Cardano                 | rename: GetFromCardanAnglesZXY                   |
|                                   | Get_A_Eulero                  | rename: GetFromEulerAnglesZXZ                    |
|                                   | Get_A_Hpb                     | rename: GetFromCardanAnglesZYX                   |
|                                   | Get_A_quaternion              | rename: GetFromQuaternion                        |
|                                   | Get_A_Rodriguez               | rename: GetFromRodriguesParameters               |
|                                   | Get_A_Rxyz                    | rename: GetFromCardanAnglesXYZ                   |
|                                   | Get_A_Xaxis()                 | rename: GetAxisX()                               |
|                                   | Get_A_Yaxis()                 | rename: GetAxisY()                               |
|                                   | Get_A_Zaxis()                 | rename: GetAxisZ()                               |
|                                   | GetAx()                       | remove                                           |
|                                   | Set_A_axis                    | rename: SetFromDirectionAxes                     |
|                                   | Set_A_Cardano                 | rename: SetFromCardanAnglesZXY                   |
|                                   | Set_A_Eulero                  | rename: SetFromEulerAnglesZXZ                    |
|                                   | Set_A_Hpb                     | rename: SetFromCardanAnglesZYX                   |
|                                   | Set_A_quaternion              | rename: SetFromQuaternion                        |
|                                   | Set_A_Rodriguez               | rename: SetFromRodriguesParameters               |
|                                   | Set_A_Rxyz                    | rename: SetFromCardanAnglesXYZ                   |
|                                   | Set_A_Xdir                    | rename: SetFromAxisX                             |
| ChMesh                            |                               |                                                  |
|                                   | GetNcontactSurfaces           | rename: GetNumContactSurfaces                    |
|                                   | GetNelements                  | rename: GetNumElements                           |
|                                   | GetNmeshSurfaces              | rename: GetNumMeshSurfaces                       |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
| ChMeshSurface                     |                               |                                                  |
|                                   | GetFacesList                  | rename: GetFaces                                 |
| ChMinMaxDistribution              |                               | rename: ChUniformDistribution                    |
| ChModalAssembly                   |                               |                                                  |
|                                   | refer to ChAssembly           | like ChAssembly with boundary/internal suffixes  |
|                                   | ComputeModalKRMmatrix         | rename: ComputeModalKRMmatricesGlobal            |
|                                   | ComputeLocalFullKMCqMatrix    | rename: ComputeLocalFullKMCqMatrices             |
|                                   | ComputeInertialKRMmatrix      | remove                                           |
|                                   | ComputeStiffnessMatrix        | remove                                           |
|                                   | ComputeDampingMatrix          | remove                                           |
|                                   | DoModalReduction_CraigBamption | remove                                          |
|                                   | DoModalReduction_HERTING      | rename: ApplyModeAccelerationTransformation      |
|                                   | DumpSubassemblyMatrices       | rename: WriteSubassemblyMatrices                 |
|                                   | Get_full_assembly_x_old       | rename: GetDeformedState                         |
|                                   | Get_modal_K                   | rename: GetModalStiffnessMatrix                  |
|                                   | Get_modal_M                   | rename: GetModalMassMatrix                       |
|                                   | Get_modal_Psi                 | rename: GetModalReductionMatrix                  |
|                                   | Get_modal_q                   | rename: GetModalCoordinatesPosLevel              |
|                                   | Get_modal_q_dt                | rename: GetModalCoordinatesVelLevel              |
|                                   | Get_modal_q_dtdt              | rename: GetModalCoordinatesAccLevel              |
|                                   | Get_modal_R                   | rename: GetModalDampingMatrix                    |
|                                   | Get_modes_assembly_x0         | rename: GetInitialState                          |
|                                   | Get_modes_damping_ratios      | rename: GetDampingRatios                         |
|                                   | Get_modes_eig                 | rename: GetEigenValues                           |
|                                   | Get_modes_frequencies         | rename: GetUndampedFrequencies                   |
|                                   | Get_modes_V                   | rename: GetEigenVectors                          |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
|                                   | SwitchModalReductionON        | rename: DoModalReduction                         |
|                                   | SetFullStateWithModeOverlay   | rename: UpdateFullStateWithModeOverlay           |
|                                   | SetInternalStateWithModes     | rename: UpdateInternalStateWithModes             |
| ChMotionlawFilter                 |                               | rename: ChMotionFilter                           |
| ChMotionlawFilter_SecondOrder     |                               | rename: ChMotionFilterSecondOrder                |
| ChMotionlawFilter_ThirdOrder      |                               | rename: ChMotionFilterThirdOrder                 |
| ChNodeBase                        |                               |                                                  |
|                                   | GetNdofX                      | rename: GetNumCoordsPosLevel                     |
|                                   | GetNdofX_active               | rename: GetNumCoordsPosLevelActive               |
|                                   | GetNdofW                      | rename: GetNumCoordsVelLevel                     |
|                                   | GetNdofW_active               | rename: GetNumCoordsVelLevelActive               |
|                                   | NodeGetOffsetX                | rename: NodeGetOffsetPosLevel                    |
|                                   | NodeGetOffsetW                | rename: NodeGetOffsetVelLevel                    |
|                                   | NodeSetOffset_x               | rename: NodeSetOffsetPosLevel                    |
|                                   | NodeSetOffset_w               | rename: NodeSetOffsetVelLevel                    |
|                                   | UseFullDof                    | rename: IsAllCoordsActive                        |
| ChNodeFEAbase                     |                               |                                                  |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
| ChNodeFEAcurv                     |                               |                                                  |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
| ChNodeFEAxyz                      |                               |                                                  |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
| ChNodeFEAxyzD                     |                               |                                                  |
|                                   | GetD                          | rename: GetSlope1                                |
|                                   | GetD_dt                       | rename: GetSlope1Dt                              |
|                                   | GetD_dtdt                     | rename: GetSlope1Dt2                             |
|                                   | IsFixedD                      | rename: IsSlope1Fixed                            |
|                                   | SetD                          | rename: SetSlope1                                |
|                                   | SetD_dt                       | rename: SetSlope1Dt                              |
|                                   | SetD_dtdt                     | rename: SetSlope1Dt2                             |
|                                   | SetFixedD                     | rename: SetSlope1Fixed                           |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
|                                   | Variable_D                    | rename: VariablesSlope1                          |
| ChNodeFEAxyzDD                    |                               |                                                  |
|                                   | GetDD                         | rename: GetSlope2                                |
|                                   | GetDD_dt                      | rename: GetSlope2Dt                              |
|                                   | GetDD_dtdt                    | rename: GetSlope2Dt2                             |
|                                   | IsFixedDD                     | rename: IsSlope2Fixed                            |
|                                   | SetDD                         | rename: SetSlope2                                |
|                                   | SetDD_dt                      | rename: SetSlope2Dt                              |
|                                   | SetDD_dtdt                    | rename: SetSlope2Dt2                             |
|                                   | SetFixedDD                    | rename: SetSlope2Fixed                           |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
|                                   | Variable_DD                   | rename: VariablesSlope2                          |
| ChNodeFEAxyzDDD                   |                               |                                                  |
|                                   | GetDDD                        | rename: GetSlope3                                |
|                                   | GetDDD_dt                     | rename: GetSlope3Dt                              |
|                                   | GetDDD_dtdt                   | rename: GetSlope3Dt2                             |
|                                   | IsFixedDDD                    | rename: IsSlope3Fixed                            |
|                                   | SetDDD                        | rename: SetSlope3                                |
|                                   | SetDDD_dt                     | rename: SetSlope3Dt                              |
|                                   | SetDDD_dtdt                   | rename: SetSlope3Dt2                             |
|                                   | SetFixedDDD                   | rename: SetSlope3Fixed                           |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
|                                   | Variable_DDD                  | rename: VariablesSlope3                          |
| ChNodeFEAxyzP                     |                               |                                                  |
|                                   | GetF                          | rename: GetLoad                                  |
|                                   | GetP                          | rename: GetFieldVal                              |
|                                   | GetP_dt                       | rename: GetFieldValDt                            |
|                                   | SetF                          | rename: SetLoad                                  |
|                                   | SetP                          | rename: SetFieldVal                              |
|                                   | SetP_dt                       | rename: SetFieldValDt                            |
| ChNodeFEAxyzrot                   |                               |                                                  |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
| ChObj                             |                               |                                                  |
|                                   | SetIdentifier                 | remove (see Notes)                               |
|                                   | GetName                       | remove                                           |
|                                   | GetNameString                 | rename: GetName                                  |
|                                   | SetName                       | remove                                           |
|                                   | SetNameString                 | rename: SetName                                  |
| ChParticleCloud                   |                               |                                                  |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
| ChPhysicsItem                     |                               |                                                  |
|                                   | ConstraintsLoadJacobian       | rename: LoadConstraintJacobians                  |
|                                   | GetDOC                        | rename: GetNumConstraints                        |
|                                   | GetDOC_c                      | rename: GetNumConstraintsBilateral               |
|                                   | GetDOC_d                      | rename: GetNumConstraintsUnilateral              |
|                                   | GetDOF                        | rename: GetNumCoordsPosLevel                     |
|                                   | GetDOF_w                      | rename: GetNumCoordsVelLevel                     |
|                                   | InjectKRMmatrices             | rename: InjectKRMMatrices                        |
|                                   | KRMmatricesLoad               | rename: LoadKRMMatrices                          |
|                                   | SetNoSpeedNoAcceleration      | rename: SetZeroVelocityZeroAcceleration          |
| ChQuaternion                      |                               |                                                  |
|                                   | free functions                | rename and move to ChRotation.h (see Notes)      |
|                                   | GetXaxis                      | rename: GetAxisX                                 |
|                                   | GetYaxis                      | rename: GetAxisY                                 |
|                                   | GetZaxis                      | rename: GetAxisZ                                 |
|                                   | ImmQ_complete                 | remove                                           |
|                                   | ImmQ_dt_complete              | remove                                           |
|                                   | ImmQ_dtdtcomplete             | remove                                           |
|                                   | operator%                     | remove  use operator*()                          |
|                                   | Q_from_AngAxis                | rename: SetFromAngleAxis                         |
|                                   | Q_from_AngX                   | rename: SetFromAngleX                            |
|                                   | Q_from_AngY                   | rename: SetFromAngleY                            |
|                                   | Q_from_AngZ                   | rename: SetFromAngleZ                            |
|                                   | Q_from_Euler123               | rename: SetFromCardanAnglesXYZ                   |
|                                   | Q_from_NasaAngles             | rename: SetFromCardanAnglesZYX                   |
|                                   | Q_from_Rotv                   | rename: SetFromRotVec                            |
|                                   | Q_to_AngAxis                  | rename: GetAngleAxis                             |
|                                   | Q_to_Euler123                 | rename: GetCardanAnglesXYZ                       |
|                                   | Q_to_NasaAngles               | rename: GetCardanAnglesZYX                       |
|                                   | Q_to_Rotv                     | rename: GetRotVec                                |
|                                   | Qdt_from_AngAxis              | rename: SetDtFromAngleAxis                       |
|                                   | Qdt_from_Wabs                 | rename: SetDtFromAngVelAbs                       |
|                                   | Qdt_to_Wabs                   | rename: GetAngVelAbs                             |
|                                   | Qdt_to_Wrel                   | rename: GetAngVelRel                             |
|                                   | Qdt_from_Wrel                 | rename: SetDtFromAngVelRel                       |
|                                   | Qdtdt_from_Aabs               | rename: SetDt2FromAngAccAbs                      |
|                                   | Qdtdt_from_Arel               | rename: SetDt2FromAngAccRel                      |
|                                   | Qdtdt_from_AngAxis            | rename: SetDt2FromAngleAxis                      |
| ChShaft                           |                               |                                                  |
|                                   | GetAppliedTorque              | rename: GetAppliedLoad                           |
|                                   | GetId                         | rename: GetIndex (internal use only)             |
|                                   | GetGid                        | remove                                           |
|                                   | GetLimitSpeed                 | remove                                           |
|                                   | GetShaftFixed                 | rename: IsFixed                                  |
|                                   | GetSleeping                   | rename: IsSleeping                               |
|                                   | GetSleepMinSpeed              | remove                                           |
|                                   | GetSleepMinWvel               | remove                                           |
|                                   | GetSleepTime                  | remove                                           |
|                                   | GetUseSleeping                | rename: IsSleepingAllowed                        |
|                                   | SetAppliedTorque              | rename: SetAppliedLoad                           |
|                                   | SetNoSpeedNoAcceleration      | rename: ForceToRest                              |
|                                   | SetSleepMinWvel               | remove                                           |
|                                   | SetShaftFixed                 | rename: SetFixed                                 |
|                                   | SetUseSleeping                | rename: SetSleepingAllowed                       |
| ChShaftsBody                      |                               | rename: ChShaftBodyRotation                      |
| ChShaftsBodyTranslation           |                               | rename: ChShaftBodyTranslation                   |
| ChShaftsClutch                    |                               |                                                  |
|                                   | GetSlippage_dt                | rename: GetSlippageDt                            |
|                                   | GetSlippage_dtdt              | rename: GetSlippageDt2                           |
| ChShaftsCouple                    |                               |                                                  |
|                                   | GetRelativeRotation           | rename: GetRelativePos                           |
|                                   | GetRelativeRotation_dt        | rename: GetRelativePosDt                         |
|                                   | GetRelativeRotation_dtdt      | rename: GetRelativePosDt2                        |
|                                   | GetTorqueReactionOn1          | rename: GetReaction1                             |
|                                   | GetTorqueReactionOn2          | rename: GetReaction2                             |
| ChShaftsElasticGear               |                               |                                                  |
|                                   | GetGearRadiusA                | rename: GetGearRadius1                           |
|                                   | GetGearRadiusB                | rename: GetGearRadius2                           |
| ChShaftsGear                      |                               |                                                  |
|                                   | GetAvoidPhaseDrift            | remove                                           |
|                                   | SetAvoidPhaseDrift            | rename: AvoidPhaseDrift                          |
| ChShaftsLoad                      |                               |                                                  |
|                                   | GetShaftA                     | rename: GetShaft1                                |
|                                   | GetShaftB                     | rename: GetShaft2                                |
| ChShaftsMotor                     |                               | remove                                           |
| ChShaftsMotorBase                 |                               | rename: ChShaftsMotor                            |
|                                   | GetMotorRot                   | rename: GetMotorPos                              |
|                                   | GetMotorRot_dt                | rename: GetMotorPosDt                            |
|                                   | GetMotorRot_dtdt              | rename: GetMotorPosDt2                           |
|                                   | GetMotorRotPeriodic           | rename: GetMotorAngleWrapped                     |
|                                   | GetMotorRotTurns              | rename: GetMotorNumTurns                         |
|                                   | GetMotorTorque                | rename: GetMotorLoad                             |
|                                   | GetTorqueReactionOn1          | rename: GetReaction1                             |
|                                   | GetTorqueReactionOn2          | rename: GetReaction2                             |
| ChShaftsMotorAngle                |                               | rename: ChShaftsMotorPosition                    |
|                                   | GetAngleFunction              | rename: GetPositionFunction                      |
|                                   | GetAngleOffset                | rename: GetOffset                                |
|                                   | SetAngleFunction              | rename: SetPositionFunction                      |
|                                   | SetAngleOffset                | rename: SetOffset                                |
| ChShaftsMotorSpeed                |                               |                                                  |
|                                   | GetAvoidAngleDrift            | remove                                           |
|                                   | GetAngleOffset                | rename: GetOffset                                |
|                                   | SetAvoidAngleDrift            | rename: AvoidDrift                               |
|                                   | SetAngleOffset                | rename: SetOffset                                |
| ChShaftsMotorTorque               |                               | rename: ChShaftsMotorLoad                        |
|                                   | GetTorqueFunction             | rename: GetLoadFunction                          |
|                                   | SetTorqueFunction             | rename: SetLoadFunction                          |
| ChShaftsPlanetary                 |                               |                                                  |
|                                   | GetAvoidPhaseDrift            | remove                                           |
|                                   | SetAvoidPhaseDrift            | rename: AvoidPhaseDrift                          |
| ChShaftsTorque                    |                               | rename: ChShaftsAppliedTorque                    |
| ChShaftsTorqueBase                |                               | rename: ChShaftsTorque                           |
| ChSolverBB                        |                               |                                                  |
|                                   | GetMaxArmijoBacktrace         | rename: GetMaxStepsArmijoBacktrace               |
|                                   | GetNarmijo                    | rename: GetMaxStepsArmijoLineSearch              |
|                                   | SetMaxArmijoBacktrace         | rename: SetMaxStepsArmijoBacktrace               |
|                                   | SetNarmijo                    | rename: SetMaxStepsArmijoLineSearch              |
| ChStaticAnalysis                  |                               | remove                                           |
|                                   | GetL                          | rename: GetLagrangeMultipliers                   |
|                                   | GetX                          | rename: GetStatePos                              |
| ChStream                          |                               | remove                                           |
| ChStreamFile                      |                               | remove                                           |
| ChStreamIn                        |                               | remove                                           |
| ChStreamInAscii                   |                               | remove                                           |
| ChStreamInAsciiFile               |                               | remove                                           |
| ChStreamInBinary                  |                               | remove                                           |
| ChStreamInBinaryFile              |                               | remove                                           |
| ChStreamOut                       |                               | remove                                           |
| ChStreamOutAscii                  |                               | remove                                           |
| ChStreamOutAsciiFile              |                               | remove                                           |
| ChStreamOutBinary                 |                               | remove                                           |
| ChStreamOutBinaryFile             |                               | remove                                           |
| ChSurface                         |                               |                                                  |
|                                   | Get_closed_U                  | rename: IsClosedU                                |
|                                   | Get_closed_V                  | rename: IsClosedV                                |
| ChSystem                          |                               |                                                  |
|                                   | ConstraintsLoadJacobian       | rename: LoadConstraintJacobians                  |
|                                   | DoEntireDynamics              | remove                                           |
|                                   | DoEntireKinematics            | remove                                           |
|                                   | DoEntireUniformDynamics       | remove                                           |
|                                   | DoFullAssembly                | remove  use DoAssembly(AssemblyLevel::FULL)      |
|                                   | DumpSystemMatrices            | rename: WriteSystemMatrices                      |
|                                   | Get_bodylist                  | rename: GetBodies                                |
|                                   | Get_G_acc                     | rename: GetGravitationalAcceleration             |
|                                   | Get_linklist                  | rename: GetLinks                                 |
|                                   | Get_meshlist                  | rename: GetMeshes                                |
|                                   | Get_otherphysicslist          | rename: GetOtherPhysicsItems                     |
|                                   | Get_shaftslist                | rename: GetShafts                                |
|                                   | GetDOC                        | remove                                           |
|                                   | GetDOC_c                      | remove                                           |
|                                   | GetDOC_d                      | remove                                           |
|                                   | GetDOF                        | remove                                           |
|                                   | GetDOF_w                      | remove                                           |
|                                   | GetMaxiter                    | remove                                           |
|                                   | GetMinBounceSpeed             | remove                                           |
|                                   | GetNbodies                    | rename: GetNumBodiesActive                       |
|                                   | GetNbodiesFixed               | rename: GetNumBodiesFixed                        |
|                                   | GetNbodiesSleeping            | rename: GetNumBodiesSleeping                     |
|                                   | GetNbodiesTotal               | rename: GetNumBodies                             |
|                                   | GetNconstr                    | rename: GetNumConstraints                        |
|                                   | GetNcontacts                  | rename: GetNumContacts                           |
|                                   | GetNcoords                    | rename: GetNumCoordsPosLevel                     |
|                                   | GetNcoords_w                  | rename: GetNumCoordsVelLevel                     |
|                                   | GetNdoc                       | remove: no constraints at position level         |
|                                   | GetNdoc_w                     | rename: GetNumConstraints                        |
|                                   | GetNdoc_w_C                   | rename: GetNumConstraintsBilateral               |
|                                   | GetNdoc_w_D                   | rename: GetNumConstraintsUnilateral              |
|                                   | GetNdof                       | remove: it was a rough estimate                  |
|                                   | GetNlinks                     | rename: GetNumLinksActive                        |
|                                   | GetNmeshes                    | rename: GetNumMeshes                             |
|                                   | GetNphysicsItems              | rename: GetNumOtherPhysicsItemsActive            |
|                                   | GetNshafts                    | rename: GetNumShafts                             |
|                                   | GetNshaftsFixed               | rename: GetNumShaftsFixed                        |
|                                   | GetNshaftsSleeping            | rename: GetNumShaftsSleeping                     |
|                                   | GetNshaftsTotal               | rename: GetNumShaftsTotal                        |
|                                   | GetNsysvars                   | remove                                           |
|                                   | GetNsysvars_w                 | remove                                           |
|                                   | GetSolverCallsCount           | rename: GetSolverSolveCount                      |
|                                   | GetSolverForceTolerance       | remove                                           |
|                                   | GetSolverMaxIterations        | remove                                           |
|                                   | GetSolverTolerance            | remove                                           |
|                                   | GetStepcount                  | rename: GetNumSteps                              |
|                                   | GetUseSleeping                | rename: IsSleepingAllowed                        |
|                                   | InjectKRMmatrices             | rename: InjectKRMMatrices                        |
|                                   | Integrate_Y                   | rename: AdvanceDynamics                          |
|                                   | KRMmatricesLoad               | rename: LoadKRMMatrices                          |
|                                   | ResetStepcount                | rename: ResetNumSteps                            |
|                                   | Set_G_acc                     | rename: SetGravitationalAcceleration             |
|                                   | SetMaxiter                    | remove                                           |
|                                   | SetMinBounceSpeed             | remove and move to ChSystemNSC                   |
|                                   | SetSolverForceTolerance       | remove (see Notes)                               |
|                                   | SetSolverMaxIterations        | remove (see Notes)                               |
|                                   | SetSolverTolerance            | remove (see Notes)                               |
|                                   | SetStep                       | remove                                           |
|                                   | SetUseSleeping                | rename: SetSleepingAllowed                       |
| ChSystemSMC                       |                               |                                                  |
|                                   | GetStiffContact               | rename: IsContactStiff                           |
|                                   | SetStiffContact               | rename: SetContactStiff                          |
| ChSystemDescriptor                |                               |                                                  |
|                                   | ConvertToMatrixForm           | rename: BuildSystemMatrix                        |
|                                   | GetConstraintsList            | rename: GetConstraints                           |
|                                   | GetKblocksList                | rename: GetKRMBlocks                             |
|                                   | GetVariablesList              | rename: GetVariables                             |
|                                   | InsertKblock                  | rename: InsertKRMBlock                           |
| ChSystemFsi                       |                               |                                                  |
|                                   | Get_G_acc                     | rename: GetGravitationalAcceleration             |
|                                   | Set_G_acc                     | rename: SetGravitationalAcceleration             |
| ChSystemMulticore                 |                               |                                                  |
|                                   | GetNumBilaterals              | rename: GetNumConstraintsBilateral               |
|                                   | Integrate_Y                   | rename: AdvanceDynamics                          |
| ChTimestepper                     |                               |                                                  |
|                                   | get_L                         | rename: GetLagrangeMultipliers                   |
| ChTimestepperIorder               |                               |                                                  |
|                                   | get_Y                         | rename: GetState                                 |
|                                   | get_dYdt                      | rename: GetStateDt                               |
| ChTimestepperIIorder              |                               |                                                  |
|                                   | get_X                         | rename: GetStatePos                              |
|                                   | get_V                         | rename: GetStateVel                              |
|                                   | get_A                         | rename: GetStateAcc                              |
| ChTriangleMesh                    |                               |                                                  |
|                                   | addTriangle                   | rename: AddTriangle                              |
|                                   | getNumTriangles               | rename: GetNumTriangles                          |
|                                   | getTriangle                   | rename: GetTriangle                              |
| ChTimer                           |                               | see Notes                                        |
|                                   | GetTimeMicrosecondsIntermediate | remove                                         |
|                                   | GetTimeMillisecondsIntermediate | remove                                         |
|                                   | GetTimeSecondsIntermediate      | remove                                         |
| ChTriangleMeshConnected           |                               |                                                  |
|                                   | addTriangle                   | rename: AddTriangle                              |
|                                   | getCoordsVertices             | rename: GetCoordsVertices                        |
|                                   | getCoordsNormals              | rename: GetCoordsNormals                         |
|                                   | getCoordsUV                   | rename: GetCoordsUV                              |
|                                   | getCoordsColors               | rename: GetCoordsColors                          |
|                                   | getIndicesVertexes            | rename: GetIndicesVertexes                       |
|                                   | getIndicesNormals             | rename: GetIndicesNormals                        |
|                                   | getIndicesUV                  | rename: GetIndicesUV                             |
|                                   | getIndicesColors              | rename: GetIndicesColors                         |
|                                   | getIndicesMaterials           | rename: GetIndicesMaterials                      |
|                                   | getNumNormals                 | rename: GetNumNormals                            |
|                                   | getNumTriangles               | rename: GetNumTriangles                          |
|                                   | getNumVertices                | rename: GetNumVertices                           |
|                                   | getPropertiesPerVertex        | rename: GetPropertiesPerVertex                   |
|                                   | getPropertiesPerFace          | rename: GetPropertiesPerFace                     |
|                                   | getTriangle                   | rename: GetTriangle                              |
| ChTriangleMeshSoup                |                               |                                                  |
|                                   | addTriangle                   | rename: AddTriangle                              |
|                                   | getNumTriangles               | rename: GetNumTriangles                          |
|                                   | getTriangle                   | rename: GetTriangle                              |
| ChTriangleOfXYZnodes              |                               | rename: ChTriangleNodesXYZ                       |
| ChTriangleOfXYZROTnodes           |                               | rename: ChTriangleNodesXYZrot                    |
| ChVariables                       |                               |                                                  |
|                                   | Build_M                       | rename: PasteMassInto  (see Notes)               |
|                                   | Compute_fb                    | remove                                           |
|                                   | Compute_invMb_v               | rename: ComputeMassInverseTimesVector            |
|                                   | Compute_inc_invMb_v           | remove                                           |
|                                   | Compute_inc_Mb_v              | rename: AddMassTimesVector                       |
|                                   | DiagonalAdd                   | rename: AddMassDiagonalInto                      |
|                                   | Get_ndof                      | rename: GetDOF                                   |
|                                   | Get_qb                        | rename: State                                    |
|                                   | Get_fb                        | rename: Force                                    |
|                                   | MultiplyAndAdd                | rename: AddMassTimesVectorInto                   |
| ChVector                          |                               | rename: ChVector3                                |
|                                   | DirToDxDyDz                   | rename: GetDirectionAxesAsX                      |
| ChVisualModel                     |                               |                                                  |
|                                   | GetShapes                     | rename: GetShapeInstances                        |
| ChVolume                          |                               |                                                  |
|                                   | Get_closed_U                  | rename: IsClosedU                                |
|                                   | Get_closed_V                  | rename: IsClosedV                                |
|                                   | Get_closed_W                  | rename: IsClosedW                                |
| CSV_writer                        |                               | rename: ChWriterCSV                              |
|                                   | delim                         | rename: GetDelimiter                             |
|                                   | set_delim                     | rename: SetDelimiter                             |
|                                   | stream                        | rename: Stream                                   |
|                                   | write_to_file                 | rename: WriteToFile                              |
| Generator                         |                               | rename: ChGenerator                              |
|                                   | getBodyIdentifier             | rename: GetBodyIdentifier                        |
|                                   | getTotalMass                  | rename: GetTotalMass                             |
|                                   | getTotalNumBodies             | rename: GetTotalNumBodies                        |
|                                   | getTotalVolume                | rename: GetTotalVolume                           |
|                                   | setBodyIdentifier             | rename: SetStartTag                              |
| GridSampler                       |                               | rename: ChGridSampler                            |
| HCPSampler                        |                               | rename: ChHCPSampler                             |
| MixtureIngredient                 |                               | rename: ChMixtureIngredient                      |
|                                   | setDefaultDensity             | rename: SetDefaultDensity                        |
|                                   | setDefaultMaterial            | rename: SetDefaultMaterial                       |
|                                   | setDefaultSize                | rename: SetDefaultSize                           |
|                                   | setDistributionCohesion       | rename: SetDistributionCohesion                  |
|                                   | setDistributionDensity        | rename: SetDistributionDensity                   |
|                                   | setDistributionFriction       | rename: SetDistributionFriction                  |
|                                   | setDistributionPoisson        | rename: SetDistributionPoisson                   |
|                                   | setDistributionRestitution    | rename: SetDistributionRestitution               |
|                                   | setDistributionSize           | rename: SetDistributionSize                      |
|                                   | setDistributionYoung          | rename: SetDistributionYoung                     |
| PDSampler                         |                               | rename: ChPDSampler                              |
| Sampler                           |                               | rename: ChSampler                                |


**Types**

| Class                             | Type                | Action                                           |
| :-------------------------------- | :------------------ | :----------------------------------------------- |
| ChCoordsys                        | Coordsys            | rename: ChCoordsysd                              |
|                                   | CoordsysF           | rename: ChCoordsysf                              |
| ChQuaternion                      | Quaternion          | rename: ChQuaterniond                            |
|                                   | QuaternionF         | rename: ChQuaternionf                            |
| ChVector                          | Vector              | rename: ChVector3d                               |
|                                   | VectorF             | rename: ChVector3f                               |

**Constants**

| Name                              | Action                                           |
| :-------------------------------- | :----------------------------------------------- |
| CH_C_1_PI                         | remove                                           |
| CH_C_2PI                          | rename: CH_2PI                                   |
| CH_C_DEG_TO_RAD                   | rename: CH_DEG_TO_RAD                            |
| CH_C_E                            | remove                                           |
| CH_C_LN10                         | remove                                           |
| CH_C_LN2                          | remove                                           |
| CH_C_LOG10E                       | remove                                           |
| CH_C_LOG2E                        | remove                                           |
| CH_C_PI                           | rename: CH_PI                                    |
| CH_C_PI_2                         | rename: CH_PI_2                                  |
| CH_C_PI_4                         | rename: CH_PI_4                                  |
| CH_C_RAD_TO_DEG                   | rename: CH_RAD_TO_DEG                            |
| CH_C_RPM_TO_RPS                   | rename: CH_RPM_TO_RAD_S                          |
| CH_C_SQRT_1_2                     | remove                                           |
| CH_C_SQRT_2                       | rename: CH_SQRT_2                                |


**Notes**

+ The code for `ChFunction` classes was moved from `src/chrono/motion_functions/` to `src/chrono/functions/`. As such, include headers should be changed to something like:
  ```cpp
  #include "chrono/functions/ChFunctionSine.h"
  ```

+ The `chrono::geometry` namespace was removed. All geometry classes are now in the `chrono` namespace.

+ Chrono object identifiers were made read-only so that uniqueness can be guaranteed. 
  - These integer identifiers are read-only and can be cached by the user (e.g., for searching in a ChAssembly).
    Identifiers are generated automatically in incremental order based on the order in which objects are created.
    As transient quantities, object identifiers are not serialized.
  - Chrono objects can now be tagged (using newly introduced functions `SetTag`/`GetTag`).
    Unlike object identifiers, object tags are completely under user control and not used anywhere else in Chrono.
    Tags are serialized and de-serialized.

+ Functions that duplicated C++ Standard Library functions were removed and replaced with the corresponding C++ function (e.g., `ChMin` was obsoleted in favor of `std::min`).

+ The enum `AngleSet` (previously defined in ChQuaternion.h) was renamed to `RotRepresentation` and moved to a new header named ChRotation.h.

+ All free functions for converting from one rotation representation to another are now located in ChRotation.h.
  These functions have consistent names of the form *XxxFromYyy*.

  | Old (in ChQuaternion.h)  | New (in ChRotation.h)         |
  | :----------------------- | :-----------------------------|
  | -                        | AngleSetFromAngleSet          |
  | -                        | AngleSetFromRodriguez         |
  | -                        | RodriguezFromAngleSet         |
  | -                        | QuatFromRotVec                |
  | -                        | RotVecFromQuat                |
  | Angle_to_Quat            | QuatFromRodriguez             |
  | Angle_to_Quat            | QuatFromAngleSet              |
  | AngleDT_to_QuatDT        | QuatDtFromAngleSet            |
  | AngleDT_to_QuatDT        | QuatDtFromRodriguez           |
  | AngleDTDT_to_QuatDTDT    | QuatDt2FromAngleSet           |
  | AngleDTDT_to_QuatDTDT    | QuatDt2FromRodriguez          |
  | ImmQ_complete            | QuatFromImaginary             |
  | ImmQ_dt_complete         | QuatDtFromImaginary           |
  | ImmQ_dtdt_complete       | QuatDt2FromImaginary          |
  | Q_from_AngAxis           | QuatFromAngleAxis             |
  | Q_from_AngX              | QuatFromAngleX                |
  | Q_from_AngY              | QuatFromAngleY                |
  | Q_from_AngZ              | QuatFromAngleZ                |
  | Q_from_Euler123          | QuatFromAngleSet              |
  | Q_from_NasaAngles        | QuatFromAngleSet              |
  | Q_from_Vect_to_Vect      | QuatFromVec2Vec               |
  | Q_to_AngAxis             | AngleAxisFromQuat             |
  | Q_to_Euler123            | AngleSetFromQuat              |
  | Q_to_NasaAngles          | AngleSetFromQuat              |
  | Qdt_from_AngAxis         | QuatDtFromAngleAxis           |
  | Qdtdt_from_AngAxis       | QuatDt2FromAngleAxis          |
  | Quat_to_Angle            | RodriguezFromQuat             |
  | Quat_to_Angle            | AngleSetFromQuat              |

+ For consistency, functions for transforming a `ChFrame` or a `ChCoordsys` from one reference to another (`TransformFromLocalToParent` and `TransformFromParentToLocal`) were modified so that they return the transformed object (previously, the returned object was passed as an argument).
  For clarity, we removed functions such as `ChFrame::TransformLocalToParent(const ChVector<>& local)` to express a 3D vector given in local coordinates to the parent frame. Use instead `ChFrame::TransformPointLocalToParent`.

+ `ChLinkMate` and derived classes have been rewritten so that:
  - for links with a single DOF, the relevant axis is Z, in line with `ChLinkLock` formulation (e.g., a `ChLinkMatePrismatic` allows translation along the Z axis of the link frame, a ChLinkMateRevolute allows rotation about the Z axis of the link frame, etc.).
  - for links with 2 DOFs, the relevant axes are X and Y. The exception to this is `ChLinkMateRackPinion` which uses the Z axis of the link frame as axis of rotation for the pinion and the X as direction of translation for the rack.
  - the 'flipped==true' state now refers to axes that are counter-aligned.

+ Link objects used to consider just one frame as 'principal' (usually 'frame 2'), thus returning reaction forces, frame position, as well as any other information with respect to this frame only.
  - For consistency and to remove ambiguity, all links (connections between two physical items) now report two frames, one on each connected object. These frames, expressed in the absolute coordinate frame can be obtained through the functions `GetFrame1Abs` and `GetFrame2Abs`.
    Certain derived classes (notably those connecting two `ChBody` objects, in particular all classes representing kinematic joints) also provide functions to return the link frames expressed in the frame of the corresponding connected body (`GetFrame1Rel` and `GetFrame2Rel`).
  - Similarly, all link objects now provide functions to return the reaction force and torque at the location of the link frame on the connected object. These reactions are expressed in the corresponding link frame and can be obtained, as a wrench, through calls to `GetReaction[1|2]`.

+ The signature of all ChLink `Initialize()` functions were changed to consistently use `ChFrame` objects to specify link position and alignment (where previously some of them used `ChCoordsys`).
  A corresponding change was done for the constructor of `vehicle::ChVehicleJoint`.

+ The `ChLoad` class (loads on physics items via `ChLoader` objects) was changed to a non-templated class.  Instead of specifying the ChLoader as a template parameter, a shared pointer to a ChLoader is now passed as a constructor argument. 
  This streamlines the code and allows proper SWIG wrapping for use in Python or C# codes. 
  All pre-defined ChLoader classes (e.g., `ChLoaderPressure`, `ChLoaderGravity`, `ChLoaderBeamWrench`, etc.) were updated accordingly.
  An example of a user-provided loader class (derived from some `ChLoader`) is as follows:
  ```cpp
  class MyLoader : public ChLoaderUatomic {
    public:
      MyLoader(std::shared_ptr<ChLoadableU> loadable) : ChLoaderUatomic(loadable) {}

      virtual void ComputeF(const double U,              // normalized line position
                            ChVectorDynamic<>& F,        // load at U (set to zero on entry)
                            ChVectorDynamic<>* state_x,  // if non-null, first update position to this
                            ChVectorDynamic<>* state_w   // if non-null, first update velocities to this
                            ) override {
          // Compute F = F(U)...
      }
  };

  auto loader = chrono_types::make_shared<MyLoader>(object);
  auto load = chrono_types::make_shared<ChLoad>(loader);
  load_container->Add(load);
  ```

+ `ChStream` classes were simple wrappers around C++ output streams. The entire code has been now refactored to operate on STL streams directly, in order to simplify the API and to allow the user a more familiar interaction with streams in Chrono.
  - the `operator<<` associated to `ChStreamOutAscii` has been removed: this means that it is not possible to stream custom classes through this operator;
  this option has been replaced by appropriate overloads of STL streams (clearly limited to data members publicly accessible) or by the direct usage of `ChOutputASCII`.
  - `ChStream[In/Out]Binary` features to operate on streams through the `read|write` methods have been incorporated into the one class that was using it, namely `ChArchiveBinary`. 

+ `ChArchive` classes have been refactored to adapt to the direct use of STL streams and have been renamed for consistency and clarity.
  - proper serialization/de-serialization classes kept the same name:
    + `ChArchiveJSON[In/Out]`
    + `ChArchiveXML[In/Out]`
    + `ChArchiveBinary[In/Out]`
  - auxiliary classes which, while still leveraging the `ChArchive` features, allow only export but not loading back objects were renamed:
    + `ChArchiveAsciiDump` &#8594; `ChOutputASCII`
    + `ChArchiveExplorer` &#8594; `ChObjectExplorer`

+ Solver access through `ChSystem` was removed. The functions `SetSolverMaxIterations`, `SetSolverTolerance`, and `SetSolverForceTolerance` were controlling only a subset of solver parameters and only for iterative solvers.
  Instead, the user must set solver parameters directly on the solver object. This is straightforward for the case where the user explicitly creates a solver object and attaches it to the system with `ChSystem::SetSolver`.
  For the case where the default solver is used or where the solver is set through `ChSystem::SetSolverType`, we implemented a mechanism on `ChSolver` and derived classes which permits identifying the solver type
  and setting solver parameters without the need for dynamic casting and testing. This mechanism is provided through `ChSolver` functions and can be used as illustrated below:
  ```cpp
  if (my_system.GetSolver()->IsIterative()) {
     my_system.GetSolver()->AsIterative()->SetMaxIterations(100);
     my_system.GetSolver()->AsIterative()->SetTolerance(1e-6);
  }
  ```
  or
  ```cpp
  my_system.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
  my_system.GetSolver()->AsIterative()->SetMaxIterations(20);
  ```
+ We removed the option of setting an integration step size for the types of analyses that require it. Instead, the desired step size value is always explicitly passed as an argument to the `ChSystem` function that initiates that analysis (e.g., `DoStepDynamics`).
  The current value of the step size (which may be adjusted internally in certain situations) is cached and can still be queried with `ChSystem::GetStep`. This is typically needed only internally but can also be used in user code that requires it.

  Similarly, we removed the function `ChSystem::SetMaxiter` which allowed setting the maximum number of iterations for the system assembly analysis. This quantity can now be passed through an optional argument to `ChSystem::DoAssembly` (default value: 6).

+ `ChKblock::Build_K` (now `ChKRMBlock::PasteInto`) reversed the meaning of the last argument (was `add`, now `overwrite`) in accordance to the signature of `PasteMatrix`;
  Also `ChVariable::Build_M` (now `PasteMassInto`) is not taking the position in which the mass should be placed but the offset with respect to the `ChVariable::offset`

+ The `ChTimer` class was refactored so that `GetTimeMicroseconds`, `GetTimeMilliseconds`, and `GetTimeSeconds` return either an intermediate time (if the timer was started but not stopped; in this case the timer keeps running) or the timer value when the timer was stopped.
  The old functions `GetTimeMicrosecondsIntermediate`, `GetTimeMillisecondsIntermediate`, and `GetTimeSecondsIntermediate` were obsoleted.

## [Added] Functional Mock-Up Interface (FMI) support

The Functional Mock-up Interface is an open (tool-independent) standard for exchanging dynamical simulation models between different tools in a standardized format.  These models are encapsulated in so-called Functional Mock-Up Units (FMU) which contain a description of the model (as an XML file) and binaries (as shared libraries).

FMI support in Chrono is provided via (1) `fmu-tools`, a general-purpose, stand-alone library for exporting and importing FMUs and (2) `Chrono::FMI`, a module with Chrono-specific extensions to facilitate working with FMU variables wrapping Chrono types.

At this time, only the FMI 2.0 standard is supported (with FMI 3.0 support coming later). The stand-alone `fmu-forge` library provides support for exporting and importing both *Co-Simulation* and *Model Exchange* FMUs.  Currently, `Chrono:FMI` focuses only on Co-Simulation FMUs. 

## [Added] Chrono::Sensor features and updates

**Updates and Bug Fixes**
  - Upgraded to Optix 7.7, requiring NVIDIA drive 530.41 or newer
  - Fixed issues with CUDA NVRTC runtime compilation of Optix shaders

**New Features**
  - Added support for Area Lights (rectangular shaped). Can be added to a scene using `ChScene::AddAreaLights(ChVector3f position, ChColor color, float max_range, ChVector3f du, ChVector3f dv)`.
  - Added support for rendering emissive surfaces. When defining a visual material, set `ChVisualMaterial::SetEmissiveColor(ChColor color)` and set `ChVisualMaterial:SetEmissivePower(float power)`.
  - Added a Depth Camera sensor (`ChDepthCamera`). The Depth Camera is initialized in the same manner as `ChCameraSensor` , with each pixel containing depth information of the scene in meters (m).
  - Added support for the Hapke BRDF model to render celestial bodies (ex: Lunar regolith). To enable, when defining a material set `ChVisualMaterial:SetUseHapke(bool enableHapke)` and set the model parameters using `ChVisualMaterial:SetHapkeParameters(float w,...)`. More information regarding the Hapke model and its parametrization can be found in <https://doi.org/10.1002/2013JE004580>.
  - Added a Random Walk based noise model for GPS sensor. To enable this noise model, when adding a `ChGPSSensor`, set a pointer to a `ChNoiseRandomWalks` object as the noise model parameter.

## [Added] Chrono::ROS module

A new module (`Chrono::ROS`) has been introduced to support direct integration of ROS 2 with Chrono. `Chrono::ROS` provides a bridge between the Chrono simulation and the ROS 2 middle-ware, allowing for communication of sensor data, vehicle and transformation data, and more. Compatibility with specific Chrono modules, including `Chrono::Vehicle` and `Chrono::Sensor`, is provided. In addition to providing a few default publishers and subscribers, the module exposes an API for creating custom ROS 2 logic within the Chrono simulation.

The `ChROSManager` class is the main interface for the `Chrono::ROS` module. It maintains a single `ChROSInterface` object which wraps a ROS 2 node and provides the ability to create publishers and subscribers. The `ChROSHandler` class is the base class which all ROS 2 logic (i.e. publishers, subscribers, etc.) inherit from. During initialization, the `ChROSInterface` in the `ChROSManager` is passed to the `ChROSHandler` object through the `ChROSHandler::Initialize` function. This allows the `ChROSHandler` object to create ROS 2 objects. Over the course of the simulation, the `ChROSManager` calls `ChROSHandler::Tick` on each handler at a fixed rate to update each handler _relative to the simulation time_. As Chrono may run faster or slower than wall time, it's recommended to set ROS 2 `/use_sim_time` to `true` in all ROS nodes. Multiple nodes may be created by setting the node name in the `ChROSManager` constructor.

Python bindings are also provided for the `Chrono::ROS` module. It can be imported via the `pychrono.ros` module. ROS 2 doesn't directly support wrapping of it's C++ API for use in python, and so a special `ChROSPythonManager` class was created for situations where you need direct access to the ROS 2 API (such as creating a custom handler). When the ChROSPythonManager is used, two nodes are created: the original C++ `rclcpp` node in `ChROSManager`/`ChROSInterface` and the new `rclpy`-based node. The node name for the `rclpy` node (settable via the constructor) is always the `rclcpp` node name with `_py` appended. This allows for the creation of ROS 2 publishers and subscribers in python (as two nodes can't have the same name). All python-based handlers (i.e. when a custom handler inherits from `ChROSHandler` in python) must be added to the `ChROSPythonManager` object, not the `ChROSManager` object. All C++-based handlers can be added to either the `ChROSManager` or `ChROSPythonManager` objects, as in the `ChROSManager` may still be used if custom handlers aren't created in python.

The `Chrono::ROS` module currently only supports ROS 2 humble, and no additional dependencies are required beyond the ROS 2 installation. To build the `Chrono::ROS` module, set the cmake option `ENABLE_MODULE_ROS` to `ON`.

Locations:
- `Chrono::ROS` source code is maintained under `src/chrono_ros/`
- `Chrono::ROS` python bindings are maintained under `src/chrono_swig/interface/ros`
- Demos are located in `src/demos/ros/`
- Unit tests are located in `src/unit_tests/ros/`

## [Changed] Updated Chrono::VSG module

The Chrono::VSG module was updated to use newer version of the VSG libraries.
- Adds shadow support (enabled in several demos).
- Includes an optional argument to the `ChVisualSystemVSG` constructor to specify the tesselation resolution for round primitive shapes. This is provided as a number of divisions of a full circle, with a default value of 24, corresponding to a 15 degree angular increment. 
- No other changes to the public API.

The **required** VSG library versions are as follows:
- vsg 1.1.0
- vsgXchange 1.1.0
- vsgExamples 1.1.0
- vsgImGui - latest
- assimp 5.3.1

If the above requirements are not met, an error is issued during CMake configuration (if the Chrono::VSG module is enabled).  
The simplest way to satisfy the VSG version requirements is to build and install them using the scripts provided with the Chrono distribution (see the Chrono::VSG installation instructions).


## [Added] New motion functions and filters
The following functions were added
+ `ChFunction_BSpline`: univariate B-Spline motion function, able to approximate or exactly interpolate given waypoints and derivatives 
+ `ChFunction_Cycloidal`: smooth ramp function defined by amount of displacement and motion time
+ `ChFunction_DoubleS`: constant-jerk motion function, able to minimize motion time given velocity, acceleration and jerk kinematic constraints.
These and all other `ChFunction`s are now able to compute up to third derivative.

In addition, the new non-linear filters `utils::ChMotionlawFilter_SecondOrder` and `utils::ChMotionlawFilter_ThirdOrder` were introduced for tracking raw signals with smooth motion profiles, on the fly.

## [Changed] Updated ChBlender exporter to Blender4.0
Due to some obsoleted methods the ChBlender exported was not compatible with the latest Blender4.0. It is now updated.

## [Added] Unilateral distance constraint
The `ChLinkDistance` has been expanded to include also unilateral distance constraints. Through `SetMode`/`GetMode` three different behaviors are now available:
+ `BILATERAL` (default): current_distance = imposed_distance;
+ `UNILATERAL_MAXDISTANCE`: current_distance < imposed_distance; (e.g. a rope)
+ `UNILATERAL_MINDISTANCE`: current_distance > imposed_distance;

For the latter two cases a [*VI* solver](https://api.projectchrono.org/development/simulation_system.html#solvers) is required since the unilateral constraints are non-smooth.

## [Changed] Collision detection refactoring

This refactoring affects the specification of collision models and shapes attached to contactable objects, as well as the specification of a collision system associated with a Chrono physics system. With these changes, it is now possible to specify collision information in Chrono independent of a particular implementation (e.g., the Bullet-based collision detection or the Chrono-internal multicore collision detection system), both in term of collision models and collision systems. The refactored Chrono code synchronizes the API for specifying collision and visualization shapes and models, as well as the API for creating and associating collision and visualization systems. 

The main code architecture changes and resulting API changes are as described below.

**Basic geometric shapes**

The set of basic geometric shapes and associated class hierarchy (see [src/chrono/geometry/](https://github.com/projectchrono/chrono/tree/main/src/chrono/geometry)) was updated for consistency and to allow use as common low-level primitives for both collision and visualization shapes. The various basic geometric shapes inherit from `ChLine`, `ChSurface`, and `ChVolume` for 1-D, 2-D, and 3-D geometry, respectively. Each class encapsulates the geometric data necessary to completely describe that corresponding shape and implements methods specific to its manifold dimension (1, 2, or 3).

**Collision shapes**

This refactoring introduces classes for collision shapes, including both primitive shapes (e.g., `ChCollisionShapeSphere`) as well as compound objects (e.g., `ChCollisionShapeTriangleMesh`).
See [src/chrono/collision/](https://github.com/projectchrono/chrono/tree/main/src/chrono/collision).
In general, these objects wrap a basic geometric shape to specify the collision shape geometry, optionally with some additional collision-specific information (e.g., the radius of a sphere-swept collision surface). All Chrono collision shapes contain a contact material (of type `ChMaterialSurface`) which are combined into composite contact material properties for each colliding pair. All Chrono collision shapes are generic, in that they are independent of a particular collision detection implementation. 

**Visual shapes**

Simultaneously with the refactoring of collision detection in Chrono, the names of visual shapes were changed for consistency with corresponding collision shapes. 
See [src/chrono/assets/](https://github.com/projectchrono/chrono/tree/main/src/chrono/assets).

This renaming follows the pattern `ChSphereShape` -> `ChVisualShapeSphere`.

**Collision models**

A collision model is a collection of collision shapes with associated transforms (the pose of the shape within the model). A collision model is populated by adding shapes with optional transforms. For example,
```cpp
  auto ct_model = chrono_types::make_shared<ChCollisionModel>();
  auto ct_sphere = chrono_types::make_shared<ChCollisionShapeSphere>(ct_mat1, radius);
  auto ct_box = chrono_types::make_shared<ChCollisionShapeBox>(ct_mat2, length, width, height);
  ct_model->AddShape(ct_sphere, ChFrame<>());
  ct_model->AddShape(ct_box, ChFrame<>(ChVector<>(1,1,1), QUNIT));
```
Chrono collision models are generic, in that they are independent of a particular collision detection implementation. The function `ChCollisionModel::BuildModel()` was eliminated, as processing of generic collision shapes and models by a concrete collision detection system is deferred to a later time (namely, at initialization of the collision system).  The function `ChCollisionModel::ClearModel()`, now renamed `ChCollisionModel::Clear()` still exists for special uses; in a typical user code, there is no need to call this function before populating the model with collision shapes.

**Rigid body creation**

A rigid body is created with no collision model by default. A collision model can optionally be attached to a rigid body (in fact, the collision model is managed by the parent class `ChContactable`:
```cpp
  auto body = chrono_types::make_shared<ChBody>();
  body->AddCollisionModel(ct_model);
```
The collision model on a rigid body is assumed to be positioned at the body reference frame (which coincides with the body center of mass for a `ChBody` object, but may be non-centroidal for a `ChBodyAuxRef`).

Note that a body constructor need not specify anymore a "collision type". Similarly, the functions `ChSystem::NewBody` were obsoleted. With the current refactoring, a rigid body is independent of a particular collision detection system implementation.

For convenience, an alternative way of populating shapes in the collision model of a `ChContactable` is through the convenience function `ChContactable::AddCollisionShape`. This function can be called multiple times. A container collision model is created, as needed, the first time a collision shape is specified. The code snippets shown above can be thus be replaced with the following equivalent code:
```cpp
  auto body = chrono_types::make_shared<ChBody>();
  auto ct_sphere = chrono_types::make_shared<ChCollisionShapeSphere>(ct_mat1, radius);
  auto ct_box = chrono_types::make_shared<ChCollisionShapeBox>(ct_mat2, length, width, height);
  body->AddCollisionShape(ct_sphere, ChFrame<>());
  body->AddCollisionShape(ct_box, ChFrame<>(ChVector<>(1,1,1), QUNIT));
```

In accordance with these changes, all `ChBodyEasy***` classes were modified to remove from their constructors the last argument specifying a particular collision detection implementation.

After this refactoring, the specification of a collision model closely parallels the creation of a visualization model. For example,
```cpp
  auto cshape = chrono_types::make_shared<ChCollisionShapeBox>(cmat, Xsize, Ysize, Zsize);
  body->AddCollisionShape(cshape);
  body->SetCollide(true);
  
  auto vshape = chrono_types::make_shared<ChVisualShapeBox>(Xsize, Ysize, Zsize);
  body->AddVisualShape(vshape);
```

The function `ChContactable::GetCollisionModel` still exists and can be used to access the collision model of a body *after* it was created and attached to the body (this may be required to set optional parameters on the collision model, such as collision envelope, collision family, or collision family masks).

Finally, note that the function `BuildModel` was obsoleted as there is no need anymore to indicate the end of specification of a collision model; indeed, processing of the generic collision models now occurs at a later time, during initialization of the collision detection system (see below).

**Creation and association of a collision system**

By default, a Chrono physics system has no associated collision system. To enable collision detection and contact force interaction in a Chrono simulation, a collision system (`ChCollisionSystemBullet`, `ChCollisionSystemMulticore`, or potentially some other 3rd-party collision detection system) must be created and associated to the `ChSystem`. This can be done as follows:
```cpp
  auto coll_sys = chrono_types::make_shared<ChCollisionSystemBullet>();
  // set parameters specific to the concrete collision system implementation
  sys->SetCollisionSystem(coll_sys);
```
Alternatively, one of the two collision systems currently available in Chrono can be associated using:
```cpp
  sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
```
or
```cpp
  sys->SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
```
If setting a collision system by type, the user can use `ChSystem::GetCollisionSystem` to access the underlying collision system in order to modify its settings or parameters.

Processing of all collision models specified for physics items in a Chrono system is performed (implementation-specific) during initialization of the collision system. This can be done by explicitly invoking `ChCollisionSystem::Initialize()` after all collision models have been specified and before performing any type of physics analysis or simulation.  The `Initialize` function invokes the `BindAll` method of a particular collision system implementation.  In most cases, the `ChCollisionSystem::Initialize()` method need not be explicitly invoked by the user as this is done automatically internally to Chrono before start of an analysis or simulation (and only once).

In addition to `BindAll`, a concrete collision system implementation also provides a function `BindItem` which can be used to request the collision system to process the collision model of a Chrono physics item after the collision system was initialized (for example, in situations where bodies are created at run-time).



## [Changed] Application of terrain forces to vehicle systems

Chrono offers several mechanism for applying external forces to rigid bodies in a multibody system. The first one, and arguably the easiest to implement in user code, relies on so-called accumulators for an external force an moment (accumulated as a resultant wrench at the body center of mass). It is the responsibility of the user to clear the body accumulator before loading updated forces and torques that will be applied next (e.g., over the next dynamics step). While simple to use, this approach is also fragile and a potential source of mistakes; indeed, there is no way to control if the same body accumulators are not being used simultaneously in different parts of the code.  Other mechanisms for applying external forces and torques are (i) creating objects of type `ChForce` (which can represent either a force or a torque) and associating an arbitrary number with any rigid body; and (ii) using objects of type `ChLoad` which associate a so-called "loadable" (e.g., a rigid body or an FEA node) with a load (concentrated, surface-distributed, or volumetric) and managing them in so-called "load containers" in the underlying Chrono system.

Because of the limitations and potential pitfalls of the accumulator approach, this is best left only for use in user code.  As such, all modeling elements in Chrono::Vehicle were switched to using loads and load containers. In the case of vehicle systems, these external loads represent the action of the terrain on the vehicle running gear (wheel spindles or track shoes, for wheeled and tracked vehicles, respectively).

As part of this change, the API for synchronizing the dynamic simulation of tracked vehicles at the beginning of a time step was simplified. Indeed, when using any of the available Chrono terrain systems (rigid or deformable) in a monolithic simulation setting, the interaction between terrain and track shoes leverages the underlying Chrono collision and contact system. As such, there is no need for the user to explicitly pass null terrain interaction forces which were eliminated from the signature of `ChTrackedVehicle::Synchronize` function.  The version that takes lists of such terrain forces (one per track shoe) is still available, for use in co-simulation (such as the Chrono::Vehicle terrain-vehicle co-simulation framework).

## [Changed] Modifications to the HHT integrator

As part of an ongoing set of changes to the implicit integrator based on the Hilber-Hughes-Taylor (HHT) method, `ChTimestepperHHT` was modified to eliminate the so-called "position" formulation (which had no proper theoretical support and was anyway not appropriate for systems that included bodies or nodes with rotational degrees of freedom). The current implementation, only provides the acceleration-level formulation suitable for the 2nd order multibody equations of motion. 

A numerical estimate of the rate of convergence for the underlying Newton solver is now evaluated internally (note that this convergence rate estimate can be calculated only after the third iterations; as such, a value of 1 is set for the first two iterations). The last convergence rate estimate is user-accessible through the `GetEstimatedConvergenceRate` function; together with the reported number of Newton iterations during the last integration step, this can be monitored in user code to provide an indicator of possible numerical difficulties in solving the system dynamics.

## [Added] Modeling hydraulic circuit elements and hydraulic actuators

Initial support was added for modeling elements of hydraulic circuits, including hydraulic pistons, directional valves, and throttle valves. These physics components are modeled with underlying dynamics described by ODEs based on the so-called lumped fluid approach. Two models of hydraulic actuators are also provided. The first one, `ChHydraulicActuator2` uses a hydraulic circuit with two volumes composed of a pump, a tank, a hydraulic cylinder, and a directional valve connected with two hoses. The second actuator, `ChHydraulicActuator3` models a hydraulic circuit with three volumes and also includes a throttle valve (as well as an additional hose). The hydraulic actuators are controlled by providing an actuation function which defines the desired (reference) spool position of the directional valve as a function of time; this reference, specified through a `ChFunction` object, can be either pre-defined for the time interval of interest or else adjusted interactively (for example, using a `ChFunction_Setpoint` that is updated externally from some user input). 

The underlying dynamics of the hydraulic actuator models are described as ODEs (for the current valve spool position and for the relevant pressures in the hydraulic circuit) and are implemented based on the `ChExternalDynamics` functionality.

Hydraulic modeling components can be used coupled with a Chrono mechanical system in a monolithic simulation, or else co-simulated. These two options are illustrated with a simple model of a hydraulically actuated crane in `demo_MBS_hydraulic_crane` and `demo_MBS_hydraulic_crane_cosim`, respectively.

If used in a tight coupling with a Chrono multibody system, a `ChHydraulicActuator` is connected between two points on two different bodies, e.g.,
```cpp
  auto actuator = chrono_types::make_shared<ChHydraulicActuator2>();
  actuator->SetInputFunction(actuation);
  actuator->Cylinder().SetInitialChamberLengths(0.221, 0.221);
  actuator->Cylinder().SetInitialChamberPressures(3.3e6, 4.4e6);
  actuator->DirectionalValve().SetInitialSpoolPosition(0);
  actuator->Initialize(ground, crane, true, attachment_ground, attachment_crane);  // connect two bodies
  sys.Add(actuator);
```
In this case, the initial and current actuator length is inferred from the states of the connected bodies and the distance between the connection points, while the actuator forces are directly applied to the connected bodies.

If used in a co-simulation setting, the actuator is initialized stand-alone:
```cpp
  auto actuator = chrono_types::make_shared<ChHydraulicActuator2>();
  actuator->SetInputFunction(actuation);
  actuator->Cylinder().SetInitialChamberLengths(0.221, 0.221);
  actuator->Cylinder().SetInitialChamberPressures(3.3e6, 4.4e6);
  actuator->DirectionalValve().SetInitialSpoolPosition(0);
  actuator->SetActuatorInitialLength(s0);
  actuator->Initialize();                                                        // initialize stand-alone
  sys.Add(actuator);
```
In this case, the current actuator length is provided from the outside, while the force generated by the actuator can be extracted with the `ChHydraulicActuatorBase::GetActuatorForce` function, thus allowing a force-displacement co-simulation setup.

## [Added] Support for modeling components with internal dynamics (ODE)

The new base class `ChExternalDynamics` allows modeling and inclusion in a Chrono system of a physics item that carries its own dynamics, described as a set of Ordinary Differential Equations (ODE). The states of such components are appended to those of the containing system and are integrated simultaneously with the system's equations of motion. These states can be accessed and used coupled with other components.

A user-provided modeling element inherits from `ChExternalDynamics` and defines the ODE initial value problem by implementing, at a minimum, the functions `SetInitialConditions` (to provide the ODE initial conditions) and `CalculateRHS` (to provide the ODE right-hand side function). Optionally, a derived class may also implement `CalculateJac` to provide the Jacobian of the right-hand side function with respect to the ODE states. The Jacobian is used only is the physics component is declared as stiff (by overriding the function `IsStiff`); if a Jacobian function is not provided, a finite-difference approximation is used.

This mechanism can be used to include external, black-box dynamics components into a Chrono simulation (e.g., controllers, actuators, ADAS vehicle components, etc.) and will be extended in the future to also support components with dynamics described as Differential Algebraic Equation (DAE) systems.

A simple illustration of using this new feature is provided in `demo_MBS_external_dynamics` for solving non-stiff and stiff versions of the Van der Pol oscillator.  The full definition of the user-provided derived class in that case is:
```cpp
class VanDerPolODE : public ChExternalDynamics {
  public:
    VanDerPolODE(double mu) : m_mu(mu) {}

    virtual int GetNumStates() const override { return 2; }

    virtual bool IsStiff() const override { return m_mu > 10; }

    virtual void SetInitialConditions(ChVectorDynamic<>& y0) override {
        y0(0) = 2.0;
        y0(1) = 0.0;
    }

    virtual void CalculateRHS(double time,                 // current time
                              const ChVectorDynamic<>& y,  // current ODE states
                              ChVectorDynamic<>& rhs       // output ODE right-hand side vector
                              ) override {
        rhs(0) = y(1);
        rhs(1) = m_mu * (1 - y(0) * y(0)) * y(1) - y(0);
    }

    virtual bool CalculateJac(double time,                   // current time
                              const ChVectorDynamic<>& y,    // current ODE states
                              const ChVectorDynamic<>& rhs,  // current ODE right-hand side vector
                              ChMatrixDynamic<>& J           // output Jacobian matrix
                              ) override {
        // Do not provide Jacobian information if problem not stiff
        if (!IsStiff())
            return false;

        // Generate analytical Jacobian
        J(0, 0) = 0;
        J(0, 1) = 1;
        J(1, 0) = -2 * m_mu * y(0) * y(1) - 1;
        J(1, 1) = m_mu * (1 - y(0) * y(0));
        return true;
    }

  private:
    double m_mu;
};
```


## [Changed] Renamed SPHTerrain and RCCar vehicle classes

For consistency, better suited names were given to the following classes:
- `SPHTerrain` was renamed to `CRMTerrain` (deformable terrain using the Continuous Representation Model, an SPH-based granular formulation)
- `RCCar` was renamed to `ARTcar` (the Autonomy Research Testbed car)

## [Changed] Moved drive mode to automatic transmissions

The concept of a drive mode was moved from `ChTransmission` to `ChAutomaticTransmission` as it is something that only exists for automatic transmissions. This is an API change.

## [Changed] Transmission gear numbering

Reverse gear is now indicated as -1, making room for a neutral gear as 0. Positive numbers are still forward gears. This is a semantic change to the existing API so please review your code as your IDE will most likely not pick up on it. Added to the API is a method to return the highest (forward) gear that is available.

## [Added] Redundant constraints remover
It is quite common to spot models, even in Chrono demos, where the number of constraints are even greater than the number of variables. While this is allowed in Chrono systems, it should be considered a bad practice. Redundant constraints unnecessarily increase the size of the problem, lead to noisy measurements of the link reactions, cause instability to direct solvers.  
Taking care of adding _only_ the required number of constraints is - and always will be - the best option for the user. However, whenever this approach might be too tedious or impractical, it is now possible to ask the system to get rid of those redundant constraints by calling:

`system.RemoveRedundantConstraints()`

It is recommended to:
- set the model to a generic configuration before the call, since there might be cases in which the redundancy of the constraints is due to a particular system configuration;
- initially set the `verbose` to `true` to double check which constraints have been removed.


## [Changed] Serialization expanded and improved
Serialization is now capable of storing and loading back entire `ChSystem`s consistently. Available classes include rigid bodies along with their visual assets (excluding ChVisualShapeFEA) and collision models, links (both ChLinkMate and ChLinkLock families), shafts, system solvers and collision systems. More classes will become available in the next future.

An additional macro called `CH_UPCASTING` now allows to properly handle those classes with multiple inheritance: if a class, *or any of its parent classes*, shows multiple inheritance it is strongly recommended to specify its inheritance scheme with the new `CH_UPCASTING` macro:
```
CH_UPCASTING(Derived, Base1)
CH_UPCASTING(Derived, Base2)
```
Assuming a more complex scheme, e.g.
     C1->D1
    /
A->B
    \
     C2->D2->E
```
CH_UPCASTING(A, B)
CH_UPCASTING(B, C1)
CH_UPCASTING(C1, D1)
CH_UPCASTING(B, C2)
CH_UPCASTING(C2, D2)
CH_UPCASTING(D2, E)
```
Further insights can be found in the documentation of the `CH_UPCASTING` macro. An additional `CH_UPCASTING_SANITIZED` macro is offered for those classes whose type contains characters not valid for a class name. For example `ChContactable_1vars<6>` is handled through the following:  
`CH_UPCASTING_SANITIZED(ChBody, ChContactable_1vars<6>, ChBody_ChContactable_1vars_6)`
 

## [Changed] Rewrite of Pac02 handling tire model

Some of the salient characteristic of the updated Pac02 handling tire model (implemented in the `ChPac02Tire` class) are:
- performs only steady state calculations.
- Fx and Fy can be combined by the Pacejka cosine weighting functions (requires specification of accurate coefficients). 
- the friction ellipsis code has been removed (if the approach based on the friction ellipsis combination method is acceptable, it is better to use the TMEasy or TMsimple tire models which are much simpler and offer the same level of accuracy).
- Pac02 model parameters can be set directly as before, but now can also be specified through an ADAMS/Car-compatible `TIR` file. Note that such TIR files may contain data for alternate tire models (such as Fiala or Pac89); if provided such a file, a Pac02 tire will *not* be initialized.

Setting Pac02 tire parameters through the C++ API is done as before. For example,
```cpp
  m_par.UNLOADED_RADIUS = 0.345;
  m_par.LFZO = 1.0;
```
Note that the names of member variables in the `MFCoeff` structure `m_par` are now in all-caps for consistency with the format of `TIR` files.

The concrete tire subsystem `Pac02Tire` class reads a full specification of a Chrono Pac02 tire from a `JSON` file. There are two possibilities:
1. Referencing a `TIR` file. For example:
   ```json
   {
    "Name": "Magic Formula Tire from ADAMS/Car TIR file",
    "Type": "Tire",
    "Template": "Pac02Tire",
    "Mass": 16.0,
    "Inertia": [
        1.021213842086728,
        1.828238395872898,
        1.021213842086728
    ],
    "TIR Specification File" : "VW_microbus/json/mf_185_80R14.tir",
    "Coefficient of Friction": 0.8,
    "Visualization": {
        "Mesh Filename Left":  "VW_microbus/van_tire.obj",
        "Mesh Filename Right": "VW_microbus/van_tire.obj",
        "Width": 0.185
    }
   }
   ```
2. Explicitly setting all tire parameters. For example:
   ```json
   {
    "Name": "Magic Formula Tire from parameters",
    "Type": "Tire",
    "Template": "Pac02Tire",
    "Mass": 16.0,
    "Inertia": [
        1.021213842086728,
        1.828238395872898,
        1.021213842086728
    ],
    "Coefficient of Friction": 0.8,
    "Use Mode" : 3,
    "Dimension": {
        "Unloaded Radius": 0.376,
        "Width": 0.185,
        "Aspect Ratio": 0.85,
        "Rim Radius": 0.1778,
        "Rim Width": 0.17
    },
   "Vertical": {
        "Vertical Stiffness": 332736.8,
        "Vertical Damping": 2307.3,
        "Nominal Wheel Load": 4700.0
    },
    "Scaling Factors": {
        "LFZO" : 1,                         // Scale factor of nominal (rated) load
        "LCX" : 1,                          // Scale factor of Fx shape factor
        "LMUX" : 1,                         // Scale factor of Fx peak friction coefficient
        "LEX" : 1,                          // Scale factor of Fx curvature factor
    // etc...
        "LKYG" : 1,
        "LCZ" : 1                           // Scale factor of vertical stiffness
    },
    "Longitudinal Coefficients": {
        "PCX1" : 1.5587,                    // Shape factor Cfx for longitudinal force         
        "PDX1" : 1.09,                      // Longitudinal friction Mux at Fznom         
        "PDX2" : -0.079328,                 // Variation of friction Mux with load         
        "PDX3" : 9.9376e-006,               // Variation of friction Mux with camber         
    // etc...
        "PTX2" : -0.0014739,                // Variation of SigKap0/Fz with load         
        "PTX3" : 0.03631                    // Variation of SigKap0/Fz with exponent of load         
    },
    "Lateral Coefficients": {
        "PCY1" : 1.4675,                    // Shape factor Cfy for lateral forces         
        "PDY1" : 0.94002,                   // Lateral friction Muy         
        "PDY2" : -0.17669,                  // Variation of friction Muy with load         
        "PDY3" : -0.69602,                  // Variation of friction Muy with squared camber         
    // etc...
        "RVY6" : 0,                         // Variation of Svyk/Muy*Fz with atan(kappa)         
        "PTY1" : 1.8473,                    // Peak value of relaxation length SigAlp0/R0         
        "PTY2" : 1.9465                     // Value of Fz/Fznom where SigAlp0 is extreme         
    },
    "Aligning Coefficients": {
        "QBZ1" : 9.2824,                    // Trail slope factor for trail Bpt at Fznom         
        "QBZ2" : -2.6095,                   // Variation of slope Bpt with load         
        "QBZ3" : -0.86548,                  // Variation of slope Bpt with load squared         
        "QBZ4" : -0.16332,                  // Variation of slope Bpt with camber         
        "QBZ5" : -0.35511,                  // Variation of slope Bpt with absolute camber         
        "QBZ9" : 13.946,                    // Slope factor Br of residual torque Mzr         
        "QBZ10" : 0,                        // Slope factor Br of residual torque Mzr         
    // etc...
        "SSZ1" : 0.026243,                  // Nominal value of s/R0: effect of Fx on Mz         
        "SSZ2" : -0.013391,                 // Variation of distance s/R0 with Fy/Fznom         
        "SSZ3" : 0.3923,                    // Variation of distance s/R0 with camber         
        "SSZ4" : -0.16022,                  // Variation of distance s/R0 with load and camber         
        "QTZ1" : 0.2,                       // Gyration torque constant         
        "MBELT" : 3.5                       // Belt mass of the wheel         
    },
    "Overturning Coefficients": {
        "QSX1" : 0,                         // Lateral force induced overturning moment         
        "QSX2" : 0,                         // Camber induced overturning couple         
        "QSX3" : 0                          // Fy induced overturning couple         
    },
    "Rolling Coefficients": {
        "QSY1"                     : 0.01,  // Rolling resistance torque coefficient         
        "QSY2"                     : 0,     // Rolling resistance torque depending on Fx         
        "QSY3"                     : 0,     // Rolling resistance torque depending on speed         
        "QSY4"                     : 0      // Rolling resistance torque depending on speed ^4         
    },
    "Visualization": {
        "Mesh Filename Left":  "VW_microbus/van_tire.obj",
        "Mesh Filename Right": "VW_microbus/van_tire.obj",
        "Width": 0.185
    }
   }
   ```

Notes:
- not all masses and inertia values are read from the `TIR` file and as such must be set separately. This is because the magic formula has seen numerous updates over the years and some specification files include inertia properties while other do not.
- `TIR` files may include data in units other than SI. The Chrono parser in `Pac02Tire` applies the appropriate conversions.
- when specifying tire parameters explicitly (option 2 above), all units **must** be SI (fortunately, most Pac02 parameters are non-dimensional).
- if a parameter is not explicitly set in the JSON file, it is set to a default value of `0.0`; similarly, scaling factors not explicitly defined in the JSON file are set to a default value of `1.0`.

## [Added] New URDF parser

The miscellaneous parsers provided with Chrono have been reorganized in a separate module, Chrono::Parsers. This module (and associated library) include the previous OpenSim and Adams parsers (previously part of the core Chrono library, as well as the Python parser (previously a separate library built together with the PyChrono wrapper libraries). In addition, the Chrono::Parsers module has a new parser which can populate a Chrono system with a mechanism specified through a [URDF](http://wiki.ros.org/urdf]) (Unified Robotics Description Format) file.

ChParserURDF is implemented based on the canonical ROS URDF parser, `urdfdom` and supports all modeling elements that can be specified through URDF. These include bodies and joints (revolute, prismatic, fixed, or free), visualization geometry, and collision geometry. URDF is limited to specifying only open-loop mechanisms, but additional joints can be added to the Chrono system once the input URDF file was parsed and processed.

Some of the more important capabilities of the ChParserURDF parser are:
- enabling specific joints as actuated (i.e., create Chrono motors instead of kinematic joints);
- support for different types of actuation (position/angle, linear speed/angular speed, or force/torque, depending on whether using a linear or a rotation motor);
- specification of different contact materials on different bodies;
- support for different interpretations of collision meshes (as triangular meshes, convex hulls, or node clouds);
- support for arbitrary actuation functions (on joints converted to Chrono motors).

In addition, a utility class (`ChRobotActuation`) was implemented to allow actuation of robot motors using interpolated data from files. This actuator class allows specifying a series of different phases for a generic robotic mechanism, including phases for assuming a start pose, the cycle phase itself, and a stopping phase to reach a rest pose. The `ChRobotActuation` allows definition of a custom callback for user-defined actions at each phase transition.

To build the Chrono URDF parser when the Chrono::Parsers module is enabled (set `ENABLE_MODULE_PARSERS` to `ON` during CMake configuration), several dependency libraries must be provided. For convenience, bat and shell scripts (for Windows and Linux, respectively) are provided in the Chrono distribution (under `contrib/build-scripts/urdf`).

Two example URDF models are provided: the R2D2 model from the ROS [URDF tutorial](http://wiki.ros.org/urdf/Tutorials/Building%20a%20Visual%20Robot%20Model%20with%20URDF%20from%20Scratch) and the previously available RoboSimian robot.

See `demo_PARSER_URDF` for an illustration of reading and visualizing a robot specified through URDF. See `demo_PARSER_URDF_RoboSimian` for a more complex example of building and actuating a robot specified through URDF.

## [Added] Support for STL 3D file format

We have added support for creating a triangular mesh (`ChTriangleMeshConnected`) from a **binary** STL () file. This is implemented through the functions `ChTriangleMeshConnected::LoadSTLMesh()` and `ChTriangleMeshConnected::CreateFromSTLFile()`.

Even though the STL format uses a redundant representation in which vertices are replicated for each mesh face, the Chrono reader functions collapse identical vertices, thus providing a minimal mesh representation and connectivity information.

## [Changed] Definition and use of primitive geometric shapes

Specification of low-level geometric shapes and their use as collision and visualization shapes was changed for consistency and a more intuitive API.  The main changes can be described as follows:
  - Geometric shapes with a directional axis (e.g., cylinder, cone, capsule) are always aligned with the Z axis.
  - Size information is now provided through more intuitive quantities (full lengths for a box sides, axis lengths for an ellipsoid, radius and length for a cylinder or a cone, etc).
    Notable exceptions are:
      - a sphere is specified by its radius,
      - a capsule is specified by a radius and the length of its cylindrical portion.
  - Geometric data for a shape contains no information on pose of that shape when used as a collision or visualization shape.  A transform (position and orientation) is specified only when a geometric shape is included in a visualization model or in a collision model. In particular, the specification of a cylinder by the coordinates of its end cap center points was removed. However, convenience functions are provided to facilitate this approach to constructing a cylindrical shape (see below).
  - For classes derived from `ChVisualShape` we provide constructors that take relevant arguments specifying the shape size; as such, access to the low-level underlying geometry (through the `GetGeometry()` functions) is needed only in very special situations.

While these changes affected a lot of the Chrono code base, user code must be updated only in a relatively few places:
  - Specification of `ChVisualShape` objects and inclusion in a visual model:

    Old code (visualization cylinder along Y axis):
    ```cpp
    auto cyl = chrono_types::make_shared<ChCylinderShape>();
    cyl->GetCylinderGeometry().p1 = ChVector<>(2, -0.2, 0);
    cyl->GetCylinderGeometry().p2 = ChVector<>(2, 0.5, 0);
    cyl->GetCylinderGeometry().rad = 0.3;
    cyl->AddMaterial(orange_mat);
    body->AddVisualShape(cyl);
    ```
    New code:
    ```cpp
    auto cyl = chrono_types::make_shared<ChCylinderShape>(0.3, 0.7);
    cyl->AddMaterial(orange_mat);
    body->AddVisualShape(cyl, ChFrame<>(ChVector<>(2, 0.15, 0), Q_from_AngX(CH_C_PI_2)));
    ```

  - Addition of primitive collision shapes to a collision model:
  
    Old code (collision cylinder along Y axis):
    ```cpp
    object->GetCollisionModel()->ClearModel();
    object->GetCollisionModel()->AddCylinder(object_mat, radius, radius, hlen, ChVector<>(0), ChMatrix33<>(1));
    object->GetCollisionModel()->BuildModel();
    ```
    New code:
    ```cpp
    object->GetCollisionModel()->ClearModel();
    object->GetCollisionModel()->AddCylinder(object_mat, radius, 2 * hlen, ChVector<>(0), Q_from_AngX(CH_C_PI_2));
    object->GetCollisionModel()->BuildModel();
    ```

  - Creation of a `ChBodyEasyCylinder`:

    Old code:
    ```cpp
    auto body = chrono_types::make_shared<ChBodyEasyCylinder>(radB, 0.4, 1000, true, false, mat);
    ```
    New code:
    ```cpp
    auto body = chrono_types::make_shared<ChBodyEasyCylinder>(geometry::ChAxis::Y, radB, 0.4, 1000, true, false, mat);
    ```

Consult the various Chrono demos for examples of specifying visualization and collision shapes using the new API.

For convenience, the following mechanisms are provided to construct cylinders when the locations of the end cap centers are known:
  - visualization cylinder shape defined through its end caps -- construct a helper `ChLineSegment` object:
  ```cpp
  geometry::ChLineSegment seg(ChVector<>(0, -(hl - 0.2) * sina, (hl - 0.2) * cosa),
                              ChVector<>(0, -(hl + 0.2) * sina, (hl + 0.2) * cosa));
  auto cyl_2 = chrono_types::make_shared<ChCylinderShape>(0.3, seg.GetLength());
  ground->AddVisualShape(cyl_2, seg.GetFrame());
  ```       
  - collision cylinder shape defined through its end-caps -- use the alternative version of `ChCollisionModel::AddCylinder`:
  ```cpp
  bool AddCylinder(                                   //
        std::shared_ptr<ChMaterialSurface> material,  ///< surface contact material
        double radius,                                ///< radius
        const ChVector<>& p1,                         ///< first end point
        const ChVector<>& p2                          ///< second end point
    );
  ```
  
In conjunction with the above changes to the basic primitive shapes, several other updates were made for a more consistent and intuitive API:
  - all utility functions defined in `utils::ChUtilsCreators.h` were updated to follow the new conventions.
  - the utility function `utils::AddBoxContainer` was modified to construct a box volume with given dimensions centered at the origin of the provided reference frame (previously, the center of the "bottom" wall was at the frame origin).
  - the utility function `fsi::AddBoxContaionerBCE` (previously named `fsi::AddContainerBCE`) was modified to follow the same convention as above.

For users of the `Chrono::Vehicle` module, note that these changes **do not** affect use of any of the vehicle subsystem templates nor do they require any changes to JSON specification files.

## [Changed] Chrono::Vehicle engine and transmission templates

New Chrono::Vehicle templates for the engine and transmission subsystems replace the old powertrain template. The new templates maintain the same modeling capabilities, but allow more flexibility in mixing and matching different models of engines with different transmission models. The coupling between an engine and a transmission is done at the motor shaft, with the engine providing the torque on this shaft and the transmission specifying the angular speed of the shaft. For interfacing with the vehicle system, an aggregate class, ChPowertrainAssembly, manages an engine and transmission and intermediates the coupling with a driveline vehicle subsystem through the driveshaft connecting the transmission to the driveline.

The following engine templates are available:
  - ChEngineShafts - template for modeling an engine using 1-D shaft elements and engine torque-speed maps including maps for engine losses.
  - ChEngineSimpleMap - template for a kinematic engine model based on torque-speed maps.
  - ChEngineSimple - template for a kinematic engine model based on a linear torque-speed dependency.

The following templates for automatic transmissions are available:
  - ChAutomaticTransmissionShafts - template for modeling an automatic transmission using 1-D shaft elements and a torque converter specified through the capacity factor and torque ratio maps.
  - ChAutomaticTransmissionSimpleMap - template for a kinematic model of an automatic transmission using shift maps.

Any of the above engine models can be coupled with either transmission model, as well with any Chrono::Vehicle driveline model (for either a wheeled or tracked vehicle).

While currently only templates for automatic transmissions are implemented, the new code design allows introduction of manual transmissions which will be implemented at a later date.

This code change requires modifications to any existing vehicle model, whether specified through a set of C++ classes providing concrete instantiations of various subsystem templates or else specified through a set of JSON files. Consult the vehicle models in the Chrono::Vehicle models library and the sample JSON specification files distributed with Chrono.


## [Added] New generic template for wheeled suspension subsystems

A new Chrono::Vehicle template for modeling a wheeled vehicle suspension was added. The `ChGenericWheeledSuspension` class permits definition of a suspension subsystem with arbitrary, user-defined topology and sets of bodies, joints, and spring-damper elements. The only elements assumed to always exist in a suspension subsystem are the two spindles and the two axle shafts which connect the spindles to a driveline. A companion class, `GenericWheeledSuspension` allows definition of an arbitrary suspension subsystem based on a JSON specification file. 

In this new template, modeling elements (bodies, joints, TSDAs, and RSDAs) are identified by their names. Positions and orientations are expected to be expressed relative to the suspension subsystem reference frame (except for collision and visualization shapes which must be provided relative to the associated physical modeling element). Any of the physical elements present in a suspension subsystem can be marked as "mirrored" or "non-mirrored"; in the former case, only the element on the left side (positive y) must be defined and two Chrono modeling elements are created, mirrored with respect to the x-z plane. Joints and spring-damper elements (TSDAs or RSDAs) can be connect any two bodies in the subsystem, as well as a suspension body to the chassis, a possible sub-chassis susbsystem, or a possible steering mechanism link. `ChGenericWheeledSuspension` provides a mechanism for identifying these three special bodies that are external to the suspension subsystem.

This new template allows for more flexibility in defining non-standard or concept suspension subsystems without the restrictions imposed by the existing Chrono::Vehicle suspension templates (in terms of the number of bodies, joints, force elements, and their connectivity). In fact, any of the existing suspension templates can be replicated in the new framework and two examples are provided: the `HMMWV_DoubleWishboneFront_replica.json` file contains an exact replica of the HMMWV front double wishbone suspension defined in `HMMWV_DoubleWishboneFront.json`, while `UAZBUS_FrontSAELeafspringAxle_replica.json` replicates the front suspension defined in `UAZBUS_FrontSAELeafspringAxle.json`; the latter example illustrates the definition of a suspension subsystem that includes both mirrored and non-mirrored components.

See `demo_VEH_WheeledVehicle` and `demo_VEH_SuspensionTestRig` which can be modified appropriately to use a HMMWV or UAZ vehicle with the new suspension specifications.

## [Changed] CMake configuration and utility build scripts

For consistency, the following changes were made to some of the Chrono CMake configuration scripts:
  - Chrono::Irrlicht module: `IRRLICHT_INSTALL_DIR` replaces the old IRRLICHT_ROOT
  - Chrono::Multicore module: `BLAZE_INSTALL_DIR` replaces the old BLAZE_DIR
  - Chrono::Vehicle module: `IRRKLANG_INSTALL_DIR` and `IRRKLANG_LIBRARY` replace the old CH_IRRKLANG_SDKDIR and CH_IRRKLANGLIB, respectively
  - Chrono::Synchrono module: `fastrtps_INSTALL_DIR` replaces the old fastrtps_ROOT
  - Chrono::OpenGL module: finding the necessary GL dependencies (GLEW and GLFW) now relies on CMake project configuration scripts for these libraries. As such, unless automatically detected, the user must set the CMake variables `GLEW_DIR` and `GLFW3_DIR`. For systems where default packages for GLEW and GLFW do *not* install their CMake project configuration scripts (e.g., Ubuntu), see below for information on building these libraries from sources.  For the headers-only GLM dependency, the user must set `GLM_INCLUDE_DIR`.

To help the configuration of certain Chrono modules, we added several scripts (for both Windows and Linux) to build dependencies from sources. The following scripts are available under contrib/build-scripts:
  - `opencrg/buildOpenCRG.bat` and `opencrg/buildOpenCRG.sh` can be used to build and install the OpenCRG library. Optionally, the script can first download the sources for version 1.1.2 of OpenCRG from a GitHub repository.
  - `opengl/buildGL.bat` and `opengl/buildGL.sh` can be used to build and install the GLEW, GLFW, and GLM dependencies for Chrono::OpenGL and Chrono::Sensor. The sources for these libraries are (optionally) downloaded from their respective SourceForce repositories. These scripts configure, build, and install all 3 necessary GL libraries under a common user-specified directory.
  - `vsg/buildVSG.bat` and `vsg/buildVSG.sh` can be used to build and install all dependencies required for the Chrono::VSG module. Their sources can be optionally be downloaded from their respective GitHub repositories. These scripts are provided as a more flexible and robust alternative to the vsgFramework approach to installing the necessary VSG dependencies. The buildVSG scripts install all necessary VSG libraries (VulkanSceneGraph, vsgXchange, vsgImGui, ImGui, ImPlot, vsgExamples, and assimp) under a common, user-specified directory.
Follow the instructions listed in comments at the top of each one of the above build scripts.

Finally, the scripts `buildChrono.bat` (for Windows), `buildChrono.sh` (for Linux), and `buildChronoMac.sh` (for MacOS) are provided as examples of CMake configuration for the various Chrono modules. They should be copied to a different directory and modified to reflect the setup on the user machine and to enable only those Chrono modules of interest. When executed, these scripts run the CMake configuration of Chrono and generate the files for building the Chrono libraries, as appropriate on each platform.


## [Added] SPHTerrain - continuum representation method for deformable terrain

A new Chrono::Vehicle terrain class, SPHTerrain, was added to model deformable terrain using the Continuum Representation Method (CRM), an SPH-based formulation that leverages the Chrono::FSI module.  An SPHTerrain can be created from data files with positions of SPH particles and BCE markers read from data files (these positions are assumed to be provided on an integer grid, in multiples of the initial separation of SPH particles) or from a height-map image file.  In addition, this type of terrain permits definition of rigid obstacles that may be embedded, partially or fully, in the terrain volume (to model, for example, embedded rocks); currently, rigid obstacles must be specified with trimesh geometry read from a Wavefront OBJ file.  Run-time visualization is supported through `ChFsiVisualizationVSG` or `ChFsiVisualizationGL` which leverage the Chrono::VSG and Chrono::OpenGL modules, respectively. See `demo_VEH_SPHTerrain_Obstacles`, `demo_VEH_SPHTerrain_WheeledVehicle`, and `demo_VEH_SPHTerrain_Viper`.

## [Added] TMSimple tire model

A new tire model (`ChTMsimple`) was added to Chrono::Vehicle. This tire model is of "force element" type and shares part of its formulation with the TMeasy model (both of these tire models were developed by Wolfgang Hirschberg from TU Graz in Austria). The goal of TMsimple is to provide a simple handling tire model with fewer parameters than TMeasy while still providing realistic (albeit reduced) functionality.

The TMsimple model
- calculated horizontal patch forces based on single functions (whereas TMeasy requires three piece-wise definitions)
- considers degressive influence of the vertical force Fz
- calculates rolling resistance

TMeasy requires 5 parameters to define its basic function for Fx and Fy: (1) slope at zero, (2) slip at force maximum, (3) maximal force, (4) slip at sliding initiation, and (5) sliding force. In contrast, TMsimple needs only 3 parameters: (1) slope, (2) maximal force, and (3) force at infinite slip.  A complete parameter set for Fx(sx,Fz) and Fy(sy,Fz) has 20 items for TMeasy and only 12 for TMsimple. Chrono's TMsimple implementation has a new stand-still/low speed algorithm for friction forces. It is not part of TMsimple itself, and could be adapted to other handling tire models as well.

## [Added] Blender plug-in for post-process visualization

A new tool has been developed. It is an add-on for the [Blender](http://blender.org) rendering/modeling/animation software, that allows importing Chrono simulation in the GUI of Blender. From the C++ side, the only requirement is using some export functions of the POSTPROCESS module. This aims at replacing the old POVray post-processing pipeline.

- Interactive 3D navigation of the scenes, and timeline scrubbing.
- Allows rendering of high-quality photo-realistic animations, using the Cycles physically-based unbiased path tracer that is available in Blender.
- The user can optionally modify the Chrono assets, once imported, by attaching custom materials, special FXs, more detailed meshes, etc. 
- Visualization of auxiliary references (center of masses, link markers etc)
- False color rendering of mesh attributes and glyph attributes, using colormaps
- Speed optimizations for the ChParticleCloud shapes

Details on this new tool is available at [the Chrono::Blender page](https://api.projectchrono.org/development/introduction_chrono_blender.html) on the ProjectChrono.org website.


## [Added] VSG-based run-time visualization module

A new module (`Chrono::VSG`) was added to provide an alternative for run-time visualization. This module uses VulkanSceneGraph ([VSG](https://vsg-dev.github.io/VulkanSceneGraph/)), a new cross-platform, high-performance scene graph library built upon the Vulkan graphics/compute API. Chrono::VSG implements most of the functionality expected by the base Chrono visual system; currently, missing support includes FEA and modal analysis visualizations (work in progress). Except for this, the `ChVisualSystemVSG` is interchangeable with `ChVisualSystemIrrlicht` with minor changes to user code. See for example the various Chrono MBS and vehicle demos that have been modified to work with either run-time visualization system.  

Unlike Irrlicht, VulkanSceneGraph provides a modern scene graph library which is under active development. Besides the many features provided by the core VSG library, the GUI system provided by the companion [vsgImGui](https://github.com/vsg-dev/vsgImGui) project offers the full set of capabilities of [ImGui](https://github.com/ocornut/imgui). The basic UI elements already exposed in `ChVisualSystemVSG` and `ChVehicleVisualSystemVSG` will be further expanded.

Simultaneous with the introduction of Chrono::VSG, we have modified the `ChVisualSystem` API (and reflected these changes in both `ChVisualSystemIrrlicht` and `ChVisualSystemVSG`) to provided new capabilities, such as the definition and rendering of visual models that are not associated with a Chrono physics item.

## [Changed] Support for linear and nonlinear vehicle force elements

The various pre-defined functors for use with TSDA and RSDA elements in vehicle models have been refactored for consistency. These include linear and nonlinear springs, dampers, and spring-damper force elements with optional bump stops (see the definitions in `src/chrono_vehicle/ChSubsysDefs.h`).  In addition, a new TSDA functor, `MapSpringDamper` allows for the definition of a general non-linear spring-damper (depending on both deformation and velocity) specified through bi-linear interpolation of tabular data.

All the pre-defined TSDA and RSDA functors can be specified in JSON files; consult the various JSON files for wheeled vehicle suspension systems in the Chrono data directory.

# Release 8.0.0 (2022-12-21)

## [Added] Chrono::Sensor features and updates

**Updates and Bug Fixes**

 - Upgraded to OptiX 7.5, requiring NVIDIA drive 515.X or newer
 - Fixed motion blur for cameras
 - Improve consistency of FOV model for camera and segmentation camera
 - Fix undefined behavior associated with zero-time transforms on ampere GPUs
 - Changed the intensity-dependent noise model to be parameterized by variance rather than standard deviation to allow negative correlation

**New Features**

 - Added fog to camera. This uses an exponential blending function with scattering coefficient. Can be enabled on a per-camera basis in the camera constructed. Parameters for fog scattering, color, and max visible distance are set in `ChScene`: `SetFogScattering(float coefficient)`, `SetFogColor(ChVector<float> color)` and `SetFogScatteringFromDistance(float distance)`.
 - Added radial distortion model (standard model in Matlab). The input parameters are the correction parameters that can be calibrated from distorted images. The FOV lens model and radial model use the effective FOV parameter. Instead, they use the calibrated parameter as would be obtained by calibrating the focal distance.
  - Radial model set as: `CameraLensModelType::RADIAL` in the camera
  - Parameters configured as `ChCameraSensor::SetRadialLensParameters(ChVector<float> params)`
 - Allow Chrono::Sensor to be built when GLFW library and headers are not found



## [Fixed] Closed-loop vehicle paths

The treatment of closed-loop Bezier curves (used for path-following vehicle lateral controllers) and the associated curve tracker was improved and fixed.  With this change, the flag indicating whether a path is open or closed is set in the constructor of `ChBezierCurve` and encapsulating objects (`ChBezierCurveTracker` and the different path-following vehicle driver models) query the underlying path.

If a Bezier curve is declared as closed, it is internally modified to add a new point as needed (coincident with the first one). If no Bezier control points are specified, the Bezier curve corresponding to the equivalent piece-wise cubic spline is constructed using C1 continuity conditions at the closing point.

## [Added] Miscellaneous Chrono::Vehicle extensions

**Wheeled vehicles**

- Added option to specify camber and toe angles during suspension subsystem construction. 

  A derived suspension class can override the functions `getCamberAngle` and `getToeAngle` to provide these angles expressed in radians). For a suspension subsystem specified through a JSON file, set the 'Camber Angle (deg)' and 'Toe Angle (deg)' values expressed in degrees. Note that all current Chrono::Vehicle models use default values of zero camber and toe angles.

 - Modified the JSON schema for various vehicle subsystem specification so that all angles that are expected to be provided in radians include the string "(deg)" in the corresponding JSON key name. 

   **Note**: this change requires users to update their JSON specification files! 

- Added option to specify preloads for tracked vehicle suspensions, as well as for the tensioner in `ChTranslationalIdler`.

**Tracked vehicles**

- Renamed the base class for a track vehicle suspension `ChTrackSuspension`. Two different suspension templates are provided: `ChTranslationalDamperSuspension` uses a translational damper, while `ChRotationalDamperSuspension` uses a rotational damper.

- Use a single set of classes to define all tracked vehicle wheels (road-wheels, idler wheels, and rollers). Two types of track wheels are derived from the base class `ChTrackWheel`: the first one, `ChDoubleTrackWheel` assumes that track shoes have a central guiding pin, while the second one `ChSingleTrackWheel` works in conjunction with track shoes with lateral guiding pins. Track wheels are used as members of the `ChTrackSuspension` and `ChIdler` base classes. 

  The `ChRoller` class was obsoleted since a roller can be modeled with one of the available track wheels.

- Added a new type of idler mechanism, `ChDistanceIdler` which is modeled with a connector arm pinned to the chassis. The idler wheel is attached to the connector arm with a revolute joint. A translational actuator dictates the relative position of the connector arm relative to the chassis, specified by the length of the actuator. 

  The previous type of idler template is now named `ChTranslationalIdler`.

- Added option to specify preloads for tracked vehicle suspensions, as well as for the tensioner in `ChTranslationalIdler`.

- Add alternative model for a double-pin track shoe which uses a single body to model the connectors between shoes. For track assemblies that use kinematic joints, this model provides the same track kinematics and dynamics with fewer bodies and joints and without additional complications due to redundant constraints. The previous model, using two distinct connector bodies between two consecutive shoes, is appropriate for the case where kinematic joints are replaced with bushings. The double-pin track shoe topology is specified during construction, using the enum `DoublePinTrackShoeType ` which can be either `TWO_CONNECTORS` or `ONE_CONNECTOR`.

## [Changed] Chrono::FSI API changes

The public API of Chrono::FSI was further refined to better encapsulate and hide the underlying CUDA implementation from the user.  
- Only two header files need to be included in most Chrono::FSI user programs: `ChSystemFsi.h` which contains the definition of the top-level FSI system class and `ChDefinitionsFsi.h` which defines various enumerations for problem settings and solution methods.
- Optionally, the `ChVisualizationFsi.h` header can be included to allow access to OpenGL-based run-time visualization.
- Simulation parameters (defining the problem and the solution method) can be still be set as before through a specification file in JSON format.  However, each parameter can also be programmatically set through various `Set***` methods of `ChSystemFsi`.
- The order in which various parameters are set is now arbitrary.  All dependent calculations are performed in the `ChSystemFsi::Initialize()` function which **must** be invoked once all setup is completed and before the start of the simulation loop.
- The set of accessor `Get***` functions of `ChSystemFsi` was enlarged to provide access to various simulation parameters (possibly defined in an input JSON file). 
- All public API functions in `ChSystemFsi` and `ChVisualizationFsi` only use C++ base types and Chrono types (such as ChVector<>, ChQuaternion<>, etc.)
- The only disk output from the Chrono::FSI module is optionally enabled by calling `ChSystemFsi::SetOutputDirectory()`. It is the caller's responsibility to ensure that the specified directory exists.  If Chrono::FSI output is enabled, various files with state and forces on rigid- and flex-body BCE markers are saved in an `fsi/` subdirectory of the specified output directory. 

The new optional run-time visualization support for Chrono::FSI simulation requires that the Chrono::OpenGL module is enabled and available. Visualization of SPH particles, boundary BCE markers, rigid-body BCE markers, and flex-body BCE markers can be enabled or disabled individually.  SPH particles are rendered with a point cloud; boundary BCE markers are rendered as boxes (of size equal to the initial particle spacing); solid-body BCE markers are rendered as spheres (of diameter equal to the initial particle spacing). See the various Chrono FSI demos for usage. Note that enabling run-time visualization adds the additional cost of transferring marker positions every time the simulation is rendered.

## [Added] User-defined SMC contact force calculation

A mechanism was added for overriding the default contact force calculation for a collision pair in an SMC system. The user must supply a class derived from `ChSystemSMC::ChContactForceSMC` and register it through a call to `ChSystemSMC::SetContactForceAlgorithm`.

The user is responsible to implement the virtual function 
```cpp
        virtual ChVector<> CalculateForce(
            const ChSystemSMC& sys,             ///< containing system
            const ChVector<>& normal_dir,       ///< normal contact direction (expressed in global frame)
            const ChVector<>& p1,               ///< most penetrated point on obj1 (expressed in global frame)
            const ChVector<>& p2,               ///< most penetrated point on obj2 (expressed in global frame)
            const ChVector<>& vel1,             ///< velocity of contact point on obj1 (expressed in global frame)
            const ChVector<>& vel2,             ///< velocity of contact point on obj2 (expressed in global frame)
            const ChMaterialCompositeSMC& mat,  ///< composite material for contact pair
            double delta,                       ///< overlap in normal direction
            double eff_radius,                  ///< effective radius of curvature at contact
            double mass1,                       ///< mass of obj1
            double mass2                        ///< mass of obj2
            ) const = 0;
```
which should return the contact force (resultant of the normal and tangential components) for an interaction between two penetrated shapes, given the geometric quantities for the collision.

The default implementation of the SMC contact force calculation is implemented in `ChContactSMC.h` and depends on various settings specified at the ChSystemSMC level (such as normal force model, tangential force model, use of material physical properties, etc).

For an example of overriding the default Chrono behavior, see `demo_IRR_callbackSMC.cpp`.

## [Changed] Redesigned run-time visualization system

The entire mechanism for defining visualization models, shapes, and materials, as well as constructing and attaching a run-time visualization system to a Chrono system was redefined for more flexibility and to allow plugging in alternative rendering engines.  The new class hierarchy allows sharing of visualization models among different physics items, visualization shapes among different models, and visualization materials among different shapes.

- A visualization material (`ChVisualMaterial`) defines colors (diffuse, ambient, specular, and emissive), textures, and other related properties.
- A visualization shape (`ChVisualShape`) is a geometric shape (primitive, curve, surface, or triangular mesh) with one or more associated visualization materials. If a shape has no associated material, a default material is used.
- A visualization model (`ChVisualModel`) is an aggregate of (pointers to) shapes and a transform which specifies the shape position relative to the model reference frame. Visualization shapes in a model are maintained in a vector of `ShapeInstance` (which is simply a typedef for a pair containing a shared pointer to a `ChVisualShape` and a `ChFrame`). Note that, currently a visualization model instance cannot be placed inside another visualization model, but that may be added in the future.
- A visualization model instance (`ChVisualModelInstance`) is a reference to a visualization model with an associated physics item.  A physics item may have an associated visualization model instance.  

`ChVisualSystem` defines a base class for possible concrete run-time visualization systems and imposes minimal common functionality. A ChSystem is attached to a visual system using `ChVisualSystem::AttachSystem`. The Chrono physics system will then trigger automatic updates to the visualization system as needed, depending on the particular type of analysis being conducted. The visualization system is set up in such a way that derived classes may allow simultaneous rendering of multiple Chrono systems; currently only ChVisualSystemOpenGL supports this feature.

**Defining visualization models**

The new mechanism for defining visualization shapes and materials for a Chrono physics item is illustrated in the following typical sequence:
```cpp
    // Create a visual material and set properties
    auto vis_mat = chrono_types::make_shared<ChVisualMaterial>();
    vis_mat->SetDiffuseColor(ChColor(0.9f, 0.4f, 0.2f));
    // set other material properties
    
    // Create a visual shape and add one or more materials
    auto vis_sphere = chrono_types::make_shared<ChSphereShape>();
    sphere->GetSphereGeometry().rad = 0.5;
    sphere->AddMaterial(vis_mat);
    
    // Create a visual model and add one or more shapes
    auto vis_model = chrono_types::make_shared<ChVisualModel>();
    vis_model->AddShape(vis_sphere);
    // add more visual shapes to the model

    // Attach an instance of a visual model to a physics item
    body->AddVisualModel(vis_model);
```

Note that FEA visualization requires defining objects of type `ChVisualShapeFEA`.  An FEA visualization shape is in fact a pair of two visual shapes, one for visualizing the FEA mesh, the other for visualizing so-called glyphs (e.g., representation of the FEA nodes). 

For convenience, several shortcuts are provided:
- the diffuse color or diffuse map texture can be set directly on a visual shape, using `ChVisualShape::SetColor` and `ChVisualShape::SetTexture`.  If the shape has visual materials defined, these functions affect the 1st material in the list. Otherwise, a new material is created and associated with the given shape, and its properties set appropriately.
- a visual shape instance can be added directly to a physics item, using `ChPhysicsItem::AddVisualShape`. If the physics item already has an associated visual model instance, the new shape is added to that model at the specified transform.  Otherwise, a new visual model instance is created and associated with the physics item, and the given shape instance created within the model.
- an individual visual shape in the visual model of a physics item can be accessed through its index with `ChPhysicsItem::GetVisualShape`. This can then be used to change shape parameters or parameters of the associated visual material.

**Defining a visualization system**

While specification of visualization assets (materials, shapes, and models) must now be done as described above for any Chrono run-time visualization system, the Chrono API does not impose how a particular rendering engine should interpret, parse, and render the visual representation of a Chrono system.  
The suggested mechanism is to define a concrete visualization system (derived from `ChVisualSystem`) and attach it to the Chrono system. Currently, an Irrlicht-based and an OpenGL-based visualization systems are provided through `ChVisualSystemIrrlicht` and `ChVisualSystemOpenGL`, respectively. These object replace the now obsolete ChIrrApp and ChOpenGLWindow. 

A typical sequence for creating and attaching an Irrlicht-based visualization system to a Chrono simulation is illustrated below:
```cpp
    ChVisualSystemIrrlicht vis;
    vis.SetWindowSize(800, 600);
    vis.SetWindowTitle("Chrono::Irrlicht visualization");
    vis.Initialize();
    vis.AddLogo();
    vis.AddSkyBox();
    vis.AddCamera(ChVector<>(1, 2, 3));
    vis.AddTypicalLights();
    vis.AttachSystem(&sys);
```

Notes:
- Various parameters (such as windows size, windows title, camera vertical direction) can be set with various `Set***` methods.  These must be called before the visual system is initialized with ChVisualSystemIrrlicht::Initialize().
- After the call to `Initialize`, additional rendering elements (such as lights, a sky box, a camera) can be added to the visualization system with various `Add***` methods.
- Once the visual system is initialized **and** attached to the Chrono system, all currently defined visual models are processed and Irrlicht nodes created.  
- If visual models are created at a later time, these must be converted to Irrlicht nodes through a call to `ChVisualSystemIrrlicht::BindAll()` (to process all visual models in the Chrono system) or to `ChVisualSystemIrrlicht::BindItem` (to process the visual model for the specified Chrono physics item).

Additional rendering options can be enabled with calls to `Enable***` methods which must be made only after the visualization system was initialized and attached to a Chrono system.  These options include enabling various ways of rendering collision and contact information and body or link reference frames.

A typical simulation loop with Irrlicht-based run-time visualization has the form:
```cpp
    while (vis.Run()) {
        vis.BeginScene();
        vis.Render();
        // make additional Irrlicht-based rendering calls, for example to display a grid:
        irrlicht::tools::drawGrid(vis, 0.5, 0.5, 12, 12,
                                  ChCoordsys<>(ChVector<>(0, -0.5, 0), Q_from_AngX(CH_C_PI_2)),
                                  ChColor(80, 110, 110), true);
        vis.EndScene();
        sys.DoStepDynamics(step_size);
    }
```

The Irrlicht visualization system also provides a GUI (displayed using the `i` key during simulation) which allows changing rendering options at run-time.

See the various Chrono demos (in `src/demos/irrlicht/`) for different ways of using the new visualization system mechanism in Chrono.

The OpenGL-based visualization system can be used effectively in the same way as ChVisualSystemIrrlicht.

Finally, note that all functions in the public API were changed to use only Chrono data types. In other words, user code need not use types from the Irrlicht or OpenGL namespaces.

**Vehicle-specific visualization system**

While a Chrono::Vehicle simulation can be rendered like any other Chrono system simulation (using either `ChVisualSystemIrrlicht` or `ChVisualSystemOpenGL`), customized derived classes are provided for Irrlicht-based rendering.  These classes provide additional rendering options specific to vehicle systems, including vehicle state information overlay text.  Use `ChWheeledVehicleVisualSystemIrrlicht` for wheeled vehicles and `ChTrackedVehicleVisualSystemIrrlicht` for tracked vehicles.

To enable the vehicle-specific features, attach the vehicle system to the visualization system, using `ChVehicleVisualSystem::AttachVehicle`.

See demos under `src/demos/vehicle/`. 

## [Changed] Vehicle inertia properties

The underlying mechanism for setting and querying inertia properties (mass, COM location, and inertia matrix) for vehicle systems and subsystems was redesign for consistency.  At the user API level, this change is reflected through a uniform manner to hoe these quantities are reported.

Any vehicle subsystem (of type `ChPart`), as well as any vehicle system (`ChWheeledVehicle` or `ChTrackedVehicle`) provide the following set of accessor methods:
- `GetMass()` returns the mass of the (sub)system.  In the case of a vehicle, this includes the mass of all vehicle subsystems.  Furthermore, the mass of a wheeled vehicle includes the mass of the tires.
- `GetCOMFrame()` returns the current COM (centroidal) frame.  This frame is relative to and expressed in the reference frame of the part or of the vehicle.
- `GetInertia()` returns the current inertia matrix (that is the articulated inertia).  The reported inertia matrix is given with respect to the centroidal frame of the part or vehicle.

In addition, a `ChPart` or `ChVehicle` also provide a method `GetTransform()` which returns the vehicle transform (translation and orientation encapsulated in a `ChFrame`) relative to the global (absolute) frame. Recall that, by convention, the vehicle reference frame is that of its main chassis.

## [Changed] CMake project configuration script

The CMake script `ChronoConfig.cmake`, generated automatically during Chrono CMake configuration and used in configuring third-party applications that depend on Chrono (via calls to `find_project(Chrono ...)`) was modified to produce the compiler and linker flags in CMake list variables (as opposed to space-separated strings as before).  The variables affected by this change are `CHRONO_CXX_FLAGS`, `CHRONO_C_FLAGS`, and `CHRONO_LINKER_FLAGS`.

This allows use of modern CMake in the configuration scripts for such an external project.  See the example in the `template_project/` directory in the Chrono distribution:
```
target_compile_definitions(myexe PUBLIC "CHRONO_DATA_DIR=\"${CHRONO_DATA_DIR}\"") 
target_compile_options(myexe PUBLIC ${CHRONO_CXX_FLAGS})
target_link_options(myexe PUBLIC ${CHRONO_LINKER_FLAGS})
```

## [Changed] Right-handed frames in Chrono::Irrlicht

The Irrlicht library, wrapped in the Chrono::Irrlicht run-time visualization library uses the DirectX convention of left-handed frames.  This has been a long standing source of confusion for all Chrono users since Chrono simulations (always conducted using right-handed frames) were "mirrored" during rendering.

This set of changes forces Chrono::Irrlicht to use right-hand projection matrices resulting in renderings that are consistent with the underlying models and simulations.  All changes are internal and transparent to the user.  

We took this opportunity to make a small set of minor API changes, most of them simple function renames:
- ChIrrApp::AddTypicalLogo() was renamed to ChIrrApp::AddLogo().
- ChIrrApp::AddTypicalCamera() was renamed to ChIrrApp::AddCamera().
- ChIrrApp::AddTypicalSky() was renamed to ChIrrApp::AddSkyBox().
- ChIrrApp::AddTypicalLights() was changed to always construct two point lights with default settings (positions, radii, and colors).  The positions of these lights are different for a Y or Z camera vertical direction.  A user interested in changing the settings of the default lights should use the function ChIrrApp::AddLight() which allows specifying position, radius, and color.
- ChVehicleIrrApp::SetSkyBox() was obsoleted (the Chrono sky box is automatically added).

## [Added] Modal analysis module

A new module `MODULE_MODAL` has been added. The module uses an external dependency (the [Spectra](https://spectralib.org/) library for eigenvalue computation). 
Follow the Chrono::Modal installation guide for instructions on how to enable it.

The new class `ChModalAssembly` offer three main functionalities:

- **undamped modal analysis** of all the system being created within the sub assembly will be obtained. The modes and frequencies can be also displayed interactively if using the Irrlicht visualization system. 
  - The sub-assembly can also contain constraints between its sub parts. 
  - Rigid modes (for free-free structures) are supported
  - A custom generalized, sparse, constrained eigenvalue solver of Krylov-Schur type allows the computation of only the n lower modes. This allows handling large FEA systems. 
  
- **damped (complex) modal analysis** of the subsystem: this is like the previous case, but damping matrix is used too, hence obtaining complex eigenvalues/eigenvectors. Damping factors for the modes are output too, indicating stability or instability. *NOTE: while we wait that Spectra will enable complex eigenvalues in Krylov-Schur, a more conventional solver is used, that is not sparse - hence requiring more time and memory*

- **modal reduction** of the sub-assembly. Example of a scenario where this is useful: you have a tower modeled with thousands of finite elements, but you are just interested in the small oscillations of its tip, because you will mount a windmill on its tip. If you simulate thousands of finite elements just for this purpose, you waste CPU time, hence a modal reduction of the tower will discard all the DOFs of the finite elements and represent the overall behavior of the tower using just few modal shapes (ex. fore aft bending, lateral bending, etc.), with extreme CPU performance at the cost of a small reduction of fidelity.
  - Bodies and FEA nodes can be added to the sub-assembly as *internal*  or *boundary* interface nodes. Later one can call `ChModalAssembly::SwitchModalReductionON(int n_modes)` to replace the complexity of the internal nodes with few `n_modes` modal coordinates.
  - Boundary interface nodes can be connected to the rest of the multibody system as usual, using constraints, forces, etc.
  - Internal constraints can be used between internal nodes. Their effect too will be condensed in the modal reduction.
  - *NOTE*: at the moment only linear dynamics is supported for the sub-assembly, in the sense that the sub-assembly cannot withstand large rotations, ex. in a helicopter blade. Future developments will address this


## [Added] Callback mechanism for collision debug visualization

A formal callback mechanism was added to `ChCollisionSystem` which allows user-controlled visualization of collision detection information for debug purposes.
This mechanism allows overlaying collision detection debug information (wireframe rendering of the collision shapes, axis-aligned bounding boxes, contact points and normals) using any visualization system.
The only requirement for this capability is the ability of rendering lines between two given 3D points (expressed in the absolute coordinate system).

To use this capability, users must implement a custom callback class derived from `ChCollisionSystem::VisualizationCallback` and override the `DrawLine` method to render a line in 3D using their visualization system of choice.
This callback object is attached to the Chrono system using `ChCollisionSystem::RegisterVisualizationCallback` and rendering of collision information is triggered by calling `ChCollisionSystem::Visualize` from within the simulation loop.
The type of information that will be rendered is controlled by an integer flag argument to `Visualize` which can be any of the enum `ChCollisionSystem::VisualizationModes` or a combination of these (using bit-wise or).

For example:
```cpp
class MyDrawer : public ChCollisionSystem::VisualizationCallback {
public:
  MyDrawer() {...}
  virtual void DrawLine(...) override {...}
};

ChSystemNSC sys;
...
auto drawer = chrono_types::make_shared<MyDrawer>();
sys.GetCollisionSystem()->RegisterVisualizationCallback(drawer);
...
while (...) {
  ...
  sys.GetCollisionSystem()->Visualize(ChCollisionSystem::VIS_Shapes | ChCollisionSystem::VIS_Aabb);
}
```

A demonstration of this capability, with either the Bullet-based or the parallel Chrono collision system, is given in `demo_IRR_visualize_collision`. The custom collision visualization callback class in this demo uses Irrlicht for rendering lines.



## [Changed] Translational and rotational spring-damper-actuators

- The classes `ChLinkSpring` and `ChLinkSpringCB` were obsoleted, with their functionality superseded by `ChLinkTSDA`.  
- For consistency, the class `ChLinkRotSpringCB` was renamed to `ChLinkRSDA`.

Both `ChLinkTSDA` and `ChLinkRSDA` default to a linear spring-damper model, but an arbitrary user-defined spring-damper-actuation force can be implemented through functor classes (`ChLinkTSDA::ForceFunctor` and `ChLinkRSDA::TorqueFunctor`, respectively).  When using the PyChrono python wrappers, these functor classes are named `ForceFunctor` and `TorqueFunctor`. When using the C# wrappers, these functor classes are inherited as outside classes named `TSDAForceFunctor` and `RSDATorqueFunctor`, respectively.

**ChLinkRSDA**

- `ChLinkRSDA` is now derived directly from `ChLink` and properly accounts for possible full revolutions. 
- A rotational spring is initialized by specifying the two connected bodies and the RSDA frames on each of them.  It is assumed that the mechanism kinematics are such that the two RSDA frames maintain their Z axes parallel at all times.
- The angle is measured starting from the X axis of the RSDA frame on the first body towards the X axis of the RSDA frame on the second body and its sign is dictated by the right-hand rule.
- Unless `SetRestAngle` is explicitly called, the spring rest (free) angle is inferred from the initial configuration.
- The signature of the virtual method `ChLinkRSDA::TorqueFunctor::evaluate` was changed to take a const reference to the RSDA element as its last argument.
- A new visual asset (`ChRotSpringShape`) was added for run-time visualization of a rotational spring.

**ChLinkTSDA**

- For consistency, the mechanism for specifying the spring rest (free) length was changed: unless `SetRestLength` is explicitly called, the spring rest (free) angle is inferred from the initial configuration.
- The signature of the virtual method `ChLinkTSDA::ForceFunctor::evaluate` was changed to take a const reference to the TSDA element as its last argument.

## [Changed] Refactor Chrono::Vehicle suspension test rigs

The wheeled vehicle suspension test rig (STR) was modified to accept an arbitrary number of tested axles from any given vehicle.

The new STR will create posts / pushrods for all spindles (left and right) from all axles specified as "test axles".
Like before, one can construct an STR from a given vehicle (from one of the models in the Chrono vehicle models library or else created from a JSON specification file) or else from a JSON specification file for an STR.  However, the latter approach will now construct the entire vehicle (specified though a vehicle JSON file) but include only a user-specified subset of its axles for testing.
Note that this is not a limitation because Chrono::Vehicle was also modified to allow specification in a JSON file of a stripped-down vehicle model which need not include a driveline nor a steering mechanism and may even define a single axle.

Additional vehicle subsystems (such as steering mechanisms or sub-chassis components) can be adding to either type of STR (`ChSuspensionTestRigPlatform` or `ChSuspensionTestRigPushrod`) using the functions `IncludeSteeringMechanism` and `IncludeSubchassis`. This simply means that: (i) run-time visualization of the additional subsystem can be enabled and (ii) the additional subsystem is included in the rig output (if that is enabled).
The associated vehicle is initialized with its chassis fixed and its driveline automatically disconnected. Simulation of the test rig (through the function `ChSuspensionTestRig::Advance`) performs a simulation of the entire vehicle with all its components, but vehicle subsystems not explicitly included in testing are invisible and do not participate in any output.

See `demo_VEH_SuspensionTestRig` for various examples and options, and look at the JSON files used in that demo for changes in their formats.

Note also that the format for a data file with STR actuation information (used by a ChDataDriverSTR) was modified by moving the steering input in the 2nd column.
In other words, each line of this ASCII file should now contain:<br>
`    time  steering_input  left_post_0  right_post_0 left_post_1 right_post_1 …`

# Release 7.0.3 (2022-04-17)

## [Fixed]

- SIMD detection is combined into one CMake script
- Fixed SIMD feature detection with Clang, allowing support for Apple-M1 and generic AArch64 CPUs

# Release 7.0.2 (2022-04-03)

## [Fixed]

- Fixed bug in ANCF shells 3443 and 3883 where the incorrect Gauss quadrature weights and Jacobian elements were used when multiple layers of different sizes are defined
- Fixed bug where the active flag for a sub-block of DOFs for a ChBody was incorrectly set
- Updates to the continuous integration scripts

# Release 7.0.1 (2022-01-07)

## [Fixed]

- Fixed Chrono::Sensor class export (Windows)
- Fixed bug in ChPovRay related to processing of OBJ files
- Fixed demo program in sample project for vehicle co-simulation
- Fixed setting of MPI linker flags in CMake project configuration script

# Release 7.0.0 (2021-11-15)

## [Added] DDS communicator in Chrono::Synchrono module

`Chrono::SynChrono` used to rely only on MPI to pass message between ranks. We added a different `SynCommunicator` derived class called `SynDDSCommunicator`. This communicator relies on e-Prosima implementation of DDS, called [fastDDS](https://www.eprosima.com/index.php/products-all/eprosima-fast-dds) and it is alternative to MPI communication. Please note that while DDS implementations are interoperable, they are not compatible at the implementation level, therefore to use this functionality please download or clone and build fastDDS and follow the [instructions on our website](https://github.com/projectchrono/chrono/tree/develop/src/chrono_synchrono). The main purpose of SynChrono-DDS is to perform distributed simulation across different machines, hence overcoming MPI limitations: as long as two machines can establish a UDP/TCP communication they can participate in a distributed SynChrono-DDS communication. 

- From the user API perspective, the change is minimal: for example, in `demo_SYN_DDS_wheeled.cpp` the only change is the communicator itself, after including the proper header:
   ```cpp
   #include "chrono_synchrono/communication/dds/SynDDSCommunicator.h"
   .....
   auto communicator = chrono_types::make_shared<SynDDSCommunicator>(node_id);
   ```
- Launching the jobs: instead of using mpiexec/mpirun, DDS ranks are started separately (either manually or through a job scheduler). DDS implements a _Barrier_ such that jobs freeze until the expected number of participant is found. This means that jobs can be launched even minutes apart and they will simply wait for each other before stepping forward together.
- UDP communication: the most useful application of SynChronoDDS is using it across UDP, to perform distributed simulation without MPI boundaries. It is sufficient to provide the IP address of the machines to connect with to set up communication (given that the Firewall is not preventing it) as in `demo_SYN_DDS_distributed.cpp`: 
 ```cpp
qos.transport().user_transports.push_back(std::make_shared<UDPv4TransportDescriptor>());
qos.transport().use_builtin_transports = false;
qos.wire_protocol().builtin.avoid_builtin_multicast = false;
// Set the initialPeersList
for (const auto& ip : ip_list) {
    Locator_t locator;
    locator.kind = LOCATOR_KIND_UDPv4;
    IPLocator::setIPv4(locator, ip);
    qos.wire_protocol().builtin.initialPeersList.push_back(locator);
}
auto communicator = chrono_types::make_shared<SynDDSCommunicator>(qos);
```

## [Added] New terramechanics co-simulation module

This new module provides support for co-simulating various Chrono models of ground wheeled vehicles.  This framework implements an explicit co-simulation model (of force-displacement type) and uses an MPI layer for exchanging data between the participant nodes.

The co-simulation framework was designed to support:
- any of the terramechanics simulation capabilities in Chrono (rigid terrain; deformable SCM; granular terrain with Chrono::Multicore, Chrono::Gpu, or Chrono::Distributed; continuous granular terrain representation with Chrono::Fsi);
- external, third-party terramechanics simulation packages (regardless of implementation and/or parallel programing paradigm);
- terramechanics packages that do not advance themselves the dynamics of the tires (if any) or else treat both tire and terrain simulation;
- rigid or flexible tires (the latter assumed to rely on the Chrono FEA simulation capabilities);
- a variety of Chrono wheeled vehicle models (including any Chrono::Vehicle wheeled model, as well as single-wheel test rigs, or wheeled rover models such as the Curiosity and Viper).

The new module is build automatically if MPI is found and available and if the Chrono::Vehicle module is enabled (at CMake configuration time).  Support for different terramechanics models is enabled within the module if the corresponding Chrono module is enabled (note that each of the following Chrono modules has its own additional dependencies):
- Chrono::Multicore for granular multi-core simulation (OpenMP-based)
- Chrono::Gpu for granular GPU simulation (CUDA-based)
- Chrono::Distributed for granular distributed simulation (MPI-based)
- Chrono::FSI for continuous granular terrain representation (CUDA-based)

Terrain simulation is conducted on one or more `Terrain` nodes (MPI ranks).  If the terramechanics simulation is itself using MPI, support is provided to generate and provide an MPI sub-communicator consisting of all `Terrain` ranks; only the main `Terrain` rank (rank 0 in the sub-communicator) participates in the co-simulation communication.

Several types of `MBS` nodes are provided, representing different wheeled mechanisms and vehicles:
- `ChVehicleCosimRigNode` wraps a model of a single-wheel test rig;
- `ChVehicleCosimVehicleNode` wraps a Chrono::Vehicle ground wheeled vehicle model (with arbitrary number of wheels);
- `ChVehicleCosimCuriosityNode` wraps the Curiosity Mars rover available in the Chrono robot models library;
- `ChVehicleCosimViperNode` wraps the Viper lunar rover available in the Chrono robot models library;

Three different types of `Tire` nodes are provided to intermediate simulation and data-exchanged between the MBS node and the main Terrain node:
- `ChVehicleCosimTireNodeRigid` is a simple conduit between the MBS node and the Terrain node; it does not perform any dynamics of its own, but does maintain a physical representation of the associated tire for simulation and visualization output purposes;
- `ChVehicleCosimTireNodeFlexible` wraps a deformable tire modeled with Chrono::FEA elements; this node performs its own dynamics (accelerated by the use of OpenMP parallel loops in Chrono::FEA);
- `ChVehicleCosimTireNodeBypass` provides a pure short-circuit between the MBS and Terrain nodes and is intended for coupling to terramechanics external packages which simulate simultaneously the tire, the terrain, and the tire-terrain interaction.

The architecture of the framework thus implements a "three way" co-simulation setup.  The data exchange between the three different node types is as follows:
- the MBS node sends spindle body states to the appropriate Tire nodes;  a Tire node sends terrain forces and moments acting on the spindle body to the MBS node;
- a Tire node sends tire body state (for a rigid tire) or tire FEA mesh state (for a flexible tire) to the Terrain node; the (main) Terrain node send terrain force on the spindle (rigid tire) body or nodal terrain forces (for a flexible tire) to the appropriate Tire node.

The co-simulation framework also provides the ability to attach a drawbar pull rig mechanism to any of the supported MBS nodes. Two variants are provided:
- `ChVehicleCosimDBPRigImposedSlip` allows imposing known (fixed) vehicle forward linear velocity and wheel angular velocity to maintain a prescribed value of the longitudinal slip. The actuation specifies if the linear velocity or angular velocity is considered as "base velocity", with the other one derived from the slip value. The DBP force is extracted as the reaction force required to enforce the vehicle forward linear velocity (at steady state).  Each run of this experiment produces one point on the slip-DBP curve.
- `ChVehicleCosimDBPRigImposedAngVel` enforces a prescribed wheel angular velocity. A linearly increasing resistive force is applied against the forward motion of the vehicle and the experiment is ended when the vehicle stops. At each time, the vehicle forward speed and resulting slip are calculated and stored together with the current resistive force (DBP). This experiment produces the entire slip-DBP curve at once.

Output feature include:
- Run-time visualization.  Available if the Chrono::OpenGL module is enabled, this option permits run-time visualization from the Terrain node.  The only exception is the SCM deformable terrain node which uses Chrono::Irrlicht (if available)
- Simulation output.  A variety of output files are created from each type of co-simulation node, as well as from the drawbar-pull rig (if one is present).  These include both files with information from all time steps and individual frame files created at each output step.
- Off-line visualization.  If desired, the user can invoke functions to generate post-processing visualization output.  The visualization output files (where possible) are meant to be used with the new Blender-based python scripts available in Chrono and allow rendering in a single scene the visualization assets from all co-simulation nodes.

The design of the co-simulation framework is such that all inter-node co-simulation communication is transparent to the user.  User code need only instantiate the appropriate number of co-simulation nodes of the appropriate type (MBS, Tire, or Terrain), select simulation options, and make calls to advance the state of the coupled system from step to step.  At a minimum, the main user simulation loop must call `Synchronize` followed by `Advance` for all co-simulation nodes; optional calls may be made to functions controlling simulation and off-line visualization output.  A set of demo programs (named `demo_VEH_Cosim***`) are provided to illustrate the use of the co-simulation framework with different multibody systems and terrain models.


## [Changed] Chrono::Fsi API redesign

For consistency with the main Chrono module and other optional Chrono modules, the Chrono::FSI API was changed as follows: 

- The user's interaction with the Chrono::FSI module was streamlined by exposing in the public API a single Chrono::FSI system object (of type `ChSystemFsi` ) and hiding the underlying implementation in a private class. 
- User code only needs to include one Chrono::FSI header in their project, namely `chrono_fsi/ChSystemFsi.h` and need not include any of the utility header files from `utils/`.
- Users can use standard C++ types to declare a scalar, and use Chrono types (`ChVector`, `ChQuaternion`, etc) to declare vectors, quaternions, etc. 
- The initialization of the parameters from a JSON file was changed from fsi::utils::ParseJSON() to `myFsiSystem.SetSimParameter()`, assuming the user has created an FSI system `myFsiSystem`. 
- A new function was added to set periodic boundary condition: `ChSystemFsi::SetBoundaries()`. 
- The function used to finalize the subdomains was changed from fsi::utils::FinalizeDomain() to `ChSystemFsi::SetSubDomain()`.
- The function used to set the output directory was changed from utils::PrepareOutputDir() to `ChSystemFsi::SetFsiOutputDir()`.
- The function used to add SPH particles was changed from myFsiSystem.GetDataManager()->AddSphMarker() to `ChSystem::AddSphMarker()`. 
- The functions used to add BCE particles were changed along the same lines; for instance, to add BCE particles for a cylinder, use `ChSystemFsi::AddBceCylinder()`. 
- The function used to output data was changed from fsi::utils::PrintToFile() to `ChSystemFsi::PrintParticleToFile()`. 

See the updated FSI demo programs for usage of the new Chrono::FSI API.

**Added - Option to build Chrono::FSI in single precision**

- Users can optionally configure Chrono::FSI in single precision by unsetting the CMake variable `USE_FSI_DOUBLE`
- By default, Chrono::FSI is configured and built in double precision
- Users should be careful opting for single precision as this can adversely impact simulation results


## [Changed] Sensor to improve performance and added features 

**Changed - Optix 7.2 as Dependency:**
 - Upgraded to Optix 7.2 from 6.5. 7.2 (exactly) is the only version supported.

**Changed - Refactored sensor code:**
 - sensors have been moved to `src/chrono_sensor/sensors/` to cleanup directory structure
 - all OptiX-dependent code was moved to `src/chrono_sensor/optix` to consolidate the dependency

**Changed - IMU to accelerometer and gyroscope:**
 - Split the IMU sensor into its components (ChAccelerometerSensor and ChGyroscopeSensor) to facilitate additional sensors. Using both sensors together with same update rate will produce the same behavior as the original IMU. These sensors are still maintained under `ChIMUSensor.h and ChIMUSensor.cpp`
  ```cpp
  ChAccelerometerSensor(std::shared_ptr<chrono::ChBody> parent, float updateRate, chrono::ChFrame<double> offsetPose, std::shared_ptr<ChNoiseModel> noise_model);

  ChGyroscopeSensor(std::shared_ptr<chrono::ChBody> parent, float updateRate, chrono::ChFrame<double> offsetPose, std::shared_ptr<ChNoiseModel> noise_model);
  ```
**Added - Magnetometer:**
 - Added magnetometer sensor alongside accelerometer and gyroscope. Sensor is maintained in `ChIMUSensor.h` and `ChIMUSensor.cpp`. 
 - Returns a magnetic field strength vector based on the orientation of the sensor, and the GPS location of the sensor and simulation.
 - Can be permuted with noise using same noise models available for accelerometer and gyroscope.
  ```cpp
  ChMagnetometerSensor(std::shared_ptr<chrono::ChBody> parent, float updateRate, chrono::ChFrame<double> offsetPose, std::shared_ptr<ChNoiseModel> noise_model, ChVector<double> gps_reference);
  ```

**Removed - Keyframe user configuration:**
 - Removed the need for users to set the number of keyframes used for motion blur. Will now automatically find these internally.

**Changed - Scene API:**
 - Point lights can be created then added to the scene rather than adding directly though a function call
 - Point lights must be modified based on index rather than reference: `void ChScene::ModifyPointLight(unsigned int id, PointLight p)`
 - Background is created by the user and passed to the scene via the sensor manager `void ChScene::SetBackground(Background b)`
 - Ambient light is now configurable by the user through the scene `void ChScene::SetAmbientLight(ChVector<float> color)`
 - The ray tracing epsilon used to prevent self-intersections is configurable in the scene to allow the user to adjust the parameter when artifacts are present. `void ChScene::SetSceneEpsilon(float e)`
 - 

**Added - Gradient background:**
 - Can add gradient colors for sky alongside solid color or sky map.
  ``` cpp
  enum class BackgroundMode {
      SOLID_COLOR,     ///< single solid color defined by RGB
      GRADIENT,        ///< color gradient used for upper hemisphere
      ENVIRONMENT_MAP  ///< image used for spherical sky map
  };
  ```

**Changed - ChOptixEngine to hide optix-dependent code:**  
 - ChOptixEngine no longer supports returning the optix context to the user.

**Changed - Automatic mesh and object instancing:**
 - Objects that use the same mesh will automatically instance the mesh (instanced if using same chrono::geometry::ChTriangleMeshConnected)
 - Removed the ability to add instanced objects explicitly.
 - Recommended instancing is to create single ChTriangleMeshConnected, then adding that with many scales (using ChTriangleMeshShape) and positions (using ChBody).

**Changed - Shaders for visualization:**
 - Improved the material shaders to support physically-based materials and Phong materials in the same scene. 
 - Shading calls do NOT change API, but WILL be visible on objects.
 - Expanded parameters contained in `chrono::ChVisualMaterial` to include metallic, roughness, and other textures as well as whether to use a specular or metallic workflow. Will be detected for meshes loaded from file.

**Added - Global Illumination with OptiX Denoiser:**
Added option for cameras to use global illumination with a denoiser to reduce stochastic noise imparted by the ray tracing algorithm. 
 - enable global illumination and gamma correction exponent in camera constructor:
 ``` cpp
  ChCameraSensor(std::shared_ptr<chrono::ChBody> parent, // object to which the sensor is attached
                float updateRate,                        // rate at which the sensor updates
                chrono::ChFrame<double> offsetPose,      // position of sensor relative to parent
                unsigned int w,                          // image width
                unsigned int h,                          // image height
                float hFOV,                              // horizontal field of view
                unsigned int supersample_factor = 1,     // supersample diameter
                CameraLensModelType lens_model = CameraLensModelType::PINHOLE, //lens model
                bool use_gi = false,  // global illumination enable/disable
                float gamma = 2.2);   // gamma correction exponent
 ```
- denoiser will automatically be used internally

**Changed - Lidar sensor beam divergence**
 - beam divergence can be configured by beam shape (rectangular or elliptical)
  ```cpp
  enum class LidarBeamShape {
    RECTANGULAR,  ///< rectangular beam (inclusive of square beam)
    ELLIPTICAL    ///< elliptical beam (inclusive of circular beam)
  };  
  ```
 - vertical and horizontal divergence angles independently parameterized
 - Dual return mode added
  ``` cpp
  enum class LidarReturnMode {
    STRONGEST_RETURN,  ///< range at peak intensity
    MEAN_RETURN,       ///< average beam range
    FIRST_RETURN,      ///< shortest beam range
    LAST_RETURN,       ///< longest beam range
    DUAL_RETURN        ///< first and strongest returns
  };
  ```

```cpp
ChLidarSensor(std::shared_ptr<chrono::ChBody> parent,
              float updateRate,
              chrono::ChFrame<double> offsetPose,
              unsigned int w,
              unsigned int h,
              float hfov,
              float max_vertical_angle,
              float min_vertical_angle,
              float max_distance,
              LidarBeamShape beam_shape = LidarBeamShape::RECTANGULAR,
              unsigned int sample_radius = 1,
              float vert_divergence_angle = .003f,
              float hori_divergence_angle = .003f,
              LidarReturnMode return_mode = LidarReturnMode::MEAN_RETURN,
              float clip_near = 1e-3f);
```

**Added - Radar sensor:**
- A radar sensor was added, with the initial version similar to lidar. Will return set of points that include range, azimuth, elevation, doppler velocity, amplitude of detection, and object id used for clustering
- radar is configurable based on update rate, position, vertical and horizontal resolutions, vertical and horizontal field of view, and maximum distance.
``` cpp
ChRadarSensor(std::shared_ptr<chrono::ChBody> parent,
              const float updateRate,
              chrono::ChFrame<double> offsetPose,
              const unsigned int w,
              const unsigned int h,
              const float hfov,
              const float vfov,
              const float max_distance,
              const float clip_near = 1e-3f);
```

**Added - Segmentation camera:**
- Added a segmentation camera `ChSegmentationCamera` which returns an image with class ID and instance ID for each pixel in the image.
- If paired with an RGB camera at same frequency, position, field of view, and resolution, can be used to generate automatically segmented images
- Instance ID and class ID are set in the material, defaulting to 0. See `demo_SEN_camera` and `chrono::ChVisualMaterial` for details on configuration.

```cpp
ChSegmentationCamera(std::shared_ptr<chrono::ChBody> parent,  // object to which the sensor is attached
                      float updateRate,                       // rate at which the sensor updates
                      chrono::ChFrame<double> offsetPose,     // position of sensor relative to parent
                      unsigned int w,                         // image width
                      unsigned int h,                         // image height
                      float hFOV,                             // horizontal field of view
                      CameraLensModelType lens_model = CameraLensModelType::PINHOLE);  // lens model type
```

## [Changed] ANCF element improvements and additions

**Changed - Element Naming Convention:** 

The following ANCF elements have been renamed according to the 4-digit ANCF naming convention from: *Dmitrochenko, O., Mikkola, A.: Digital nomenclature code for topology and kinematics of finite elements based on the absolute nodal co-ordinate formulation. Proc. Inst. Mech. Eng., Part K: J. Multi-Body Dyn. 225(1), 34–51 (2011)*
- `ChElementBeamANCF` renamed to `ChElementBeamANCF_3333`
- `ChElementShellANCF` renamed to `ChElementShellANCF_3423`
- `ChElementShellANCF_8` renamed to `ChElementShellANCF_3833`
- `ChElementBrick` renamed to `ChElementHexaANCF_3813`
- `ChElementBrick_9` renamed to `ChElementHexaANCF_3813_9`

The following elements were renamed to improve naming consistency:
- `ChElementHexa_8` renamed to `ChElementHexaCorot_8`
- `ChElementHexa_20` renamed to `ChElementHexaCorot_20`
- `ChElementTetra_4` renamed to `ChElementTetraCorot_4`
- `ChElementTetra_10` renamed to `ChElementTetraCorot_10`

**Added - New ANCF Elements:**

- `ChElementBeamANCF_3243` a fully parameterized 2-Node ANCF beam element
  - 24 DOF per element
  - Uses the enhanced continuum mechanics method to reduce locking (the same method as `ChElementBeamANCF_3333`)
  - Only rectangular cross sections are currently supported 
  - Only linear viscoelastic materials are supported at this time (single coefficient damping model)
- `ChElementShellANCF_3443` a fully parameterized 4-Node ANCF shell element
  - 48 DOF per element
  - Prone to locking, no modifications to reduce locking are included at this time
  - Supports multiple discrete layers in a single shell element like `ChElementShellANCF_3833`
  - Only linear viscoelastic materials are supported at this time (single coefficient damping model)
- `ChElementHexaANCF_3843` a fully parameterized 4-Node ANCF brick element
  - 96 DOF per element
  - No modifications to reduce locking are included at this time
  - Only linear viscoelastic materials are supported at this time (single coefficient damping model)


**Changed - Internal Force Calculation Method:** 

Applies to: `ChElementBeamANCF_3243`, `ChElementBeamANCF_3333`, `ChElementShellANCF_3443`, `ChElementShellANCF_3833`, and `ChElementHexaANCF_3843`

For these 5 elements, there is an option for two different generalized internal force calculation methods:
- `IntFrcMethod::ContInt` (**Default**): The "Continuous Integration" method efficiently integrates across the volume of the element every time the generalized internal force or its Jacobian is calculated.  This method is dependent on the number of Gauss quadrature points used for the integration, resulting in increased generalized internal force and Jacobian calculation times as additional layers are added to the shell elements.  Even so, this method will typically be faster, and it has a significantly lower memory storage overhead.  This method is a modification and extension to the method found in: *Gerstmayr, J., Shabana, A.A.: Efficient integration of the elastic forces and thin three-dimensional beam elements in the absolute nodal coordinate formulation. In: Proceedings of the Multibody Dynamics Eccomas thematic Conference, Madrid(2005).*
- `IntFrcMethod::PreInt`: The "Pre-Integration" method is designed so that integration across the volume of the element occurs only once prior to the start of the simulation.  This method is independent on the number of Gauss quadrature points used for the integration, resulting in no change in in-simulation generalized internal force and Jacobian calculation times as additional layers are added to the shell elements.  This method is generally slower and has a significantly higher memory storage overhead, especially as the degree of freedom count for the element increases.  This method is a modification and extension to the method found in: *Liu, Cheng, Qiang Tian, and Haiyan Hu. "Dynamics of a large scale rigid–flexible multibody system composed of composite laminated plates." Multibody System Dynamics 26, no. 3 (2011): 283-305.*

If possible, the calculation method should be set prior to the start of the simulation so that the precalculation phase is not called for both calculation methods resulting in unnecessary calculation and memory overhead.

A report covering the detailed mathematics and implementation both of these generalized internal force calculations and their Jacobians can be found in: *Taylor, M., Serban, R., and Negrut, D.: Technical Report TR-2020-09 Efficient CPU Based Calculations of the Generalized Internal Forces and Jacobian of the Generalized Internal Forces for ANCF Continuum Mechanics Elements with Linear Viscoelastic Materials, Simulation Based Engineering Lab, University of Wisconsin-Madison; 2021.*

These calculation methods make heavy use of the Eigen3 library.  For MSVC 2017 and to a lesser extent MSVC 2019, this can result in **significantly** longer compile times.  This is a known issue with Eigen3 and MSVC: https://gitlab.com/libeigen/eigen/-/issues/1725.


**Changed - Obtaining Stress and Strain:** 

Applies to: `ChElementBeamANCF_3243`, `ChElementBeamANCF_3333`, `ChElementShellANCF_3443`, `ChElementShellANCF_3833`, and `ChElementHexaANCF_3843`

For all 5 of these elements, the full 3x3 Green-Lagrange Strain Tensor can be obtained using the function below using normalized element coordinates with values between -1 and 1:
  ```cpp
  ChMatrix33<> GetGreenLagrangeStrain(double xi, double eta, double zeta)
  ```
  
The full 3x3 2nd Piola-Kirchhoff Stress Tensor can be obtained for the beam and brick elements using the function:
  ```cpp
  ChMatrix33<> GetPK2Stress(double xi, double eta, double zeta)
  ```
Since the shell elements support multiple discrete layers which can result in stress discontinuities, information about the layer of interest must be provided when obtaining the full 3x3 Green-Lagrange Strain Tensor.  For the shell elements, the layer index (0-index starting with the first layer defined for the element) is required as well as the normalized position through the thickness of the layer whose value is between -1 and 1.
  ```cpp
  ChMatrix33<> GetPK2Stress(double layer, double xi, double eta, double layer_zeta)
  ```
  
The Von Misses Stress can be obtained for the beam and brick elements using the function: 
  ```cpp
  double GetVonMissesStress(double xi, double eta, double zeta)
  ```
For the shell elements, the Von Misses Stress can be obtained using the function:   
  ```cpp
  double GetVonMissesStress(double layer, double xi, double eta, double layer_zeta)
  ```

**Changed - Application of Gravity:** 

Applies to: `ChElementCableANCF`, `ChElementBeamANCF_3243`, `ChElementBeamANCF_3333`, `ChElementShellANCF_3423`, `ChElementShellANCF_3443`, `ChElementShellANCF_3833`, `ChElementHexaANCF_3813`, `ChElementHexaANCF_3813_9`, and `ChElementHexaANCF_3843`

The ANCF has an efficient way to exactly calculate the generalized force due to gravity.  In the past this efficient gravity calculation method had to be explicitly enabled with the `SetGravityOn()` function which had to be coupled with a call to disable gravity at the mesh level `mesh->SetAutomaticGravity(false);`.  These elements have now been setup so that the default mesh level gravity calculation now automatically calls the efficient and exact ANCF gravity calculation.  With this change the `SetGravityOn()` function has been eliminated as it is no longer needed to enable the ANCF specific gravity calculation.


**Added - Ability to Apply Moments:** 

Applies to: `ChElementBeamANCF_3243`, `ChElementBeamANCF_3333`, `ChElementShellANCF_3423`, `ChElementShellANCF_3443`, `ChElementShellANCF_3833`, and `ChElementHexaANCF_3843`

Moments can be applied at any point within these elements just like forces.  For applied forces and moments, the first 3 entries in the force vector are assumed to be the applied force vector in global coordinates.  The second 3 entries are assumed to be the applied moment in global coordinates.  Any entries beyond the first 6 are ignored.  With this change, the returned Jacobians for potential use with numeric integration were updated to reflect the actual current configuration line/area/volume ratio rather than the reference configuration line/area/volume ratio.

**Added - Contacts:** 

- For `ChElementBeamANCF_3243` and `ChElementBeamANCF_3333`, the contacts are calculated using a capsule shape between the two end nodes whose radius is equal to the diagonal length of the reference cross-section shape.  This is the same approach as `ChElementBeamEuler`.

- For `ChElementShellANCF_3443`, a skin at the mid-surface is used just like `ChElementShellANCF_3423` and `ChElementShellANCF_3443`.

- For `ChElementHexaANCF_3813` and `ChElementHexaANCF_3843`, a linear quadrilateral face is added to the free faces just like `ChElementHexaANCF_3813_9`.


## [Added] New Chrono::Vehicle features

1. A mechanism was added to allow replacing selected kinematic joints with bushings in various Chrono::Vehicle templates.  Several wheeled vehicle suspension templates, the `ChBalancer` sub-chassis template, as well as the tracked vehicle suspension and track shoe templates were updated to include this option.  

   A particular joint connection with this new option will be modeled as a bushing if bushing data is provided and as a kinematic joint otherwise. For example, the connections of the upper control arms to the chassis in the double wishbone suspension will be modeled as revolute joints (as before) if the virtual method `getUCABushingData` return `nullptr` and as bushings otherwise.  Bushing information is passed as a structure which provides stiffness and damping in the "constrained" linear and rotational directions and stiffness and damping in the DOF directions of the corresponding kinematic joint (see `ChVehicleBushingData`).  When instantiating a vehicle subsystem template through a JSON specification file, a joint with this capability will be modeled as a bushing if a JSON key "Bushing Data" is included.

2. All wheeled vehicle suspension templates that used to model their tierods using distance constraints were updated to optionally use rigid bodies for the tierods (these include the double and single wishbone, MacPherson, multi-link). A derived class specifies the type of tierod model by overriding the virtual function `UseTierodBodies`.  In a JSON file specification for such a suspension, the tierods will be modeled as bodies if the "Tierod" object includes the keys "Mass", "Inertia", and "Radius" and as distance constraints otherwise.

   When tierods are modeled as rigid bodies they will be connected using a spherical and universal joint or using bushings, depending on whether or not bushing data is provided.

3. JSON-based specification of a wheeled vehicle was enhanced to allow specification of rear chassis and associated chassis connectors, as well as subchassis subsystems.  An example set of JSON specification files for modeling an MTV truck with rear walking beam suspensions is available under the `data/vehicle/mtv/` directory.

4. The interface between a Chrono::Vehicle and a powertrain was modified to completely decouple the two systems and use a force-displacement co-simulation approach for all possible combinations of powertrain and driveline templates. In particular, this now allows using a shafts-based powertrain to drive one of the “simple” drivelines.

   Note also that a drivetrain's `GetDriveshaftSpeed` function now always reports a positive angular speed for a vehicle moving forward and a negative value for reverse (although internally these signs must be reversed due to the particular implementation of the shafts-body constraint in Chrono).

5. The contact manager for tracked vehicles was extended to also allow use with a track test rig. Furthermore, new public methods on `ChTrackedVehicle` and `ChTrackTestRig` allow controlling rendering of contact information (normals and/or contact forces) for all monitored subsystems.

6. Support was added for specifying and applying user-defined external forces on a vehicle's chassis.  Such forces are defined in a class derived from `ChChassis::ExternalForce` which should override the `Update` method (to calculate new values for the force and/or its application point at each synchronization of the chassis state).  An arbitrary number of such forces can be defined and added using `ChChassis::AddExternalForce`.

7. A demonstration program (`demo_VEH_RenderJSON`) was created to illustrate visualization of a Chrono::Vehicle model based on JSON specification files.  Using the Chrono::OpenGL run-time visualization module, this demo program allows re-creating the vehicle model after a potential change to one or more JSON specification files (use key `U` to trigger).

## [Added] New robot models

Two new models were added to the collection Chrono robot models:

- The **Curiosity** Mars Rover is a six-wheel rover model. The model can simulate the Curiosity-class Mars rover which includes a passive Rocker-Bogie suspension system. The operation and the usage of the Curiosity Rover is similar to the Viper Lunar Rover. The steering function of the Curiosity Rover needs to be explicitly controlled by calling
  ```cpp
  SetSteerSpeed(double speed, WheelID id)
  ```
  This independent steering control allows the rover model to conduct many types of steering maneuvers. The linear DC motor model in Curiosity is similar to the DC motor in Viper (see below).

  `demo_ROBOT_Curiosity_SCM` illustrates the rover crossing symmetric obstacles on SCM deformable terrain and `demo_ROBOT_Curioisty_Rigid` shows the rover being operated on rigid terrain while climbing a stair-shaped obstacle. Both demos show the initialization process of the Curiosity rover model and the simulated Rocker-Bogie suspension system when crossing obstacles.

- The **Turtlebot** is a common basic robot used as demonstration in various robot simulation packages (e.g., Gazebo/ROS). This robot consists of two drive wheels and one passive wheel. The steering function can be controlled by calling 
  ```cpp
  SetMotorSpeed(float rad_speed, WheelID id)
  ```
  on both wheels and using the speed difference between left and right wheels to turn. This is a model skeleton and in the future more functionalities can be added as necessary, such as adding sensors for autonomous driving simulation. 

  `demo_ROBOT_Turtlebot_Rigid` shows a turtlebot model operated on rigid terrain and the turning operation.

In addition, new capabilities and functionality were added to the **Viper** Lunar Rover model. These include steering controls, linear DC motor models, and an active-controlled suspension system. The steering function is achieved by four rotational motors in the Z directions (vertical direction of the rover, perpendicular to the drive motor). The steering of the rover can be accessed using the function
```cpp
SetTurn(TurnSig id, double turn_speed)
```
to specify the turn signal (left/right/hold) and the speed of the turn. The active suspension control is achieved through eight lifting motors located on the connection points between upper/lower suspension and the rover chassis. This suspension replaces the current passive suspension which only had two springs. These two springs were maintained in the new suspension system in order to include damping. Control of the active suspension can be achieved through
```cpp
SetLiftMotorSpeed(double rad_speed, WheelID id)
```
The linear DC motor is a new option which can be used to replace the constant angular velocity motor. The function 
```cpp
SetDCControl(bool dc_control)
```
must be called before the initialization of the rover. This new function can simulate a simple DC motor with a linear torque-angular speed characteristic. The linear torque-speed map can be set using
```cpp
SetMotorNoLoadSpeed(double rad_speed, WheelID id)
```
and
```cpp
SetMotorStallTorque(double torque, WheelID id)
```

`demo_ROBOT_Viper_Rigid` and `demo_ROBOT_Viper_SCM` were modified to reflect changes in the initialization and controls. 


## [Added] New multicore collision detection system

The collision detection system previously embedded in Chrono::Multicore was updated and also made available to the usual Chrono systems (ChSystemNSC and ChSystemSMC) as an alternative to the Bullet-based collision detection system.  The new collision detection system (`ChCollisionSystemChrono`) uses a single-level adaptive grid for broadphase; for the narrowphase, it uses analytical intersection functions for certain pairs of known primitive shapes with fallback to an MPR (Minkovski Portal Refinement) algorithm.  In addition to the features previously available in Chrono::Multicore, the new stand-alone collision detection system includes additional analytical collision functions (e.g., for box-box interaction), as well as support for ray intersection.

The new collision system requires the `Thrust` library which is included in the CUDA toolkit or stand-alone (https://github.com/NVIDIA/thrust). If Thrust is available at configuration time, the `ChConfig.h` header defines a macro `CHRONO_COLLISION` (which can be used in user code to check availability of the new collision detection system).

The collision system type is specified through the enum `chrono::collision::ChCollisionSystemType` with valid values `BULLET` or `CHRONO`.  
By default, both ChSystemNSC and ChSystemSMC use the Bullet-based collision detection system.  Use of the new collision detection system can be enabled either by calling `ChSystem::SetCollisionSystemType` or else by constructing an object of type `ChCollisionSystemChrono` and then calling `ChSystem::SetCollisionSystem`. The latter method allows for changing various parameters controlling the broadphase and narrowphase algorithms from their default values.  For example:
```cpp
chrono::ChSystemSMC sys;
//...
sys.SetCollisionSystemType(chrono::collision::ChCollisionSystemType::CHRONO);
```
or
```cpp
#include "chrono/ChConfig.h"
#ifdef CHRONO_COLLISION
#include "chrono/collision/ChCollisionSystemChrono.h"
#endif
// ...
chrono::ChSystemSMC sys;
// ...
#ifdef CHRONO_COLLISION
auto collsys = chrono_types::make_shared<chrono::collision::ChCollisionSystemChrono>();
collsys->SetBroadphaseGridResolution(ChVector<int>(2, 2, 1));
sys.SetCollisionSystem(collsys);
#endif
```
On the other hand, a Chrono::Multicore system (`ChSystemMulticoreNSC` or `ChSystemMulticoreSMC`) defaults to using the new multicore collision detection system.

See the documentation of `ChCollisionSystemChrono` for details on the various parameters controlling the behavior of the underlying algorithms.  Note that, for backward compatibility, the existing mechanism for setting algorithmic parameters in Chrono::Multicore was preserved.  In other words, one can still use code such as:
```cpp
chrono::ChSystemMulticoreNSC sys;
// ...
sys.GetSettings()->collision.collision_envelope = 0.01;
sys.GetSettings()->collision.bins_per_axis = vec3(10, 10, 10);
```

Because of the different underlying data structures, the Chrono multicore collision detection system requires collision models of the new type `ChCollisionModelChrono`. As such, the `ChBody` constructor was modified to take the collision system type as an argument (default `BULLET`). Constructors for the various `ChBodyEasy***` classes that take the collision system type as an argument are also provided. The user must ensure that objects with **compatible** collision models are added to a system! For example:
```cpp
auto collision_type = chrono::collision::ChCollisionSystemType::CHRONO;
chrono::ChSystemNSC sys;
sys.SetCollisionSystemType(collision_type);
// ...
auto body = chrono_types::make_shared<chrono::ChBody>(collision_type);
sys.AddBody(body);
// ...
```

Alternatively, for a more flexible code, one can use the `ChSystem::NewBody` and `ChSystem::NewBodyAuxRef` to construct a ChBody or ChBodyAuxRef, respectively, with a collision model consistent with the current collision system.  This assumes that the underlying collision system in the Chrono system was already set with one of the methods mentioned above:
```cpp
auto collision_type = chrono::collision::ChCollisionSystemType::CHRONO;
chrono::ChSystemNSC sys;
sys.SetCollisionSystemType(collision_type);
// ...
auto body = std::shared_ptr<chrono::ChBody>(sys.NewBody());
```

A few of the Chrono demos were modified to illustrate the use of the new collision detection system (e.g., demo_IRR_collisionSMC, demo_IRR_collisionNSC, demo_IRR_motors), while a new demo_IRR_raycast_test demostrates the ray intersection capabilities.

**Features.**
Some of the salient features of the new multicore collision detection system are:
- analytical collision functions for several pairs of shapes (dynamic dispatching based on shape type if using the default `ChNarrowphase::Algorithm::HYBRID` narrowphase strategy):

 |                |     _sphere_       |        _box_       |       _rbox_       |      _capsule_     |      _cylinder_    |       _rcyl_       |     _trimesh_      | 
 | -------------- |     :------:       |        :---:       |       :----:       |      :-------:     |      :--------:    |       :----:       |     :-------:      |
 | _**sphere**_   | :heavy_check_mark: | :heavy_check_mark: | :heavy_check_mark: | :heavy_check_mark: | :heavy_check_mark: | :heavy_check_mark: | :heavy_check_mark: |
 | _**box**_      |                    | :heavy_check_mark: |         :x:        | :heavy_check_mark: |          :x:       |         :x:        |        :x:         |
 | _**rbox**_     |                    |                    |         :x:        |         :x:        |          :x:       |         :x:        |        :x:         |
 | _**capsule**_  |                    |                    |                    | :heavy_check_mark: |          :x:       |         :x:        |        :x:         |
 | _**cylinder**_ |                    |                    |                    |                    |          :x:       |         :x:        |        :x:         |
 | _**rcyl**_     |                    |                    |                    |                    |                    |         :x:        |        :x:         |
 | _**trimesh**_  |                    |                    |                    |                    |                    |                    |        :x:         |

- analytical collision functions for non-strictly convex shapes produce multiple collision points, as appropriate (e.g., up to 8 for box-box).
- support for efficient intersection tests of mono-disperse spherical 3-D particle systems.
- calculations done in double precision.
- multicore parallel broadphase and narrowphase 
- definition of the broadphase grid with fixed number of cells, fixed cell dimensions, or fixed shape density.
- support for an optional "active" axis-aligned bounding box (objects leaving this area are automatically disabled).
- ray casting is thread safe (i.e., multiple ray intersection tests can be done concurrently, for example in a parallel OpenMP for loop).

**Limitations.**
The main limitation of the new multicore collision detection system is that removal of collision models from the collision system is currently not supported.  As such, bodies with collision enabled cannot be removed from the system once added.

**Work in progress.**
The following enhancements are currently under development:
- ray intersection with generic convex shapes
- support for collision of flexible bodies


## [Added] Miscellaneous additions to Chrono::Gpu

**Added - Specification of the computational domain**

The location of the computational domain can now be specified (in addition to its dimensions) through a fourth optional constructor argument of `ChSystemGpu` and `ChSystemGpuMesh`. By default, the axis-aligned computational domain is centered at the origin.  As such,
```cpp
ChSystemGpu gpu_sys(1, 1, ChVector<float>(100, 80, 60));
```
sets the computational domain to be [-50,50] x [-40,40] x [-30,30], while
```cpp
ChSystemGpu gpu_sys(1, 1, ChVector<float>(100, 80, 60), ChVector<float>(10, 20, 30));
```
sets the computational domain to be [-40,60] x [-20,60] x [0,60].
Note also that, for consistency of the API, the type of the domain size (third constructor argument) was changed to `const ChVector<float>&`.

**Added - calculation of total kinetic energy**

A new function, `ChSystemGpu::GetParticlesKineticEnergy` was added to calculate and return the total kinetic energy of the granular particles.

**Added - Contact material properties**

For contact force calculation that uses material-based parameters, such as Young's Modulus, Poisson ratio and coefficient of restitution, the following function has to be called (set `val` to `true`), 

```cpp
void UseMaterialBasedModel(bool val);
```
Note that the default setting is using user-defined stiffness and damping ratio for contact forces, so no need to set `val` to `false`. The corresponding material properties associated with particles, boundary and mesh can be set using the following functions,
````cpp
void SetYoungModulus_SPH(double val);
void SetYoungModulus_WALL(double val);
void SetYoungModulus_MESH(double val);

void SetPoissonRatio_SPH(double val);
void SetPoissonRatio_WALL(double val);
void SetPoissonRatio_MESH(double val);

void SetRestitution_SPH(double val);
void SetRestitution_WALL(double val);
void SetRestitution_MESH(double val);
````

**Changed - Spherical boundary condition**

Boundary condition type `Sphere` is now defined as a numerical boundary with mass assigned. Simple dynamics among `BCSphere` and granular particles can be performed, see example `demo_GPU_balldrop.cpp`. The spherical boundary is created with:
````cpp
size_t CreateBCSphere(const ChVector<float>& center, float radius, bool outward_normal, bool track_forces, float mass);

````
where `outward_normal` is set to true if granular particles are outside the sphere. Some get and set methods are available during the simulation stage:
````cpp
ChVector<float> GetBCSpherePosition(size_t sphere_id);
void SetBCSpherePosition(size_t sphere_bc_id, const ChVector<float>& pos);
ChVector<float> GetBCSphereVelocity(size_t sphere_id);
SetBCSphereVelocity(size_t sphere_bc_id, const ChVector<float>& velo);
````

**Added - Rotating plane boundary condition** 

A `BCPlane` type boundary condition of id `plane_id` can be set to rotate with respect to point `center` at a constant angular velocity `omega`
````cpp
void SetBCPlaneRotation(size_t plane_id, ChVector<double> center, ChVector<double> omega);
````


## [Added] New loads for ChNodeFEAxyzrot

New classes have been added for creating loads (with automatic Jacobian generation that allow also stiff loads) for ChNodeFEAxyzrot nodes, in detail:
- on a node of ChNodeFEAxyzrot type (user defined etc.)
- between two ChNodeFEAxyzrot (user defined, spherical bushing, plastic bushing, generic bushing, etc.)
- between a ChNodeFEAxyzrot and a ChBody (user defined, spherical bushing, plastic bushing, generic bushing, etc.)
Previously, these types of loads were available only for the ChNodeFEAxyz node (used in tetrahedrons and bricks, for example) but not for ChNodeFEAxyzrot (used in beams and Reissner shells, for example). 

## [Added] Analytical box-box collision detection algorithm in Chrono::Multicore

A new algorithm for analytical collision detection for box-box interactions was added to the parallel collision system implemented in Chrono:Multicore.
For collisions involving two boxes, this new algorithm is now used instead of the default MPR algorithm (when using narrow phase type `NARROWPHASE_R` or `NARROWPHASE_HYBRID_MPR`).

The new algorithm relies on the 15-axes test of Gottschalk, Lin, and Manocha (Siggraph 1996) for finding the direction of minimum intersection between two oriented boxes and then the collision detection is special-cased for all possible combinations of interacting features from the two boxes (9 different cases).
The analytical algorithm can produce up to 8 collision pairs and works with or without a collision envelope (thus being appropriate for both SMC and NSC contact formulations).

## [Added] Checkpointing capabilities in Chrono::Gpu

Chrono::Gpu can now output a checkpoint file to store the current simulation state, then re-start the simulation from that stage. The checkpointed information includes the simulation parameters such as sphere radius and density, the positions and velocities of particles, and the friction history if using a frictional model.

To use checkpointing, at any point after `ChSystemGpu::Initialize()` , call `ChSystemGpu::WriteCheckpointFile(filename)` to generate a checkpoint file named `filename`. Then, a new simulation can be generated from this file, by either:
- constructing a new `ChSystemGpu` system from a checkpoint file; or
- calling `ChSystemGpu::ReadCheckpointFile(filename)` to load the checkpointed state to a existing system (before calling `ChSystemGpu::Initialize()`). This will check if the loaded simulation parameters conflict with the existing system, and throw an error if so; or
- calling `ChSystemGpu::ReadCheckpointFile(filename, true)`, which is similar to above, but overwrites existing simulation parameters with those from the checkpoint file.

A simple example:
```cpp
ChSystemGpu sys1(radius, density, make_float3(box_X, box_Y, box_Z));
/* Set simulation parameters */
sys1.Initialize();
sys1.AdvanceSimulation(1.0);
sys1.WriteCheckpointFile("checkpoint.dat");

ChSystemGpu sys2("checkpoint.dat");
/* Or load checkpoint manually...
ChSystemGpu sys2(radius, density, make_float3(box_X, box_Y, box_Z));
Set simulation parameters...
sys2.ReadCheckpointFile("checkpoint.dat");  
*/
```

`ChSystemGpu::ReadParticleFile` is used to load particle positions and velocities from a CSV file. It is useful if the particle information is meant to be supplied from a file rather than programmatically.

See demo_GPU_ballcosim for an example of using checkpointing.

Function renames:
- `ChSystemGpu::WriteFile` renamed to `ChSystemGpu::WriteParticleFile`
- `ChSystemGpu::SetOutputFlags` renamed to `ChSystemGpu::SetParticleOutputFlags`
- `ChSystemGpu::SetOutputMode` renamed to `ChSystemGpu::SetParticleOutputMode`

Notes:
- Default output flags are set to write particle positions and velocity magnitudes only, excluding angular velocity components. The output flags can be set by `ChSystemGpu::SetParticleOutputFlags`.
- If the simulation loads a checkpoint file or a CSV particle file, it will not do the defragment process during `Initialize()`; otherwise it will. The defragment process tries to re-order the particle numbering such that the particles belong to a SD become close together in system arrays. It is by default disabled for re-started simulations to not change the numbering from the previous simulation. The user can manually enforce the defragment process by calling `ChSystemGpu::SetDefragmentOnInitialize(true)`.

Known issues:
- Support for `CHGPU_TIME_INTEGRATOR::CHUNG` is partial. The checkpoint file does not store velocities of the previous time step, so if a checkpoint is loaded while `CHGPU_TIME_INTEGRATOR::CHUNG` is in use, the physics will change. It is therefore best to avoid `CHGPU_TIME_INTEGRATOR::CHUNG` if checkpointing is needed. No demo uses `CHGPU_TIME_INTEGRATOR::CHUNG`.
- The checkpoint file does not store any manually defined boundaries (those defined by `ChSystemGpu::CreateBC*`) or meshes (those defined by `ChSystemGpuMesh::AddMesh`). For now, these need to be manually added before initializing the re-started simulation.


## [Fixed] Particle volume samplers and generators

- An incorrect implementation of the HCP (Hexagonally Close Packed) sampler, `utils::HCPSampler`, resulting in the wrong lattice was fixed. 

- The API of the various particle generator functions `utils::Generator::CreateObjects***` was changed to take as first argument a reference to a volume sampler.  Previous code such as:
```cpp
    utils::Generator gen(system);
    gen.createObjectsBox(utils::SamplingType::POISSON_DISK, sep, center, hdims);
```
should be changed to:
```cpp
   utils::PDSampler<double> sampler(sep);
   utils::Generator gen(system);
   gen.CreateObjectsBox(sampler, center, hdims);
```
  This change was necessary to obtain proper randomization (where applicable) when generating particles in successive layers; indeed, the previous implementation created a new sampler at each function invocation resulting in layers with the same distribution of particle positions.  

## [Changed] SCM deformable terrain improvements

The reference frame for calculation of normal and tangential forces has been changed to be aligned with the local normal (as opposed to always being aligned with the SCM frame).  This fixes the generated terrain forces for SCM patches defined from height maps.  The Bekker forces are aligned with the local terrain normal, while the tangential shear forces (Janosi-Hanamoto) lie in the local tangent plane.  Note that the normal at each grid node is based on the undeformed terrain.

In addition, the SCM implementation was changed to extend the logical grid beyond the (horizontal) limits specified by the user during initialization; this continuation is done by extending to infinity the logical patch using the terrain height and normal from the closest grid node within the specified domain.

Finally, support was added for inclusion of tire-soil parameters (in addition to soil-soil parameters), if these are available. To provide this information, attach a structure of type `SCMContactableData` as user-data to the desired contactable object (e.g. a tire or track shoe body):
```cpp
    auto tire_data = chrono_types::make_shared<chrono::vehicle::SCMContactableData>(Aratio, Mcoh, Mfric, Jshear);
    tire_body->SetUserData(tire_data);
```
The necessary data includes the SCM tangential force parameters, Mohr cohesion (Pa), friction angle (degrees), and the Janosi shear parameter (m), as well as a ratio that represents the weight of the tire-soil parameters in calculating the tangential force (using linear interpolation). A ratio value of 0 indicates using only the soil-soil parameters, while a value of 1 indicates using only the tire-soil parameters.  Typically, this ratio is set as the area ratio of tread surface over tire surface.  

## [Changed] Miscellaneous fixes to Chrono::Vehicle API

- Changed enum class names for suspension, driveline, and steering types to properly differentiate between wheeled and tracked vehicles.
   The new enum classes, defined in `ChSubsysDefs.h` are SuspensionTypeWV, DrivelineTypeWV, and SteeringTypeWV for wheeled vehicles and DrivelineTypeTV for tracked vehicles.

- Eliminated the setting for differential ratio in the various driveline templates.
   To model a differential using the Chrono class `ChShaftsPlanetary`, this value must always be -1 (and represents the speed ratio of the inverted planetary) and is therefore hard-coded.
   This affects driveline models that use the Chrono 1-D shaft modeling elements and the schema of associated JSON specification files.

- Modified all shafts-based driveline templates to expect a positive value for the conical gear ratios.

- Added option (`ChPowertrain::SetTransmissionMode`) for setting the transmission mode of a powertrain to either `AUTOMATIC` or `MANUAL` (the latter modeling a manumatic-type transmission).  
   If in `MANUAL` mode, gear shifting can be controlled with `ChPowertrain::ShiftUp`  and `ChPowertrain::ShiftDown`.

- Modified the "Simple CVT" powertrain template.
   In the new template specification, a parameter for max engine speed was added and the parameter for critical engine speed was removed.

- Added utility function to programmatically generate a sprocket visualization mesh (`ChSprocket::CreateVisualizationMesh`).
   All Chrono::Vehicle sprocket profiles are defined as a succession of line segments and circle arcs. The default visualization is of type `VisualizationType::PRIMITIVES` and is a 3-D line for the profile.  The utility function `ChSprocket::CreateVisualizationMesh` creates a trimesh that can be used to visualize the sprocket when in `VisualizationType::MESH` mode.

- Changed sign of sprocket angular speed reported by GetSprocketSpeed so that a positive value corresponds to forward vehicle movement.
   This change was made simply for convenience and consistency.

- Completed the braked differential steering driveline for tracked vehicles (`ChTrackDrivelineBDS`) to properly implement steering.
    In this driveline model, steering is achieved through braking; this is implemented through a driveline-specific utility function that combines the steering and braking controls.

- Added function `RandomSurfaceTerrain::EnableCollisionMesh` to optionally generate a terrain collision mesh.
    This is necessary for tracked vehicles or wheeled vehicles with rigid tires (which rely on the underlying Chrono contact system).

## [Added] New tracked vehicle model

The Marder ("marten" in German) is a tracked infantry fighting vehicle used by the German Bundeswehr since 1969. It has a running gear with 12 road wheels, sprocket, idler and 3 support rollers. The first two and the last two road wheels on every side are damped by telescopic dampers. It is driven by a 444 kW Diesel engine, torque converter with lockup and 4 gear automatic gearbox. It carries up to nine soldiers (commander, gunner, driver and six infantrymen).

The Chrono::Vehicle model is based only on public data available online and information found in literature. Although the original vehicle employs double-pin tracks, the current Chrono model only implements a single-pin track.

## [Changed] Support for Z up camera in Chrono::Irrlicht

While the default remains to construct a camera with Y up, the ChIrrApp class was modified to also support a camera with Z up.  To create a Z up Irrlicht visualization application, pass `VerticalDir::Z` as the 4th (optional) argument to the ChIrrApp constructor. For example:
```cpp
    ChIrrApp application(&system, L"Demo", irr::core::dimension2d<irr::u32>(800, 600), VerticalDir::Z);
    application.AddTypicalLogo();
    application.AddTypicalSky();
    application.AddTypicalLights();
    application.AddTypicalCamera(irr::core::vector3df(1, 1, 1));
```
Note that this will also properly orient the sky box.
Rotating with the left mouse button and panning with the arrow and PageUp/PageDwn keys works the same as with a Y up camera.

This API change also eliminates classes with only static methods (ChIrrTools and ChIrrWizard), replacing them with free functions in the `chrono::irrlicht::tools` namespace.  See the various Chrono demos for required changes to user code.

## [Changed] Reading and writing collision meshes in Chrono::Gpu

The mechanism for specifying collision meshes in a `ChSystemGpuMesh` was changed to allow adding meshes in a sequential manner, at any point and as many times as desired, prior to invoking `ChSystemGpuMesh::Initialize()`. Various different functions are provided for adding a mesh from memory:
```cpp
    unsigned int AddMesh(std::shared_ptr<geometry::ChTriangleMeshConnected> mesh,
                         float mass);
```
from a Wavefront OBJ file:
```cpp
    unsigned int AddMesh(const std::string& filename,
                         const ChVector<float>& translation,
                         const ChMatrix33<float>& rotscale,
                         float mass);
```
or adding multiple meshes from a list of Wavefront OBJ files:
```cpp
    std::vector<unsigned int> AddMeshes(const std::vector<std::string>& objfilenames,
                                        const std::vector<ChVector<float>>& translations,
                                        const std::vector<ChMatrix33<float>>& rotscales,
                                        const std::vector<float>& masses);
```

All meshes such specified are offloaded to the GPU upon calling `ChSystemGpuMesh::Initialize()`.  Note that these functions return an integral mesh identifier which can be used in subsequent function calls (e.g., `ChSystemGpuMesh::ApplyMeshMotion()`) to identify a particular mesh.

The Wavefront OBJ file format requirement is changed. The nodal normal information of the meshes, a.k.a. the `vn` lines, are no longer needed by default. The meshes are still directional in contact force calculation, and the normal directions are now implicitly determined by orderings of facet nodes, using the Right-Hand Rule (RHR).

This should not impact the usage of meshes, since for a properly generated OBJ mesh, the orderings of nodes are in line with the outward normals. The users can however, restore the old behavior by calling `ChSystemGpuMesh::UseMeshNormals(true)` before `ChSystemGpuMesh::Initialize()`. If it is called, Chrono::Gpu module will try to rearrange the orderings of facet nodes so that the RHR normals agree with the normals given by the corresponding `vn` lines. 

Chrono::Gpu module now outputs VTK meshes correctly by writing to files the nodal coordinates and connectivity, instead of triangle soups. It also no longer appends `_mesh` to the output filenames. Users can still write all meshes to a single file by 
```cpp
    void WriteMeshes(const std::string& outfilename) const;
```
or write a particular mesh to a file by
```cpp
    void WriteMesh(const std::string& outfilename, unsigned int i) const;
```

## [Added] Support for the Emscripten compiler targeting WebAssembly

Chrono now provides limited support for compiling to WebAssembly and running in browser or Node.js. The core library is supported along with Chrono::OpenGL and Chrono::Vehicle. It is recommended to use the `emcmake` wrapper and Ninja generator when targeting WASM to ensure that all of the configuration options are set correctly. 

```sh
cd build
emcmake ccmake -G Ninja ..
ninja
``` 

**Changed - Shaders embedded using embedfile.cpp are now generated in pure CMake**

This allows for cross-compilation which is necessary for WASM. 

**Changed - OpenGL components now target OpenGL ES 3.0**

WebAssembly platforms typically use WebGL, which maintains a feature set roughly on par with OpenGL ES. WebGL 2.0 is able to emulate almost all of OpenGL ES 3.0, which is similar to the capabilities of the previously supported target of OpenGL 3.3. This modification should also improve overall Chrono::OpenGL performance on low-power rendering hardware such as ultra-portable laptops or mobile devices. 


# Release 6.0.0 (2021-02-10)

## [Added] New Chrono::Csharp module

The new Chrono::Csharp module provides a C# interface to selected Chrono functionality.  This allows using Chrono from C# programs and facilitates the integration of Chrono with external engines such as Unity.

The module relies on SWIG to automatically generate the interface library and wrapper C# classes.  Upon build, the module creates the wrapper C# files under a `chrono_csharp/` directory in the build tree and a number of shared libraries (dll on Windows, so on Linux) in either the `bin/` or `lib/` directory, depending on platform. Currently, the Chrono::Csharp module provides an interface to the multibody dynamics capabilities in the core Chrono module, as well as to Chrono::Vehicle and the associated vehicle models.

## [Added] RoboSimian, Viper, and LittleHexy models

Models of the legged RoboSimian robot, the wheeled Viper rover, and the six-propeller LittleHexy copter are now included in the collection of Chrono models.  These models have no dependencies beyond the core Chrono module, except for an optional utility class for RoboSimian visualization with Irrlicht. Python wrappers are also provided, allowing use of these models with PyChrono. Related demo programs illustrate the robots moving over rigid or SCM deformable terrain (using a core Chrono system) and over granular terrain (using the Chrono::Multicore module).

## [Added] Contact force reporting through user-provided callback

The `OnReportContact` method of a user-supplied reporter callback (derived from `ChContactContainer::ReportContactCallback`) is now called with the proper force and torque for the current contact when using a Chrono::Multicore parallel system (of either NSC or SMC type).  The reported contact force and torque are provided at the contact point and expressed in the *contact frame* (defined by the provided rotation matrix).

For examples of using the contact reporting feature with a Chrono::Multicore system, see `demo_MCORE_callbackNSC` and `demo_MCORE_callbackSMC`.

## [Changed] Chrono::Gpu module rename

For consistency and to better reflect the purpose of this module, Chrono::Granular was renamed to **Chrono::Gpu**.
With this change, the set of three Chrono modules targeting different parallel hardware (each providing different level of support for different types of simulations) are:
- Chrono::Multicore (for shared-memory multicore parallel computing using OpenMP)
- Chrono::Gpu (for GPU parallel computing using CUDA)
- Chrono::Distributed (for distributed-memory parallel computing using MPI)

The name change for Chrono::Gpu and its associated classes was done in conjunction with a relatively extensive refactoring of its API.  The user's interaction with the Chrono::Gpu module was streamlined by exposing in the public API a single Chrono::Gpu system object (of type `ChSystemGpu` or `ChSystemGpuMesh`) and hidding the underlying implementation in a private class.

See the various Chrono::Gpu demos in the Chrono distribution (e.g., demo_GPU_ballcosim) for usage of the new Chrono::Gpu module. The main API changes are as follows:
- user code only needs to include one Chrono::Gpu header, namely `chrono_gpu/physics/ChSystemGpu.h`;
- optional utilities are available in the `utils/` subdirectory (e.g. `chrono_gpu/utils/GpuJsonParser.h` and `chrono_gpu/utils/ChGpuSphereDecomp.h`; see demo_GPU_ballcosim and demo_GPU_fixedterrain, respectively);
- user must create a Chrono::Gpu object (of type `ChSystemGpu` or `ChSystemGpuMesh`, as appropriate) by specifying the radius of the granular material spherical particles, their density, and the domain size.   This system object intermediates all interactions with the solver (through various setter and getter methods) and provides wrapper functions to initialize the problem (before the simulation loop) and advance the system state (inside the simulation loop);
- note that names of ChSystemGpu methods were changed throughout for uniformity and coherence.

As part of this refactoring, we have also added run-time visualization support for Chrono::Gpu simulations using the Chrono::OpenGL module (if the latter is not enabled in your Chrono build, run-time visualization support is disabled).  While run-time visualization adds some overhead, it may prove to be a useful debugging tool.  To use it:
- include the header `chrono_gpu/utils/ChGpuVisualization`;
- create the visualization object by passing it a pointer to the Chrono::Gpu system and (optionally) a pointer to a Chrono system (if one already exists, e.g. for a co-simulation problem;  if passing `nullptr`, such a system is created automatically);
- initialize the visualization system (this must be done after the Chrono::Gpu system itself was initialized) by invoking the function ChGpuVisualization::Initialize();
- in the simulation loop, at any desired frequency, invoke the function ChGpuVisualization::Render().

See demo_GPU_ballcosim, demo_GPU_mixer, or demo_GPU_repose for use of the run-time visualization option.


Finally, note that a future version of the Chrono::Gpu module may simplify its public API even further by collapsing the two current classes ChsystemGpu and ChSystemGpuMesh into a single one.

## [Changed] Chrono::Multicore module rename

For consistency and to better reflect the purpose of this module, Chrono::Parallel was renamed to **Chrono::Multicore**.

The related API changes are simply replacements of *parallel* with *multicore*, keeping the same capitalization:
- `chrono_multicore/` replaces `chrono_parallel/`
- class names use `Multicore` instead of `Parallel` (e.g.; `ChSystemMulticore`)
- macro names use `MULTICORE` instead of `PARALLEL` (e.g.; `CHRONO_MULTICORE`)
- the CMake project configuration script ChronoConfig.cmake expects the component name `Multicore` instead of `Parallel` 

In addition, names of related demos, unit tests, and benchmark tests include the string `MCORE` instead of `PAR` (e.g.; `demo_MCORE_mixerNSC`).

Users of the Chrono::Multicore module should rerun CMake since the variables related to this module have also changed name (e.g.; `ENABLE_MODULE_MULTICORE`).

## [Added] Geometric stiffness for Euler beams

The geometric stiffness term is now introduced also for the chrono::ChElementBeamEuler beam element (Euler-Bernoulli corotational beams). It is turned on by default, and it is computed via an analytical expression, with minimal cpu overhead. 
Note that geometric stiffness was already considered in IGA and ANCF beams, only the Euler beam was missing. Geometric stiffness is responsible of the fact that if you pull a thin beam like a string, its natural frequencies will increase, or vice-versa, if you push it, its lateral stiffness decreases up to buckling instability. 
Note that Euler beams ware able to simulate buckling or pulled-string stiffening even before, but only doing time integration in multiple time steps: instead, if one exported the M,K matrices for doing modal analysis of a pre-stretched Euler beam after a static analysis, the K matrix was missing the contribution of the geometric stiffness hence frequencies were incorrect only in modal analysis.


## [Added] New Chrono::Synchrono module

The new `Chrono::SynChrono` (or simply SynChrono) module has been introduced. SynChrono aims to provide an easier entry point for physics-based autonomous vehicle simulations, and to this end it uses MPI to parallelize simulations in the case where there is no physical interaction between agents. For example in a simulation of two vehicles driving separately, there is no need to simulate interaction between them, yet they must have some knowledge of each other for visualization and for any sensors that they may carry.

SynChrono is equipped to synchronize any "agent" (e.g. an arbitrary robot whose state is defined by some combination of mechanisms), but currently there are concrete wrapper classes for synchronizing `Chrono::Vehicle`'s, these are `SynWheeledVehicleAgent` and `SynTrackedVehicleAgent`. Another example of an agent, that can be used as a model for a user-defined agent, is `SynEnvironmentAgent` which represents a smart traffic intersection. Synchronization of `SCMDeformableTerrain` is also possible.

While SynChrono's primary purpose is to synchronize the state of agents, the MPI communication that synchronizes state data can also be used to send other messages. Examples of these could be messages from an intelligent traffic light to a vehicle (see `flatbuffer/message/Syn[SPAT/MAP]Message`) or from a vehicle to a vehicle with some sensor information (see `SynSensorMessage`). SynChrono supports both `Chrono::Irrlicht` and `Chrono::Sensor`-camera rendering of scenes, and `visualization/` packages some simple defaults along with a class to facilitate easy swapping between the two.

## [Changed] Rename Intel MKL Pardiso interface module

For consistency and clarity, the `Chrono::MKL` module was renamed to `Chrono::PardisoMKL` (indeed, this module interfaces only to the sparse direct linear solver Pardiso from the Intel MKL library).  From a public API perspective, this name change requires the following changes to user code:

- Include header

   ```cpp
   #include "chrono_pardisomkl/ChSolverPardisoMKL.h"
   ```

- The new solver name is `ChSolverPardisoMKL`.  For example:

   ```cpp
   auto my_solver = chrono_types::make_shared<ChSolverPardisoMKL>();
   my_solver->LockSparsityPattern(true);
   my_system.SetSolver(my_solver);
   ```

- Solver type enum value for this solver is now `ChSolver::Type::PARDISO_MKL`

- Use in CMake project configuration script

  To request this new module when configuring an external project to use Chrono, use the component name `PardisoMKL` in your CMake call to `find_pakage(Chrono...)`.  Recall that the names of the components are case insensitive


## [Added] Saving POV-Ray files from Irrlicht interactive view

New feature in the Irrlicht interactive 3D view. When pressing the F12 key, a directory `povray_project` is immediately created on disk, and .pov .ini .assets etc. files are created inside it, so that later you can use POVray to load the .ini and render the simulation with high quality ray tracing. Press F12 again to stop saving the POVray files. Note that you must later edit the `povray_project/render_frames.pov` to change/add the lights, global illumination, and other specific raytracing settings.
This feature is available only if you build also the `POSTPROCESS` module, so check *both* `ENABLE_MODULE_IRRLICHT` and  `ENABLE_MODULE_POSTPROCESSING` in CMake.

Also, the API of the `ChPovRay` class has been simplified. One just uses the new `SetBasePath()` function to set the directory that will contain all .ini, .pov, etc. files, and anim/, output/ subdirectories. The user does not need to create these folders anymore, these are automatically generated if necessary, when setting up ChPovRay with `ExportScript()`. Also, some features of ChPovRay have been fixed / improved.


## [Added] Support for modeling wheeled trailers

New templates were added to Chrono::Vehicle to allow creating wheeled trailers.  A trailer is an assembly consisting of a "rear chassis" (see `ChChassisRear`), an arbitrary number of `ChAxle` subsystems (each including a suspension subsystem, 2 or 4 wheels, and optionally brake subsystems), and a hitch connector (see `ChChassisConnectorHitch`) for attaching the trailer to a vehicle chassis.

Similar to a wheeled vehicle, a concrete trailer system can be implemented in concrete C++ classes (see the Kraz semi-trailer truck model and `demo_VEH_Kraz_OpenLoop`), or else through JSON specification files (see the files in `data/vehicle/ultra_tow` and `demo_VEH_WheeledJSON`).

A concrete wheeled trailer system class implements the abstract class `ChWheeledTrailer`. A trailer can be attached to any vehicle chassis and is initialized based on the vehicle pose, the hitch location on the vehicle chassis (see `ChChassis::GetLocalPosRearConnector`), and the hitch location on the trailer chassis (see `ChChassisRear::GetLocalPosFrontConnector`):

```cpp
WheeledTrailer trailer(vehicle.GetSystem(), trailer_JSON_file);
trailer.Initialize(vehicle.GetChassis());
trailer.SetChassisVisualizationType(VisualizationType::PRIMITIVES);
trailer.SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
trailer.SetWheelVisualizationType(VisualizationType::NONE);
for (auto& axle : trailer.GetAxles()) {
    for (auto& wheel : axle->GetWheels()) {
        auto tire = ReadTireJSON(trailer_tire_JSON_file);
        trailer.InitializeTire(tire, wheel, VisualizationType::PRIMITIVES);
    }
}
```

## [Changed] Enhancements to Chrono::FSI

- The WCSPH based explicit solver now supports both fluid dynamics and granular material dynamics.

  - The fluid dynamics is executed by default.
  - The granular material dynamics is executed by setting an "Elastic SPH" option in the input JSON file.

- Add a consistent SPH discretization into the explicit SPH solver.

  - Both the gradient and Laplacian operators in the NS equations are discretized by a consistent format.
  - The correction matrices are calculated for both operators to enhance the consistency.
  - A second-order accuracy will be recovered by this consistent discretization.

- Add a new particle shifting technique into Chrono::FSI.

  - The particle shifting strategy is a penetration-based particle shifting technique.
  - It supports three-dimensional fluid/granular material dynamics problems with a free surface.

- Make the granular material solver more stable and accurate in the framework of WCSPH.

  - The Drucker-Prager yield criterion is implemented in conjunction with a four-step update strategy for the stress tensor of the granular material.
  - The interaction between a rigid multibody system and granular material is supported.

## [Added] New Chrono::Sensor module

A new module (`Chrono::Sensor`) has been introduced to allow for sensor simulation within Chrono. `Chrono::Sensor` provides an interface for modeling and simulating sensors in the Chrono system to provide input for perception and control algorithms. For example, `Chrono::Sensor` may be used in combination with `Chrono::Vehicle` to simulate an autonomous vehicle equipped with multiple cameras and lidars. The module contains an API for modeling sensors with noise and distortion using a filter-graph paradigm for customization. Rendered sensors (camera and lidar) utilize ray tracing via OptiX to generate synthetic data.

Parameterized models for camera, lidar, GPS and IMU have been added with the ability to extend or implement custom sensors.

`Chrono::Sensor` is designed around a `ChSensorManager` which maintains all time synchronization and resources management between the sensing module and the core chrono system. Sensors such as a `ChCameraSensor` and `ChLidarSensor` can be added to the manager and mounted to a Chrono body which will determine the sensor's dynamics. The sensor are maintained by the `ChSensorManager` and all data is received via an added `ChFilterAccess` in the filter graph, determined by the sensor's parameters.

Locations:
- `Chrono::Sensor` source code is maintained under `src/chrono_sensor/`
- Demos are located in `src/demos/sensor/`
- Sensor specific data is located in `data/sensor/`

## [Changed] Setting OpenMP number of threads

The mechanism for setting the number of OpenMP threads used in various parts of Chrono has been modified and unified. The API is common to Chrono and Chrono::Parallel; however, the number of OpenMP threads is set differently for the two classes of systems.

- ChSystem: ChSystemNSC and ChSystemSMC

  OpenMP (enabled by default) may be used in three different places. The number of threads used for each can be set separately and independently, using:
  ```cpp
  my_system.SetNumThreads(nthreads_chrono, nthreads_collision, nthreads_eigen);
  ```
  If passing a value of 0 for either `nthreads_collision` or `nthreads_eigen` these values are set to be equal to `nthreads_chrono`. 

  - Currently, Chrono itself uses OpenMP for the parallel evaluation of internal forces and Jacobians for FEA and for parallel ray-casting in SCM deformable terrain. In both cases, the value `nthreads_chrono` is used in a **num_threads** clause for the OpenMP parallel for loops.
  - The latest Bullet collision detection system embedded in Chrono is built by default with OpenMP support (this can be disabled during CMake configuration). The value `nthreads_collision` is used through **num_threads** clauses in all Bullet-internal OpenMP parallel for loops (note that this is a Chrono-specific modification to Bullet).
  - Eigen uses OpenMP in a few algorithms. For Chrono use, the most relevant ones are the Eigen sparse direct solvers, SparseLU and SparseQR. These will employ the number of threads specified as `nthreads_eigen`.

  By default, that is if `SetNumThreads` is not called, we use `nthreads_chrono=omp_get_num_procs()`, `nthreads_collision=1`, and `nthreads_eigen=1`.

- ChSystemParallel: ChSystemParallelNSC and ChSystemParallelSMC

  In Chrono::Parallel, the same number of OpenMP threads (default `omp_get_num_procs()`) is used for both the parallel collision detection algorithm and for the parallel iterative solvers.
  In the call to `SetNumThreads`, the value `nthreads_collision` is ignored and automatically set to be equal to `nthreads_chrono`.  As such, typical user code will have
  ```cpp
  my_system.SetNumThreads(nthreads);
  ```

- The number of OpenMP threads used by the sparse direct solvers in Chrono::MKL (Pardiso) and Chrono::MUMPS are specified as an optional constructor argument.  By default, both solvers use a number of threads equal to the number of available processors (as returned by `omp_get_num_procs`).


## [Changed] Redesigned SCM deformable terrain

The SCM deformable terrain was completely redesigned for improved performance. Compared to the previous implementation based on an underlying trimesh representation, the new code - using a Cartesian grid - is significantly faster (speedups of 50x and more).  The API changes are minimal:

- Initialization from a Wavefront OBJ file was removed.  An SCM terrain patch can be specified as a flat rectangular area or else as a height-field obtained from a (gray-scale) image.
  
  A flat SCM terrain patch can be initialized using
  ```cpp
  terrain.Initialize(length, width, resolution);
  ```
  where `length` and `height` are the patch dimensions in the reference plane and `resolution` is the grid spacing. Note that the height (level) of the patch is implicitly defined by the center of the ACM reference plane (specified through `SCMDeformableTerrain::SetPlane`).

  A height-field SCM terrain patch can be initialized using
  ```cpp
  terrain.Initialize(filename, sizeX, sizeY, min_height, max_height, resolution);
  ```
  where `filename` is the name of an image file, `sizeX` and `sizeY` specify the patch extents in the reference plane, `min_height` and `max_height` define the height range (a purely black image pixel corresponds to min_height, a purely white pixel corresponds to max_height) and `resolution` is the SCM grid spacing.

- The option for adaptive mesh refinement was obsoleted. Performance of the new implementation is limited by the ray-casting operations and as such no additional benefits are obtained from starting with a coarse grid.

- A "moving patch" is now defined by specifying an object-oriented-box attached to a moving body. For example,
  ```cpp
  terrain.AddMovingPatch(my_body, ChVector<>(0, 0, 0), ChVector<>(5, 3, 1));
  ``` 
  associates a moving patch with the box of size (5,3,1) attached at the center of the body reference frame of `my_body`.  Ray casting is performed only for the SCM grid nodes that are in the current projection of this OBB onto the SCM reference plane.

  If the user does not define any moving patches, SCM uses the projection of the current bounding box of all collision shapes in the system.

- Bulldozing effects are enabled using `SCMDeformableTerrain::EnableBulldozing`.
- SCM soil parameters and bulldozing settings are specified as before.

## [Added] Tracked vehicle support in PyChrono

Tracked vehicle templates and models are now exposed in Chrono::Python and available for use through PyChrono.


## [Changed] Constitutive models for EULER beams

Section properties of the ChElementBeamEuler are now defined via a **new class** `ChBeamSectionEuler` and subclasses. Old classes for Euler sections have been renamed and rewritten, the old classes have been **deprecated** and will be removed in future:
 - `ChBeamSectionBasic`, use  `ChBeamSectionEulerSimple` instead
 - `ChBeamSectionAdvanced`, use  `ChBeamSectionEulerAdvanced` instead
 
Note that in the previous release, the Sy and Sz values for **shear center** offset in `ChBeamSectionAdvanced` were assumed with **opposite sign** respect to the description and illustrative figure: now this bug is fixed, and shear center offset works the same as in Cosserat beams.

Also, a new class  `ChBeamSectionEulerGeneric` has been added, that does not make the assumption of uniform density and uniform elasticity, so it accepts directly the beam rigidity values bypassing the E and Izz Iyy values. 
 
To speed up coding in case of simple beams, two new classes `ChBeamSectionEulerEasyRectangular` and `ChBeamSectionEulerEasyCircular` have been added.


## [Changed] Constitutive models for IGA beams

Inertial properties of Cosserat beams, such as the ChElementBeamIGA, are now defined via a **new class** `ChInertiaCosserat` and subclasses, that can be composed into `ChBeamSectionCosserat` just like we do for elastic properties, damping, etc. This is more flexible than before. Therefore these functions have been **removed**:
 - `ChBeamSectionCosserat::SetDensity()`
 - `ChBeamSectionCosserat::SetArea()`

**Consequences:**
 - the ChBeamSectionCosserat constructor has changed: it always requires a ChInertiaCosserat too.
 - you should create a ChInertiaCosserat, like ChInertiaCosseratUniformDensity, set density and area there, and add the ChInertiaCosserat to the ChBeamSectionCosserat.
 - the polar part of inertia was using the width-height values of the visualization, that was limiting and often not related to the beam; now it is a physical value
  - the rotational inertia (in lumped mass matrix) of the beam is more precise

Moreover, also because of this modification, and in order to make the API less ambiguous, these functions have been **removed**:
 - `SetAsCircularSection()`
 - `SetAsRectangularSection()`
from the ChBeamSectionCosserat *and* from all elastic/damping/plastic models. We kept them only for the elastic models where they make sense. 

**Consequences:** 
 - previously one could call `ChBeamSectionCosserat::SetAsRectangularSection()` and automatically invoke the same for all sub-models (elasticity, etc.) whereas now one has to call `SetAsRectangularSection()` for the single sub-models, only when needed and when available. 
 - To make things easier, we provide the new classes `ChBeamSectionCosseratEasyRectangular`
and `ChBeamSectionCosseratEasyCircular` that in a single shot create elastic and inertia models, sets them as rectangular or circular, and sets the visualization type.


## [Added] Obtaining body applied forces

The new functions `ChBody::GetAppliedForce` and `ChBody::GetAppliedTorque` return the body resultant applied force and torque, respectively.

1. These functions include contributions from all external applied loads acting on a body (e.g., gravitational forces, forces defined through ChForce elements, forces specified through ChLoad, springs, dampers, etc).
   However, they **do not** include any constraint forces.  In particular, this means that contact forces are not included when using the NSC formulation, but are included when using the SMC formulation.
   For the former case, use `ChBody::GetContactForce` and `ChBody::GetContactTorque` to obtain the resultant contact force and torque, respectively.
   
2. Note that reporting this information requires a traversal of the entire system and caching the generalized forces, a quantity that is otherwise not computed in the form required for this reporting.  To prevent any additional overhead when this information is not requested by the user, this is done using lazy evaluation.   In other words, no overhead is incurred at a simulation step if no applied forces are requested. On the other hand, there is a small (but non-zero) cost when a call to `ChBody::GetAppliedForce` or `ChBody::GetAppliedTorque` is made; however, this cost is constant at any given time, regardless of how many queries are made.  Note also that this additional cost is not incurred for Chrono::Parallel.


## [Added] Chrono::Vehicle simulation world frame

While the default world frame for Chrono::Vehicle simulations is an ISO (Z up) frame, we now provide support to simulate vehicles in a scene specified in a different reference frame (for example, an Y up frame).
The world frame is uniquely defined through a rotation matrix (the rotation required to align the ISO frame with the desired world frame). To change the world frame definition from the default ISO convention, the desired world frame must be set **before** any Chrono::Vehicle library call:
```cpp
ChMatrix33<> world_rotation = ...
ChWorldFrame::Set(world_rotation);
```
A shortcut is provided to specify a world frame with Y up (and X forward, Z to the right):
```cpp
ChWorldFrame::SetYUP();
```


## [Changed] CASCADE module

1.  Support for OpenCASCADE 7.4.0. The API of OpenCASCADE introduced some changes in the 7.4.0 version so we also updated the CASCADE module of Chrono. Please download and upgrade your OpenCASCADE version as it is not backward compatible. (The module is optionally built via CMake configuration flag ENABLE_MODULE_CASCADE, also remember to update the CASCADE_INCLUDE_DIR and CASCADE_LIBDIR paths and to update your PATH if you added the path to Cascade dlls)

2.  The method `ChCascadeDoc::CreateBodyFromShape()` is obsolete. Just use the `ChBodyEasyCascade` class to obtain the same result, for example:
    ```cpp
    auto mbody = chrono_types::make_shared<ChBodyEasyCascade>(myshape, ...);
    ```

3.  The mesh tesselation algorithm could give coarser or finer meshes with respect to the previous release.


## [Changed] Collision shapes and contact materials

The main change is that now contact materials are associated with collision shapes, as opposed to bodies.  We've always had the underlying concept of a collision shape, with a body's collision model potentially including multiple shapes, but these were always sharing the exact same contact material.   With the new code, each collision shape in a collision model can have its own contact material properties.  Of course, through shared pointers, collision shapes in the same model or even in different models can still point to the same (shared) material.   Also, a nice consequence of this change is that now a ChBody is agnostic of contact method or contact materials (as it should be).

The new API requires you to always pass a material (as a shared pointer) whenever you create a collision shape or other contactable "primitive" (such as a contact surface or node cloud for FEA collision).   The material you pass must still be consistent with the *contact method* (NSC or SMC) of the containing system.

Here's a summary of the main API changes (there were many other changes under the hood, but here we only highlight changes to the public API).  Moreover, we discuss only the C++ API, but the equivalent changes also apply to the Python API.

1. Renamed headers.  For consistency, we renamed various files under src/chrono/collision which had a prefix `ChC` to simply have the prefix `Ch`.  For example, `ChCCollisionModel.h`  -->  `ChCollisionModel.h`

2. The contact method, NSC or SMC, is now a top-level enum class named `ChContactMethod` (previously it was nested under ChMaterialSurface).  So use things like:
   ```cpp
   if (system->GetContactMethod() == ChContactMethod::NSC) {
       ...
   }
   ```

3. Contact materials. The functionality of the base class `ChMaterialSurface` and derived classes `ChMaterialSurfaceNSC` and `ChMaterialSurfaceSMC` is unchanged.  However, for convenience, material properties common between NSC and SMC were moved to the base class (these include coefficients of friction for sliding, rolling, spinning and the coefficient of restitution). Furthermore, we provide a utility method to create a contact material of the specified type with corresponding default parameters.  In a program that can switch between SMC and NSC formulations (say, based on a flag `ChContactMethod contact_method`), you can then write
   ```cpp
   ChContactMethod contact_method = ChContactMethod::SMC;  // or ChContactMethod::NSC
   ...
   auto mat = ChMaterialSurface::DefaultMaterial(contact_method);
   mat->SetFriction(0.7f);
   ```
   If you also want to change a contact method-specific property, you must then use something like:
   ```cpp
   if (contact_method == ChContactMethod::SMC) {
      std::static_pointer_cast<ChMaterialSurfaceSMC>(mat)->SetYoungModulus(1e7f);
   }
   ```

4. The `ChBody` constructor does not take the contact method as an argument anymore (which previously defaulted to NSC)

5. `ChBodyEasy***` classes. The list of constructor arguments here has changed, for a more natural order.  All collision-related arguments have been moved to the end of the list. In particular, the flag to indicate whether or not to create a visual asset (default `true`) comes before the flag to indicate whether or not to create a collision shape (default `false`).  If the latter is `true`, the next argument must be a contact material (default `nullptr`).

   Be careful here, as it's easy to overlook the correct changes (because of arguments with default values).  For example, the old:
   ```cpp
   auto body = chrono_types::make_shared<ChBodyEasySphere>(radius, density, true);  // old
   ```

   would create a sphere with visualization and collision enabled (with material properties from the body itself).  This is also valid with the new code, but this will now create a body with a sphere visualization asset but **no** collision shape.  To get the expected result, you need to use:

   ```cpp
   auto body = chrono_types::make_shared<ChBodyEasySphere>(radius, density, true, true, material);  // new
   ```
   and pass a valid material (consistent with the system to which you will add the body).

6. There is now a proper `ChCollisionShape` class which is very light weight (it carries only the type of shape, from an enum ChCollisionShape::Type, and a (shared) pointer to a contact material).  There are derived classes for the various collision systems (namely the one based on Bullet and the one used in Chrono::Parallel), but few users would have to worry about or work with those.

7. A collision model maintains a vector of collision shapes (in the order they were added to the model by the user).  There are public accessor methods on ChCollisionModel to get the list of shapes or individual shapes (by its index in the list).

8. Adding collision shapes.  All `ChCollisionModel::Add***` methods now take as their first argument a (shared) pointer to a contact material.  There is no "default" material automatically constructed under the hood for you anymore.   However, the NSC and SMC contact materials still have constructors that set their respective properties to some default values.  So you can write something like:
   ```cpp
   // construct an SMC material with default properties
   auto my_mat = chrono_types::make_shared<ChMaterialSurfaceSMC>(); 
   auto my_body = chrono_types::make_shared<ChBody>();  // note: no need to specify SMC contact here!
   ...
   my_body->GetCollisionModel()->AddSphere(my_mat, radius);
   ...
   my_system.AddBody(my_body);  // it is assumed that my_system is a ChSystemSMC
   ```

9. Utility functions in ChUtilsCreators.  Similar to `ChBodyEasy***`, the various `utils::Add***Geometry` functions now also require a contact material;  this is always their 2nd argument.

10. FEA contact surfaces.  The two options, `ChContactSurfaceMesh` and `ChContactSurfaceNodeCloud` now require a contact material at construction (there is no SetSurfaceMaterial() method anymore).  As you already know, the only acceptable type of material in this case is ChMaterialSurfaceSMC.  Note that the contact material passed at construction is shared by all components of the FEA contact surface (triangles or nodes, respectively).  Sample code:
    ```cpp
    auto my_surf = chrono_types::make_shared<ChContactSurfaceMesh>(my_materialSMC);
    my_mesh->AddContactSurface(my_surf);
    my_surf->AddFacesFromBoundary(0.05);
    ```

11. `ChCollisionInfo` and user-provided contact callbacks.  A ChCollisionInfo object (which encapsulates information about a collision pair and is used internally to create contacts) now also include pointers to the colliding shapes in the two interacting collision models.   When a contact must be created internally, a composite contact material is created on the fly from the contact materials of the two colliding shapes.

    This has a direct impact on how a user can add custom contacts through a `ChSystem::CustomCollisionCallback` object.   Indeed, in its override of OnCustomCollision, a derived callback class is expected to create a ChCollisionInfo object and then pass it to the AddContact method of the underlying contact container.  However, such a custom collision has no collision shapes to work with!   For this purpose, we added a new form of `AddContact` that takes as additional argument to ChMaterialSurface objects.   In this case, the ChCollisionInfo object can set its collision shape members to `nullptr`.

    For examples, look at two new demos: `demo_IRR_custom_contact` and `demo_PAR_custom_contact`.

12. `Chrono::Vehicle` changes.  Most of the changes here were low-level (and as such transparent to the user).  The notable difference has to do with terrain specification.  The RigidTerrain::AddPatch function now expect as their first argument a contact material (consistent with the containing system) that will be used for that one patch (box patch, trimesh patch , or height-field patch).  

    If you are using vehicles specified through JSON files, beware that for some subsystems the schema has changed for entries related to collision shapes and contact materials.   See the examples provided in the various sub-directories of `data/vehicle/`.

13. `Chrono::Parallel` and `Chrono::Distributed`.  Here too, the vast majority of the changes happened under the hood.  Besides the changes described above (related to how collision shapes are defined), there are only a couple of things to mention:
 - In Chrono::Parallel, the custom specification of collision shapes was merged into a new class ChCollisionShapeParallel.  If, for any reason, you need to traverse the list of collision shapes in a collision model, simply loop through the vector of shapes in ChCollisionModel (see #7 above).
 - In Chrono::Distributed, the analytical plane boundaries now require a contact material at construction (internally, this is used in a custom collision callback, as described in #11 above).


# Release 5.0.1 (2020-02-29)

## [Fixed]

- Correct the ChElementBeamANCF applied moment calculation so that it uses normalized shape function derivatives
- Comment out code related to applying moments on ANCF elements (requires further testing))

# Release 5.0.0 (2020-02-24)

## [Changed] Refactoring of dense linear algebra

Starting with this release, Chrono relies on Eigen3 for all dense linear algebra.

1. With this change, Chrono requires `Eigen3` version 3.3.0 or newer.  Unless not possible for other reasons, we suggest you use their latest version, 3.3.7.
  - Eigen is available for download at http://eigen.tuxfamily.org/
  - Eigen is a headers-only library, so no install is required in order to use it in Chrono.
  - If the location of the Eigen headers is not automatically detected by CMake, manually specify it by setting the CMake variable `EIGEN3_INCLUDE_DIR`.
  - Note: CUDA 9.1 has removed a file (`math_functions.hpp`) which is referenced by Eigen prior to version 3.3.6.  As such, if you build any of the GPU-based Chrono modules (FSI or Granular) and use CUDA 9.1, make sure to use Eigen 3.3.7.

2. The switch to Eigen does come with a few strings attached
  - On the flip side, this makes the code a lot cleaner, easier to understand and maintain, and facilitates several further developments on our road-map.
  - Furthermore, performance did not degrade and in fact improved meaningfully on practically all our benchmark tests (measured with GCC and clang on Linux and MacOS).
  - On the other hand, libraries that use expression templates metaprogramming techniques (as Eigen does) lead to longer compile times. Moreover, while release (optimized) code is faster, code built in debug mode will likely be (significantly) slower.
  - Finally, because several Chrono classes now need to use an (Eigen-provided) overloaded operator new to ensure memory alignment and because of some limitations of the C++ language, this change has an important consequence on user code: std::make_shared **cannot always be used safely**. The solution we adopted is to provide `chrono_types::make_shared` replacement functions which should be used throughout (see below).

3. The new matrix and vector classes
  - The "old" Chrono matrix types (`ChMatrixNM`, `ChMatrixDynamic`, `ChVectorDynamic`) are now nothing but *type aliases* of appropriate Eigen types (`see ChMatrix.h`). 
  In other words, use them as you would Eigen types (see https://eigen.tuxfamily.org/dox/group__TutorialMatrixArithmetic.html).
  - For completeness, we introduced additional types (such as `ChVectorN`,  `ChRowVectorN`, `ChRowVectorDynamic`), all defined in ChMatrix.h.
  - We only implemented a handful of extensions needed for Chrono (such as a method for computing the WRMS vector norm) using the "back-door" extension mechanism provided by Eigen (see `ChMatrixEigenExtensions.h`)
  - The "old" base class ChMatrix was **eliminated**.  For the instances where a Chrono function needs to accept either a dynamic (ChMatrixDynamic) or a static (ChMatrixNM) argument, we rely on the `Eigen::Ref` mechanism. For this, we defined various type aliases, such as `ChMatrixRef` and `ChMatrixConstRef` (see ChMatrix.h).  Currently, these assume a 'double' scalar type as this is all that's needed in Chrono (they could be templated by the scalar type, but this will be done only if absolutely needed).
  - For 3x3 matrices, the `ChMatrix33` class (as before, templated by the scalar type) is derived from a 3x3 fixed-size vectorizable Eigen matrix.  Using inheritance here was needed in order to implement various custom constructors and methods.  
  - For clarity and to properly separate responsibilities, we added a small set of 3x4 and 4x4 matrices specific to multibody dynamics.  These derived classes have strict and limited functionality and are unlikely to show up in user code (see `ChMatrixMBD.h`).
  - Note: for now, the ChVector and ChQuaternion classes were left unchanged.
  - See `demo_CH_linalg.cpp` for simple examples of matrix operations with the new Chrono classes and types.

4. Obsolete/eliminated Chrono classes
  - With the switch to Eigen, we **removed** `ChLinearAlgebra`.  More robust and varied matrix factorization and linear system solvers can be used directly from Eigen (see http://eigen.tuxfamily.org/dox/group__DenseLinearSolvers__chapter.html).
  - We also **removed** the custom sparse matrix classes `ChLinkedListMatrix` and `ChMapMatrix`.  

5. Some considerations for developers
  - Consult the Eigen documentation (http://eigen.tuxfamily.org/dox/) and FAQs to understand what Eigen provides and how it should be used (e.g., when it's meaningful/appropriate to use fixed-size Eigen objects)
  - Look at block operations with Eigen matrices and vectors (https://eigen.tuxfamily.org/dox/group__TutorialBlockOperations.html)These make code much more clear (contrast this with the use of the old "paste" functions which was obfuscated and prone to mistakes).   However, always measure performance impacts;  in some cases (especially with smaller matrices), explicit loops may be more efficient than Eigen block operations. 
  - Beware of aliasing issues (https://eigen.tuxfamily.org/dox/group__TopicAliasing.html).  
  - Beware of memory alignment issues (https://eigen.tuxfamily.org/dox/group__TopicUnalignedArrayAssert.html)
  In particular, if you create a class that has a fixed-size vectorizable Eigen type (a ChMatrixNM, a ChVectorN, or most common a ChMatrix33) make sure to overload its operator new.  For that, use the Eigen-provided macro `EIGEN_MAKE_ALIGNED_OPERATOR_NEW` (see https://eigen.tuxfamily.org/dox/group__TopicStructHavingEigenMembers.html)
  - When creating shared pointers, make sure to use **`chrono_types::make_shared`** (see below)

6. API and user code
  - Except for the limited situations where user code explicitly used the old-style matrix operations (which should now use the cleaner Eigen API; see e.g. https://eigen.tuxfamily.org/dox/group__TutorialMatrixArithmetic.html), the main impact on users has to do with the shared pointers in the Chrono public API.
  - The issue has to do with the fact that std::make_shared uses 'placement new' to create a shared pointer with a single memory allocation.  This means that std::make_shared will not use an overloaded 'operator new' for classes that provide it (for memory alignment considerations).
  - To maintain encapsulation (as much as possible) and not require users to know/care about the guts of Chrono (namely know which classes overload, or have a parent that overloads, their operator new), the solution we adopted is to provide **custom** make_shared functions (in the namespace chrono_types) and a mechanism to pick at compile-time which one should be used (conditional on the object's class having or not an overloaded operator new).   For classes that require aligned memory (i.e. classes that have an overloaded operator new), **`chrono_types::make_shared`** explicitly creates the shared_ptr.   Otherwise, it falls back on using std::make_shared (see `ChTypes.h`).
  - As such, user code should always create a shared_ptr using something like:
  ~~~.{.cpp}
  auto foo = chrono_types::make_shared<T>(bar);
  ~~~
  - See the various Chrono demos and tests for examples.

## [Changed] Eigen sparse matrices and updates to direct sparse linear solvers

Starting with this release, Chrono also uses Eigen for all sparse matrix needs (which are relatively limited and have little, if any, direct consequence on the public API).
A `ChSparseMatrix` is just a **type alias** to an Eigen SparseMatrix with double scalar type, row-major storage order, and int storage index type.  

1. The main effects on public API relate to concomitant updates we made to the sparse direct linear solvers (the Chrono::MKL interface to the Intel MKL Pardiso solver and the Chrono::Mumps interface to the MUMPS solver).  While we now rely on Eigen’s own interface to Pardiso, Chrono::Mumps still implements a custom interface to MUMPS (ChMumpsEngine).  

  For examples of usage, see `demo_FEA_cablesMKL` and `demo_FEA_cablesMUMPS`.

2. Both sparse direct solvers (and any others that may be provided in the future) share the same functionality in terms of controlling the identification and update of the matrix sparsity pattern.  The main features implemented in the base class `ChSolverDirect` are:
  - *sparsity pattern lock*
  The sparsity pattern lock skips sparsity identification or reserving memory for non-zeros on all but the first call to the solver setup. This feature is intended for problems where the system matrix sparsity pattern does not change (or changes very little) from call to call.  See ChSolverDirect::LockSparsityPattern.
  - *sparsity pattern learning*
  The sparsity pattern learning feature acquires the sparsity pattern in advance, in order to speed up matrix assembly.  Enabled by default, the sparsity matrix learner identifies the exact matrix sparsity pattern (without actually setting any non-zeros). See ChSolverDirect::UseSparsityPatternLearner.
  - In situations where the problem structure changes but relatively infrequently, it is still desirable to lock the sparsity pattern.  However, if using the sparsity pattern learner, an update must be explicitly triggered by the user after a problem modification (by calling `ChSparseDirect::ForceSparsityPatternUpdate`).  For an example, `see demo_FEA_beams_extrude`.
  - Finally, there is an option to provide an estimate for the matrix sparsity (a value in [0,1], with 0 corresponding to a fully dense matrix). When the sparsity pattern learner is disabled, this value is used if/when required to reserve space for matrix indices and non-zeros. See `ChSolverDirect::SetSparsityEstimate`.

3. If appropriate and warranted by the problem setup, it is *highly recommended* to enable the sparsity pattern lock. This can significantly improve performance for more complex problems (larger size and/or problems which include constraints).

# Release 4.0.0 (2019-02-22)

In addition to various bug fixes and enhancements, Chrono v4.0.0 includes the following main updates:
- Adopted Google test and benchmark libraries for unit testing and performance benchmarking.
  - these are set up as Git submodules
  - unit tests relocated under src/tests/unit_tests; several unit tests were migrated to use the Google test framework
    - examples in src/tests/benchmark_tests illustrate use of the Google benchmark framework
- Core Chrono module
  - new LinkMotor elements, for modeling linear and rotational motors
  - new parsers for generating Chrono models from ADAMS adm files and OpenSim osim files (these parsers provide partial support)
- Chrono::FEA
  - FEA support is now included in the core Chrono module and not as an optional module anymore
  - new IGA (isogeometric) beam element
  - new 8-node, high-order ANCF shell element
- Chrono::MUMPS
  - new optional module providing an interface to the MUMPS sparse direct linear solver
- Chrono::Distributed
  - new optional module for MPI_based distributed parallel simulation of granular dynamics problems
  - currently only supports SMC contact formulation (penalty approach) and a reduced number of collision shapes (spheres and triangular meshes)
- Chrono::FSI
  - support for Implicit Incompressible Smoothed Particle Hydrodynamics
  - support for fluid-solid interaction with ANCF cable/shell elements
  - new GPU-based sparse linear solvers via CUBLAS and CUSPARSE libraries
- Chrono::Python
  - Python interface to Chrono now distributed as an Anaconda package
  - new interface to the Chrono::MKL and Chrono::Cascade modules
  - several new demos, including demo for use with TensorFlow
- Chrono::Vehicle
  - new tire models (TMeasy, Pacejka89)
  - new templates for continuous-band tracks
  - new suspension templates
  - new vehicle models (generic sedan, UAZ van)
