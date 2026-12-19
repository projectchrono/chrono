Floating Frame of Reference      {#manual_fea_ffrf}
===========================

A flexible component undergoing large rigid motion and small elastic deformation can be represented by a reduced body. A floating frame carries the rigid motion, and a few shapes computed from the finite element model describe deformation in that frame. Chrono uses a mean-axis frame and inertia invariants computed once from the mass matrix of the finite element model (Zwölfer and Gerstmayr, Acta Mechanica 232, 2021). The simulation cost is independent of the source mesh size.

- @ref chrono::fea::ChFfrfReduction "ChFfrfReduction" builds a model from an initialized, unstressed FEA mesh with displacement nodes or Euler beam elements. Craig-Bampton reduction uses static shapes for retained boundary coordinates and fixed-interface modes. Optional static shapes capture deformation due to gravity.
- @ref chrono::fea::ChFfrfBody "ChFfrfBody" simulates the component. It creates and owns its boundary nodes, which keep absolute coordinates for joints, loads, and SMC contact; get them with `GetBoundaryNodesXYZ()` or `GetBoundaryNodesXYZrot()`, and add a node-cloud contact surface on them with `AddContactNodeCloud`. The nodes have zero mass and inertia: the reduced body holds the FE mass. Do not add them to a mesh of your own; Chrono does not check this. Join several reduced bodies by links between their boundary nodes (`ChLinkMateFix` for nodes with rotations, `ChLinkNodeNode` otherwise).

Which reduction to use: `ChFfrfBody`, or @ref chrono::modal::ChCmsAssembly "ChCmsAssembly" of the [modal module](@ref manual_modal). Both carry the large rigid motion in a floating frame and describe small deformations with static and dynamic modes.

- `ChCmsAssembly` offers the Herting reduction, with free-free modes, besides Craig-Bampton. Its internal part can hold bodies, joints, and loads, with a static correction for the loads. It accepts any element with `ChNodeFEAxyzrot` nodes, such as Timoshenko beams and Reissner shells. Use it for components that need one of these.
- `ChFfrfBody` offers the reduction of solid elements, the import of Nastran models, component files, the recovery of section loads and stresses, the run-time display of the deformed body, SMC contact on the boundary nodes, and a simulation cost that does not depend on the size of the source mesh. It accepts displacement elements and Euler beams only, and it has no internal joints or loads.

Set up the source mesh in a separate system at its unstressed reference configuration. Call `Setup()` after making the final edits to the source mesh. In the simulated system, add the reduced body, place it with `Initialize` (links read the node poses when they are initialized, so place every body first), and define the links, loads, and contact surfaces. `Initialize` solves nothing: once every body is placed, call `ComputeCollisions()` and `DoAssembly(AssemblyAnalysis::Level::ACCELERATION)` to obtain consistent initial accelerations and reactions of the whole system. Use HHT with a direct solver (see the limits below for fast rotation).

~~~{.cpp}
source_sys.Add(source_mesh);
source_sys.Setup();
source_sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
auto data = ChFfrfReduction::Build(*source_mesh, boundary_nodes, num_modes);
ChFfrfReduction::SetModalDamping(data.model, 0.01);

auto body = chrono_types::make_shared<ChFfrfBody>(data.model);
sys.Add(body);
body->Initialize(ChFrame<>(data.reference_center, QUNIT));
const auto& nodes = body->GetBoundaryNodesXYZ();
// Attach the links, loads, and contact surfaces to these nodes here, then assemble the initial state once.
sys.ComputeCollisions();
sys.DoAssembly(AssemblyAnalysis::Level::ACCELERATION);
~~~

Use `data.Recover(body->GetFrame(), body->Evaluate().q)` to recover deformed internal nodes and, where available, Euler beam section forces or tetrahedron stresses. Beam section loads are given in the current section axes of each element end, with the moment the body applies at its boundary node, so the moments that two bodies joined at a cut report there agree up to second-order terms of the linear model; transverse forces carry a larger second-order error. `ChFfrfReduction::BuildFromMatrices` accepts assembled mass and stiffness matrices, and `ChFfrfNastranLoader` imports unconstrained solid models exported by Nastran-family codes. `WriteFile` and `ReadFile` save and load the reduction as a component file. A checkpoint (@ref chrono::ChCheckpointASCII "ChCheckpointASCII") holds the state of the bodies but not their reduced models, so load it into a system with bodies created from the same models. Use consistent units across the source model, imported matrices, and simulated system, with angles in radians.

A reduced body keeps no mesh, and the visual systems do not draw it. The VSG plugin @ref chrono::vsg3d::ChFfrfVisualizationVSG "ChFfrfVisualizationVSG" draws the deformed bodies from the data of their reductions (in memory or read from a component file): the outer surface of their solid elements, which the reduction keeps for this purpose, and their Euler beams as tubes with the draw shape of their section. Colors show the elastic displacement, the von Mises stress of 4-node tetrahedra, or a section load of the beams, and a GUI panel selects the quantity and scales the deformation. The plugin computes the display only at rendered frames and only for the drawn nodes, so it adds little to the cost of the simulation.

~~~{.cpp}
auto ffrf_vis = chrono_types::make_shared<ChFfrfVisualizationVSG>();
ffrf_vis->AddBody(body, data);
ffrf_vis->SetDataType(ChFfrfVisualizationVSG::DataType::ELEM_STRESS_VONMISES);
vis->AttachPlugin(ffrf_vis);  // vis: the ChVisualSystemVSG
~~~

In Python, the classes are in `pychrono.fea` and the plugin in `pychrono.vsg3d`. The matrices for `BuildFromMatrices` are `pychrono.ChSparseMatrix` objects, set from triplets or from SciPy sparse matrices, and a model read by `ChFfrfNastranLoader` passes to the reduction as it is. The demos in `src/demos/python/fea` include Python versions of the ladder and visualization demos.

Limits:

- Elastic deformation within each reduced body is linear in its floating frame. For problems sensitive to geometric stiffness, split the component into smaller reduced bodies and join their boundary nodes. The [substructuring demo](https://github.com/projectchrono/chrono/blob/main/src/demos/fea/demo_FEA_ffrf_substructuring.cpp) compares the estimated column buckling load with Euler's load as the number of bodies increases.
- The reduced body keeps the mass matrix of the source model. Chrono's corotational solid elements, bars, and Euler beams lump their mass at the nodes, so a coarse source mesh misplaces mass and weight: a horizontal cantilever of two beam elements sags 8 % too much under its own weight. This error falls with the square of the element size, and refining the source mesh does not change the simulation cost.
- One dense block couples all boundary coordinates (three or six for each node) with the frame and the modes. Its evaluation grows with the square of the number of these coordinates and its factorization with the cube, so the cost rises quickly with the number of boundary nodes. Retain only the nodes that carry joints, loads, or contact.
- HHT with numerical damping (alpha < 0, as by default) weights the force terms toward the previous step but not the mass term. The reduced body's velocity-dependent inertial forces are force terms, so a body rotating at the rate omega gains a spurious angular acceleration of about 0.2 |alpha| omega^3 h (h the step; measured on spinning free beams), which turns into an orientation error growing with the square of the simulated time. When the rotation is imposed, for example by a motor, the drive absorbs this acceleration instead, and each reduced body carries a spurious torque of about its own centroidal moment of inertia times 0.2 |alpha| omega^3 h (measured on a driven beam split into 4 and 8 bodies). The error is first order in the step and vanishes with alpha = 0, where HHT has no numerical damping (see `ChTimestepperHHT::SetAlpha`). For fast rotation, choose |alpha| and the step so that this error is acceptable; alpha = 0 removes it but leaves high-frequency content undamped.
- Explicit integrators are not supported. Detach links and loads on boundary nodes before removing a body from its system.
- `Initialize` sets the accelerations of the body and its boundary nodes and the body's reactions to zero. Without the `DoAssembly` call above, an implicit integrator starts from zero acceleration, and its first step misses about (1 - gamma) h a0 in velocity (h the step, a0 the consistent initial acceleration). `DoAssembly` does not handle NSC contacts present at the start (it returns `UNSUPPORTED_CONTACTS`; use SMC contact or a short settling run), nor unilateral constraints at the acceleration level alone (`UNSUPPORTED_UNILATERAL`). With redundant constraints (for example, a node clamped twice) the initial accelerations are unique, but the split of the reaction among the redundant constraints is not: `ChSolverSparseQR` returns the accelerations, while `ChSolverSparseLU` reports a failure.

See also the [ladder](https://github.com/projectchrono/chrono/blob/main/src/demos/fea/demo_FEA_ffrf_ladder.cpp), [boom](https://github.com/projectchrono/chrono/blob/main/src/demos/fea/demo_FEA_ffrf_boom.cpp), [substructuring](https://github.com/projectchrono/chrono/blob/main/src/demos/fea/demo_FEA_ffrf_substructuring.cpp), and [visualization](https://github.com/projectchrono/chrono/blob/main/src/demos/fea/demo_FEA_ffrf_visualization.cpp) demos.
