\mainpage Project Chrono API/SDK documentation (development branch)


<h3><a href="introduction_chrono.html">Overview</a></h3>

High level overview of Chrono's features and capabilities.

---

<h3><a href="install_guides.html">Installation Guides</a></h3>

Instructions for configuring, building, and installing Chrono and its optional modules.

Instructions for setting up an external project that uses Chrono.

---

<h3>User Manuals</h3>

- [Chrono Core](@ref manual_core)

  Detailed documentation of Chrono's main features.

- [Visualization](@ref manual_visualization)  

  Chrono support for run-time and off-line visualization

- [Chrono::Vehicle](@ref manual_vehicle)

  Ground vehicle modeling and simulation with the Chrono::Vehicle module

- [Chrono::FSI](@ref manual_fsi)

  Fluid-solid interaction with the Chrono::FSI-SPH and Chrono::FSI-TDPF modules

- [Chrono::preCICE](@ref manual_precice)

  Partitioned multi-physics co-simulation with the preCICE coupling library

- [Chrono::Sensor](@ref manual_sensor)

  Sensor modeling and simulation with the Chrono::Sensor module

- [Chrono::Parsers](@ref manual_parsers)
  
  tools to import external models and to interact with other languages

- [Chrono::Modal](@ref manual_modal)
  
  Modal reduction of Chrono assemblies by component mode synthesis

- [PyChrono](@ref pychrono_introduction)

  Overview of PyChrono, the Python API to Chrono libraries

- [SynChrono](@ref manual_synchrono)

  Distributed agent simulation with the SynChrono module

- [DEM-Engine](@ref manual_deme)

  External GPU solver for DEM simulations

- [Chrono::SolidWorks](@ref manual_chrono_solidworks)

  SolidWorks plugin for exporting CAD data to Chrono

- [Chrono::Blender](@ref introduction_chrono_blender)

  Add-on for importing Chrono simulations in Blender for rigging, editing and rendering

- [Chrono::ROS](@ref manual_ros)

  Integration with an external autonomy stack based on the Robot Operating System (ROS)

---

<h3>Developer Manuals</h3>

These manuals describe the internal design of Chrono. They are written for the Chrono development team and for users who extend Chrono with their own classes (for example a new physics item, actuator, FEA element, or node type).
They complement the User Manuals, which describe how to use Chrono, and the API reference, which documents individual classes and functions.

- [Physics Item Lifecycle](@ref physics_item_lifecycle)

  How physics items are initialized, set up, and updated during a simulation, and how checkpoints save and restore their state.

- [Guidelines for New Actuators](@ref actuator_guidelines)

  How to add an actuator model: the structure the actuators share, the functions a new one implements, its coupling with the multibody system, and its tests, demos and documentation.

---

<h3>Verification and Validation</h3>

These pages compare Chrono simulations with analytical solutions and reference results (verification) and with experiments (validation).
Each page describes the tests and how they were set up, compares the results, and points to the programs that reproduce them.

- [DEM Validation](@ref dem_validation)

---

<h3><a href="classes.html">API Reference</a></h3>

Doxygen documentation, accessible from buttons at the top of the page. For a quick overview of all the classes: [Class Index](classes.html).

---

<h3><a href="tutorial_root.html">Tutorials</a></h3>

Basic examples for various features in Chrono. Good place to get started with using Chrono.
