Install the MODAL module {#module_modal_installation}
==========================

[TOC]

Chrono::Modal enables **modal reduction** of large Chrono systems. It builds on the modal analysis classes and the iterative shift-and-invert eigenvalue solvers of the core Chrono module.

An extended description of the module can be found in the [Chrono::Modal](@ref manual_modal) user manual.


## Requirements

Chrono::Modal has no dependencies beyond those of the core Chrono module.


## Building instructions

1. Repeat the instructions for the [full installation](@ref tutorial_install_chrono).

2. Set `CH_ENABLE_MODULE_MODAL` to 'ON'.

3. Press 'Configure' again, then 'Generate', and proceed as usual in the installation instructions.

## How to use it

- Look at the [API section](group__modal__module.html) of this module for documentation about classes and functions.

- Look at the C++ source of [demos](https://github.com/projectchrono/chrono/tree/main/src/demos/modal) to learn how to use the functions of this module.
