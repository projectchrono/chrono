Coupling of a Chrono FEA beam with Chrono::FSI-SPH
==================================================

A flexible tapered beam, modeled with 8 Timoshenko beam elements and clamped at the bottom of a container, is impacted by
a collapsing granular (CRM) or water (CFD) column. This is the counterpart of the `flexible_cable` example for beam
elements whose nodes have rotational degrees of freedom. The container, the granular and water columns, and the length
and material of the beam are the same as in that example.

The problem is run with the program `demo_PRECICE_flexible_beam` (solid participant and Chrono::FSI-SPH fluid
participant).

Participants
------------

- **Solid** (`solid_chrono`): a Chrono MBS model containing the FEA mesh of the beam, clamped to the ground with a
  `NODE_FRAME` constraint with `lock_rotation`. There are two beam models:
  - *soft beam* (`mbs_model.yaml`, `mbs_participant.yaml`): Young's modulus 6e8;
  - *stiff beam* (`mbs_model_stiff.yaml`, `mbs_participant_stiff.yaml`): identical except for its Young's modulus
    (1.2e10).

  The beam has a circular cross-section, with a diameter that increases linearly from 0.015 at the free end to 0.025 at the
  clamp (the cable has a constant diameter of 0.02). In the YAML model, the beam is tapered because it has two sections:
  `section` at its start point and `section_end` at its end point.

  The beam nodes are exchanged through a `FEA_MESH_NODES` coupling mesh. The solid participant sends node positions,
  rotations, velocities, and accelerations, and receives nodal forces.
- **Fluid** (`fluid_sph`): granular (CRM) or water (CFD) column. The fluid participant represents the beam with a proxy
  mesh, built from the node positions given in its own specification file, which is used to generate the BCE markers of
  the beam (STAR pattern). It does not depend on the beam model. In particular, the width of the beam seen by the fluid is
  constant: it is set by the BCE marker pattern and the particle spacing, not by the diameter of the beam sections.

Use of the node rotations
-------------------------

The fluid participant places the BCE markers of the beam between the received node positions. In the `flexible_cable`
example, it places them along straight segments (`node_directions: NONE`). Here, it uses `node_directions: EXACT`: the
X axis of each beam node, obtained from the received rotations, is the direction of the beam at that node, and the
markers are placed along the smooth curve through the nodes with these directions. This curve follows the deformed beam
closely, and it includes the vertical direction of the beam at the clamp.

This requires that:

- the X axis of the beam nodes is along the beam, as for Euler and Timoshenko beams created from a YAML specification;
- the rotations are initialized (`initialize="true"` in the preCICE configuration files), so that the fluid participant
  starts from the actual initial directions.

The fluid participant returns only nodal forces, no torques. With another fluid solver, the solid participant can also
receive torques at the beam nodes: add a data block of type `TORQUES` to its `read_data` and to the preCICE
configuration.

preCICE configurations
----------------------

`precice_config_crm.xml` and `precice_config_cfd.xml` use a serial explicit coupling with the fluid participant first and
a time window equal to the integration step size. The solid participant runs second in each time window and reads the
fluid forces at the end of the window. The participants exchange data through the current directory.

Running
-------

Run the two participants in two different processes, from the same directory (e.g., the directory of the Chrono
executables), with the same fluid problem (`-f CRM` or `-f CFD`) and beam model (`-m soft_beam`, the default, or
`-m stiff_beam`):

```
demo_PRECICE_flexible_beam -p Solid -f CRM -m soft_beam
demo_PRECICE_flexible_beam -p Fluid_SPH -f CRM -m soft_beam
```

Other options: `--no_vis` (no run-time visualization), `--no_output` (no output), `--quiet` (no verbose terminal
output), `-c <file>` (another preCICE configuration file).

With output enabled (the default), the solid participant writes the trajectory of the top beam node to
`DEMO_OUTPUT/PRECICE_Flexible_Beam/<CRM|CFD>_<SOFT_BEAM|STIFF_BEAM>/results.txt`. The columns are the time, the x, y, and
z coordinates, the magnitude of the displacement, and the rotation angle from the initial configuration (in degrees). The
first five columns are the same as in the output of `demo_PRECICE_flexible_cable`, so the two can be compared.

Comparison with the cable
-------------------------

The mean diameter of the beam is that of the cable of the `flexible_cable` example, but the taper makes the beam about 2.4
times stiffer in bending at the clamp, where the bending moment is largest. The beam therefore deflects less:

- soft beam, granular column (`-f CRM`): the beam is bent over in about 0.6 s, like the cable. The cable then lies on the
  floor of the container, with its tip at a height of 0.02, while the tip of the beam stays at a height of about 0.1;
- stiff beam, water column (`-f CFD`): the peak tip displacement, at about 0.4 s, is 0.09 (0.15 for the cable).
