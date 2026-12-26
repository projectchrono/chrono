YAML schema for Chrono MBS model specification {#YAML_schema_mbs_model}
=======================================

A Chrono YAML MBS model file defines a mechanical system and contains two main objects:
- The Chrono version (`chrono-version`) that is compatible with the YAML model specification.
  This is a string of the form `M.m` (major.minor) or `M.m.p` (major-minor-patch), although only the two fields are verified for compatibility.
- The `model` object that lists all physics items in the Chrono model.

## Model specification

The `model` object in a Chrono YAML model specification file defines:
    1. **Bodies**: (Required) rigid bodies that carry mass and inertia and, optionally, collision and visualization geometry
    2. **Joints**: connection between a pair of bodies, specified either as a kinematic (ideal) joint or as a bushing
    3. **Passive force elements**: translational and rotational linear or non-linear spring-damper force elements acting between two rigid bodies
    4. **Motors and actuators**: 
        - translational and rotational motors acting between two rigid bodies at the position (displacement or angle), velocity (linear or angular speed), or force (force or torque) levels. Motors are specified through a time function for the control input (position, velocity, or force)
        - external actuators
    5. **Constraints**: additional constraint equations between bodies
    6. **External loads**: external loads applied to bodies

<div class="ce-info">
Enum values for various object types in the model description YAML file can be provided using any desired case.
For example, a "point-line" joint can be specified using any of `point_line`, `POINT_LINE`, `Point_Line`, `POinT_liNE`, etc.
</div>

The table below lists the main fields of the `model` object:

| Property | Description | Type | Available Values | Required | Default |
|-------|-------------|------|----------|---------|---------|
| `name` | Optional model name for identification | string | -- | No | 'YAML model' |
| `angle_degrees` | Whether angles are in degrees (true) or radians (false) | boolean | -- | No | true |
| `data_path` | Configuration for data file locations | object, see below | -- | No | using absolute paths |
| `bodies` | Array of body objects | array[`body`] | -- | Yes | -- |
| `joints` | Array of joint objects | array[`joint`] | -- | No | -- |
| `constraints` | Array of constraint objects | array[`constraint`] | -- | No | -- |
| `tsdas` | Array of TSDA (translational spring-damper) objects | array[`tsda`] | -- | No | -- |
| `rsdas` | Array of RSDA (rotational spring-damper) objects | array[`rsda`] | -- | No | -- |
| `motors` | Array of motor objects | array[`motor`] | -- | No | -- |
| `body_loads` | Array of external loads applied to bodies | array[`body_load`] | -- | No | -- |
| `load_controllers` | Array of body loads applied by external controllers | array[`body_load`] | -- | No | -- |
| `FEA` | Finite element components of the model | object, see below | -- | No | -- |

The `data_path` object can have the following fields if specified:

| Field | Description | Type | Available Values | Required | Default |
|-------|-------------|------|----------|---------|---------|
| `type` | Type of data path | string | `RELATIVE` or `ABSOLUTE` | Yes | -- |
| `root` | Root directory for data file locations | string | -- | No | `.` (current directory) |

### Bodies

Each body represents a physical object in the simulation with the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the body | string | -- | Yes | -- |
| `fixed` | Indicates if body fixed relative to global frame | boolean | -- | No | false |
| `mass` | Mass in kg | double | -- | Yes, if body not fixed | -- |
| `com`->`location` | Origin of the COM frame relative to body reference frame | array[3] | -- | No | [0, 0, 0] |
| `com`->`orientation` | Orientation of the COM frame relative to body reference frame | array[3] or array[4] | -- | No | identity rotation |
| `inertia`->`moments` | Moments of inertia [Ixx, Iyy, Izz] relative to centroidal frame | array[3] | -- | Yes, if body not fixed | -- |
| `inertia`->`products` | Products of inertia [Ixy, Iyz, Izx] relative to centroidal frame | array[3] | -- | No | [0, 0, 0] |
| `location` | Origin of the body reference frame, relative to model frame | array[3] | -- | Yes | -- |
| `orientation` | Orientation of the body reference frame relative to model frame | array[3] or array[4] | -- | No | identity rotation |
| `initial_linear_velocity` | Initial linear velocity of the origin of the body reference frame, expressed in the model frame | array[3] | -- | No | [0, 0, 0] |
| `initial_angular_velocity` | Initial angular velocity of the body, expressed in the body reference frame, in radians per unit of time | array[3] | -- | No | [0, 0, 0] |
| `contact` | List of contact materials, `materials` and collision shapes, `shapes` | object, see below | -- | No | no contact |
| `visualization` | List of visualization shapes, `shapes` | object, see below | -- | No | no visualization |

**Note:** `orientation` can be specified as Euler Cardan angles [yaw, pitch, roll] or quaternion [e0, e1, e2, e3]

#### Body Contact Properties

The collision of a body is specified through a list of contact material, `materials` and a list of collision shapes, `shapes`.
The model can have more `shapes` than `materials`, and the user needs to specify which `shape` is associated with which `material`.
Depending on the contact method, smooth contact formulation (SMC) or non-smooth contact formulation (NSC), the same contact parameters, such as `coefficient_of_friction` and `coefficient_of_restitution`, can result in different physics. When using the SMC formulation, the user can specify material-based properties, such as `Youngs_modulus` and `Poisson_ratio`, or spring-damper coefficients for modeling contact, such as `normal_stiffness` and `normal_damping`.

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `materials` | Contact material properties | array[`material`], see Contact Material below | -- | Yes | -- |
| `shapes` | Collision shapes for contact detection | array[`shape`], see Collision Shape below | -- | Yes | -- |

##### Contact Material

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the material | string | -- | Yes | -- |
| `coefficient_of_friction`    | Friction coefficient | double | -- | No | 0.8 |
| `coefficient_of_restitution` | Coefficient of restitution | double | -- | No | 0.01|
| `physical_properties` | (SMC only) contact material-based properties, such as Young's modulus and Poisson's ratio | object | -- | No | see below |
| `coefficients`         | (SMC only) contact spring-damper coefficients, such as normal stiffness and damping       | object | -- | No | see below |
<br>
Properties for `material`->`physical__properties`:
| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `Young_modulus` | Young's modulus of the material | double | -- | Yes | 2e7 |
| `Poisson_ratio`  | Poisson's ratio of the material | double | -- | Yes | 0.3 |
<br>
Properties for `material`->`coefficients`:
| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `normal_stiffness`     | Normal stiffness coefficient     | double | -- | Yes | 2e5 |
| `normal_damping`       | Normal damping coefficient       | double | -- | Yes | 40 |
| `tangential_stiffness` | Tangential stiffness coefficient | double | -- | Yes | 2e5 |
| `tangential_damping`   | Tangential damping coefficient   | double | -- | Yes | 20 |

##### Collision Shape

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `type` | Collision shape type | string | `SPHERE`, `BOX`, <br> `CYLINDER`, `MESH`, <br> `HULL` | Yes | -- |
| `material` | Name of the contact `material` used for the shape, see above | string | -- | Yes | -- |
| `location` | Shape location relative to body reference frame | array[3] | -- | Yes , except for `MESH` | [0, 0, 0] for `MESH` |
| `orientation` | Shape orientation relative to body reference frame | array[3] or array[4] | -- | Yes , except for `MESH` | identity rotation for `MESH` |
| `radius` | Radius for `SPHERE` and `CYLINDER` shapes | double | -- | Yes |-- |
| `dimensions` | Dimensions [length, width, height] for `BOX` shape | array[3] | -- | Yes | -- |
| `axis` | Axis direction for `CYLINDER` shape | array[3] | -- | Yes | -- |
| `length` | Length for `CYLINDER` shape | double | -- | Yes | -- |
| `filename` | Filename for `HULL` and `MESH` shapes | string | -- | Yes | -- |
| `contact_radius` | Contact radius for `MESH` shape | double | -- | No | 0 |
| `scale` | Scale factor for `MESH` shape | double | -- | No | 1.0 |

#### Body Visualization Properties

The visualization of the body can either be one single `model_file` and/or a list of `shapes` (of type `SPHERE`, `BOX`, `CYLINDER`,or `MESH`).
If provided, a `model_file` is passed directly, as-is to the run-time visualization system.
On the other hand, a `MESH` shape is assumed to be provided only through an OBJ Wavefront file and also provides support for translating, rotating, and scaling.

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `model_file` | Path to the model file for visualization | string | -- | No | -- |
| `shapes` | List of shapes for visualization | array, see below | -- | No | -- |

##### Visualization Shapes

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `type` | Visualization shape type | string | `SPHERE`, `BOX`, <br> `CYLINDER`, `MESH` | Yes | -- |
| `location` | Shape location relative to body reference frame | array[3] | -- | Yes , except for `MESH` | [0, 0, 0] for `MESH` |
| `orientation` | Shape orientation relative to body reference frame | array[3] or array[4] | -- | Yes , except for `MESH` | identity rotation for `MESH` |
| `radius` | Radius for `SPHERE` and `CYLINDER` shapes | double | -- | Yes | -- |
| `dimensions` | Dimensions [length, width, height] for `BOX` shape | array[3] | -- | Yes | -- |
| `axis` | Axis direction for `CYLINDER` shape | array[3] | -- | Yes | -- |
| `length` | Length for `CYLINDER` shape | double | -- | Yes | -- |
| `filename` | Filename for `MESH` shapes | string | -- | Yes | -- |
| `scale` | Scale factor for `MESH` shape | double | -- | No | 1.0 |
| `color` | Color of the shape in RGB format [r, g, b] | array[3] | -- | No | [-1, -1, -1] |

### Joints

Joints are connection between two bodies and constrain their relative motion.
They can be represented through constraints (ideal kinematic joints) or through stiff compliance (bushings).
Currently supported joint `type` are: `LOCK`, `REVOLUTE`, `SPHERICAL`, `PRISMATIC`, `CYLINDRICAL`, `UNIVERSAL`, `POINT_LINE`, `POINT_PLANE`.

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `type` | Joint type | string | `LOCK`,<br> `REVOLUTE`,<br>`SPHERICAL`,<br>`PRISMATIC`,<br>`CYLINDRICAL`,<br>`UNIVERSAL`,<br>`POINT_LINE`,<br>`POINT_PLANE` | Yes | -- |
| `name` | Unique identifier for the joint | string | -- | Yes | -- |
| `body1` | Name of the first body to connect | string | -- | Yes | -- |
| `body2` | Name of the second body to connect | string | -- | Yes | -- |
| `location` | Joint location | array[3] | -- | Yes | -- |
| `axis` | Axis of motion for revolute/prismatic/cylindrical joints; for spherical joints, axis of the cone that limits the motion | array[3] | -- | Yes, except for spherical joints without `limits` | -- |
| `axis1` | First axis for universal joints | array[3] | -- | Yes | -- |
| `axis2` | Second axis for universal joints | array[3] | -- | Yes | -- |
| `limits` | Motion limits of a kinematic joint | object, see below | -- | No | no limits |
| `bushing_data` | Bushing compliance data; if not present, the joint is kinematic | object | -- | No | no bushing |

The `bushing_data` models compliance behavior along the joint's constrained degrees of freedom (i.e., relaxations of the rigid constraints for an ideal kinematic joint). 
Note that a `joint` of type `PRISMATIC`, `CYLINDRICAL`, `POINT_LINE` or `POINT_PLANE` is prohibited.

For the constrained DOF, one can specify stiffness and damping coefficients, 

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `stiffness_linear` | Linear stiffness coefficient for "constrained" translational DOFs | double | -- | Yes | -- |
| `damping_linear` | Linear damping coefficient for "constrained" translational DOFs | double | -- | Yes | -- |
| `stiffness_rotational` | Rotational stiffness coefficient for "constrained" rotational DOFs | double | -- | Yes | -- |
| `damping_rotational` | Rotational damping coefficient for "constrained" rotational DOFs | double | -- | Yes | -- |
| `DOF` | Degree of freedom specific properties | object | -- | No | all 0.0 |

Optionally, one can apply compliance to the unconstrained DOF using a nested `DOF` object, for example:

```yaml
bushing_data:
  stiffness_linear: 7e7
  damping_linear: 0.35e5
  stiffness_rotational: 1e5
  damping_rotational: 5e3
  DOF:
    stiffness_linear: 5000
    damping_linear: 50
    stiffness_rotational: 500
    damping_rotational: 25
```

If the `DOF` object is not present, the linear and rotational stiffness and damping in the direction of the unconstrained DOF of the bushing are all set to 0.0.

The `limits` object restricts the motion of a kinematic joint along its free directions. Its content depends on the joint type:

| Joint type | Limited coordinate | Specification |
|------------|--------------------|---------------|
| `REVOLUTE` | Rotation about `axis` | `min` and/or `max` |
| `PRISMATIC` | Translation along `axis` | `min` and/or `max` |
| `CYLINDRICAL` | Translation along `axis` and rotation about `axis` | `translation` and/or `rotation`, each with `min` and/or `max` |
| `POINT_LINE` | Translation along the line (the X axis of the model frame) | `min` and/or `max` |
| `POINT_PLANE` | Translations in the plane (along the X and Y axes of the model frame) | `x` and/or `y`, each with `min` and/or `max` |
| `SPHERICAL` | Angle between the directions of `axis` on the two bodies (cone angle) | `max` (compliant limit only) |

Joints of type `LOCK` and `UNIVERSAL`, and joints with `bushing_data`, do not support limits.

The limited coordinate describes the motion of `body1` relative to `body2`, measured from the initial configuration. This is the same convention as for a motor between the two bodies. The coordinate is 0 in the initial configuration, so the range must include 0 (`min` <= 0 <= `max`).

Each of `min` and `max` is either a number, for a rigid limit, or an object with the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `value` | Limit value (angle or displacement) | double | [-180, 180] degrees for an angle | Yes | -- |
| `cushion` | Width of the compliant zone before the limit (angle or displacement) | double | positive | No | no compliant zone |
| `stiffness` | Stiffness in the compliant zone | double | positive | Yes, if `cushion` present | -- |
| `damping` | Damping in the compliant zone | double | non-negative | No | 0.0 |

The angles `value` and `cushion` are in degrees or radians, depending on the model setting `angle_degrees`; rotational `stiffness` and `damping` are always per radian.

The limits are rigid. If a `cushion` is specified, a spring-damper opposes the motion in the last part of the range, before the rigid limit is reached. If both limits have a cushion, the two cushions cannot overlap. Joint limits can be used with all solvers, including the direct linear solvers.

A joint can be limited at one end only. For a rotation, the other end is then free up to about one full turn.

For example, a revolute joint with a rigid lower limit and a cushioned upper limit, and a cylindrical joint that can only extend:

```yaml
- name: hinge
  type: REVOLUTE
  # ...
  limits:
    min: -30
    max:
      value: 60
      cushion: 5
      stiffness: 500
      damping: 10

- name: strut
  type: CYLINDRICAL
  # ...
  limits:
    translation:
      min: 0
      max: 0.4
```

The limit of a spherical joint is compliant only and requires a `cushion`: the spring-damper acts from the angle `value` - `cushion` on, and its torque keeps increasing beyond `value`. For example, a spherical joint with a cone of 40 degrees about the vertical direction, with a compliant zone that starts at 30 degrees:

```yaml
- name: ball_joint
  type: SPHERICAL
  # ...
  axis: [0, 0, 1]
  limits:
    max:
      value: 40
      cushion: 10
      stiffness: 1000
      damping: 20
```


### Constraints
Constraints connect two bodies and constrain their relative motion. Supported constraint `type` are: `DISTANCE`, `REVOLUTE-SPHERICAL`, `REVOLUTE-TRANSLATIONAL`. 

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `type` | Constraint type | string | `DISTANCE`,<br>`REVOLUTE-SPHERICAL`,<br>`REVOLUTE-TRANSLATIONAL` | Yes | -- |
| `name` | Unique identifier for the constraint | string | -- | Yes | -- |
| `body1` | Name of the first body to connect | string | -- | Yes | -- |
| `body2` | Name of the second body to connect | string | -- | Yes | -- |
| `point1` | Point on body1 expressed in global frame | array[3] | -- | Yes | -- |
| `point2` | Point on body2 expressed in global frame | array[3] | -- | Yes | -- |

### Passive spring-damper force elements

There are two types of spring-damper elements, translational (TSDA) and rotational (RSDA).

#### Translational spring-dampers

TSDA elements apply forces on the connected bodies.
In the YAML specification file, they are listed in an array `tsdas` containing objects with the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the force element | string | -- | Yes | -- |
| `body1` | Name of the first body to connect | string | -- | Yes | -- |
| `body2` | Name of the second body to connect | string | -- | Yes | -- |
| `point1` | Point on body1 expressed in global frame [x,y,z] | array[3] | -- | Yes | -- |
| `point2` | Point on body2 expressed in global frame [x,y,z] | array[3] | -- | Yes | -- |
| `free_length` | TSDA free length | double | -- | Yes | -- |
| `preload` | preload force | double | -- | No | 0 |
| `minimum_length` | Minimum TSDA length | double | -- | No | -- |
| `maximum_length` | Maximum TSDA length | double | -- | No | -- |
| `visualization` | Visualization properties of the TSDA element | object | -- | No | no visualization |


For linear spring-dampers, use the `spring_coefficient` and `damping_coefficient` properties. 
For example:

```yaml
tsdas:
  - name: linear_spring_damper
    body1: first_body
    body2: second_body
    point1: [6.5, 0, 0]
    point2: [5.5, 0, 0]
    spring_coefficient: 50.0
    damping_coefficient: 5.0
    free_length: 1.0
    visualization:
      type: SPRING
      radius: 0.05
      resolution: 80
      turns: 15
```

A degressive damper is obtained by specifying `damping_coefficient` together with both
`degressivity_compression` and `degressivity_expansion` (and no `spring_coefficient`):

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `degressivity_compression` | Degressivity coefficient in compression | double | -- | Yes for degressive damper | -- |
| `degressivity_expansion` | Degressivity coefficient in expansion | double | -- | Yes for degressive damper | -- |

For nonlinear behavior, use `spring_curve_data` and/or `damping_curve_data` and/or the pair `deformation`/`map_data`. 
These properties allow specification of spring-damper characteristics as tabular data (which will be linearly interpolated by Chrono at run-time). 
For example:

```yaml
tsdas:
  - name: nonlinear_spring_damper
    body1: first_body
    body2: second_body
    point1: [6.5, 0, 0]
    point2: [5.5, 0, 0]
    deformation: [ 0.273304, 0.278384, 0.283464, 0.288544, 0.293624, 0.324104, 0.343002, 0.361899, 0.380797, 0.399694, 0.418592, 0.423672, 0.428752, 0.433832, 0.438912 ],
    map_data: [
      [ -0.666667, -5691.62, -5691.62, -5691.62, -5691.62, -5691.62, -9690.35, -9690.35, -9690.35, -9690.35, -9690.35, -9690.35, -5691.62, -5691.62, -5691.62, -5691.62 ],
      [ -0.333333, -2845.81, -2845.81, -2845.81, -2845.81, -2845.81, -4845.17, -4845.17, -4845.17, -4845.17, -4845.17, -4845.17, -2845.81, -2845.81, -2845.81, -2845.81 ],
      [ 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 ],
      [ 0.333333, 21307.1, 21307.1, 21307.1, 21307.1, 21307.1, 11675.1, 11675.1, 11675.1, 11675.1, 11675.1, 11675.1, 21307.1, 21307.1, 21307.1, 21307.1 ],
      [ 0.666667, 42614.2, 42614.2, 42614.2, 42614.2, 42614.2, 23350.2, 23350.2, 23350.2, 23350.2, 23350.2, 23350.2, 42614.2, 42614.2, 42614.2, 42614.2 ]
    ]
```

Optionally, a `visualization` object specifies rendering of the TSDA element:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `type` | Type of visualization geometry | string | `SEGMENT`,`SPRING` | YES | -- |
| `color` | RGB color of the element `[r, g, b]` | array[3] | -- | No | [0, 0, 0] |
| `radius` | Radius of the visualized TSDA geometry (if `SPRING`) | double | -- | No | 0.05 |
| `resolution` | Number of subdivisions along one coil turn (if `SPRING`) | integer | -- | No | 65 |
| `turns` | Number of coil turns (if `SPRING`) | integer | -- | No | 5 |

#### Rotational spring-dampers

Rotational spring-damper elements (RSDA) apply torques between the two connected bodies. 
In the YAML specification file, they are listed in an array `rsdas` containing objects with the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the element | string | -- | Yes | -- |
| `body1` | Name of the first body to connect | string | -- | Yes | -- |
| `body2` | Name of the second body to connect | string | -- | Yes | -- |
| `location` | RSDA location expressed in global frame [x,y,z] | array[3] | -- | No | [0, 0, 0] |
| `axis` | RSDA axis expressed in global frame [x,y,z] | array[3] | -- | Yes | -- |
| `free_angle` | RSDA free angle | double | -- | Yes | -- |
| `preload` | preload torque | double | -- | No | 0 |
| `spring_coefficient`  | Linear spring coefficient | double | -- | Yes for linear spring | -- |
| `damping_coefficient` | Linear damping coefficient | double | -- | Yes for linear damper | -- |
| `spring_curve_data`   | Nonlinear spring curve data [[angle, torque], ...] | array, see above | -- | Yes for nonlinear spring | -- |
| `damping_curve_data`  | Nonlinear damping curve data [[angular velocity, torque], ...] | array, see above | -- | Yes for nonlinear damper | -- |

Linear or non-linear RSDA torques are specified similarly to corresponding linear or non-linear forces for a TSDA.


### Body Loads

Body loads represent external forces or torques applied to specific bodies in the simulation. 

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the body load | string | -- | Yes | -- |
| `type` | Type of body load | string | `FORCE`, `TORQUE` | Yes | -- |
| `body` | Name of the body to which the load is applied | string | -- | Yes | -- |
| `load` | Load vector for force or torque | array[3] | -- | Yes | -- |
| `local_load` | Whether `load` is applied in local body frame (true) or global frame (false) | boolean | -- | Yes | -- |
| `point` | (`FORCE` only) Location of the applied `load` | array[3] | -- | Yes for `FORCE` | -- |
| `local_point` | (`FORCE` only) Whether `point` is specified in local body frame (true) or global frame (false) | boolean | -- | Yes for `FORCE` | -- |

### Motors
Motors are used to apply forces or torques to bodies. Supported motor `type` are: `LINEAR`, `ROTATION`. `LINEAR` motors apply forces along a specified `axis`, while `ROTATION` motors apply torques.

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the motor | string | -- | Yes | -- |
| `type` | Type of motor | string | `LINEAR`,<br>`ROTATION` | Yes | -- |
| `body1` | Name of the first body to connect | string | -- | Yes | -- |
| `body2` | Name of the second body to connect | string | -- | Yes | -- |
| `location` | Motor location expressed in the global frame at [x,y,z] | array[3] | -- | Yes | -- |
| `axis` | Motor axis expressed in the global frame at [x,y,z] | array[3] | -- | Yes | -- |
| `actuation_type` | Type of actuation | string | `POSITION`,<br>`SPEED`,<br>`FORCE` | Yes | -- |
| `actuation_function` | Function of time defining the actuation | object | -- | Yes | -- |
| `guide` | Guide constraint for linear motors | string | `FREE`,<br>`PRISMATIC`,<br>`SPHERICAL` | No | `PRISMATIC` |
| `spindle` | Spindle constraint for rotational motors | string | `FREE`,<br>`REVOLUTE`,<br>`CYLINDRICAL` | No | `REVOLUTE` |

### Functions

A `function` object is used to specify actuation inputs. The only required field is `type`, which determines which additional fields are valid. Supported function types include:

- `CONSTANT` defines a function with a fixed `value`;
- `POLYNOMIAL` defines a polynomial function of the form `f(x) = a₀ + a₁x + a₂x² + ...` using the `coefficients` field: `[a₀, a₁, a₂, ...]`;
- `SINE` defines a sinusoidal function with `amplitude`, `frequency` and `phase`;
- `RAMP` defines a ramp function with `slope` and `intercept`;
- `DATA` interpolates a series of data points (see below);
- `CONTROLLER` indicates that an external controller will be provided to provide the function value.

A function of `DATA` type uses linear interpolation between the specified data points:
```yaml
type: DATA
data:
  - [0.0, 0.0]
  - [1.0, 5.0]
  - [2.0, 2.5]
```

All function types (except `CONTROLLER`) can include an optional `repeat` field to periodically replicate the function. 
For example:
```yaml
repeat:
  start: 1.0
  width: 2.0
  shift: 3.0
```
### Finite element components

Finite element components are listed in an `FEA` object.
This object requires the Chrono::FEA module; in a build without it, the entire `FEA` object is ignored with a warning.

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `beam_sections` | Array of beam section definitions, referenced by name from `beams` | array | -- | No | -- |
| `materials` | Array of FEA material definitions, referenced by name from `beams` and `shells` | array | -- | No | -- |
| `beams` | Array of FEA beams | array | -- | No | -- |
| `shells` | Array of FEA shells | array | -- | No | -- |
| `constraints` | Array of constraints involving FEA nodes | array | -- | No | -- |

Note that FEA support in the YAML parser is still partial.
All beam element types are implemented, but of the FEA material types only `BEAM_ANCF` is implemented, and shell elements
and `NODE_FACE` constraints are not implemented.
Specifying an unimplemented type raises a run-time error.

#### Beam sections

Each entry of `beam_sections` specifies the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the section | string | -- | Yes | -- |
| `type` | Beam section type | string | `EULER_SIMPLE`,`ANCF_CABLE`,<br>`COSSERAT`,`TIMOSHENKO` | Yes | -- |
| `Young_modulus` | Young's modulus | double | -- | Yes | -- |
| `Poisson_ratio` | Poisson's ratio | double | -- | One of `Poisson_ratio` and `shear_modulus`, except for `ANCF_CABLE` | -- |
| `shear_modulus` | Shear modulus | double | -- | One of `Poisson_ratio` and `shear_modulus`, except for `ANCF_CABLE` | -- |
| `density` | Material density | double | -- | Yes | -- |
| `Rayleigh_damping` | Stiffness-proportional Rayleigh damping factor | double | -- | Yes, for `ANCF_CABLE` | 0 |
| `diameter` | Diameter of a circular section | double | -- | Yes, for `ANCF_CABLE` | -- |
| `dimensions` | Dimensions of a rectangular section, along its Y and Z axes | array[2] | -- | No | -- |
| `area` | Area of a section defined by its area properties | double | -- | No | -- |
| `Iyy`, `Izz` | Second moments of area, for bending about the section Y and Z axes | double | -- | Yes, with `area` | -- |
| `J` | Torsion constant | double | -- | Yes, with `area` | -- |
| `Ks_y`, `Ks_z` | Shear coefficients along the section Y and Z axes | double | -- | Yes, with `area`, for `COSSERAT` and `TIMOSHENKO` | -- |

Each beam type requires a section of the corresponding type:

| Beam type | Section type |
|-----------|--------------|
| `EULER` | `EULER_SIMPLE` |
| `ANCF_CABLE` | `ANCF_CABLE` |
| `IGA` | `COSSERAT` |
| `TIMOSHENKO` | `TIMOSHENKO` |

All sections are homogeneous, with the elastic, shear, and mass centers on the beam centerline. The section is constant along
the beam, except for a tapered `TIMOSHENKO` beam (see below).
The cross-section of an `EULER_SIMPLE`, `COSSERAT`, or `TIMOSHENKO` section is given by exactly one of `diameter`,
`dimensions`, or `area` (together with the other area properties). The torsion constant and the shear coefficients of
circular and rectangular sections are calculated. The Y axis of the section is the `up` direction of the beam.

#### FEA materials

Each entry of `materials` specifies the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the material | string | -- | Yes | -- |
| `type` | FEA material type | string | `BEAM_ANCF`,`HEXA_ANCF`,<br>`SHELL_ANCF`,`SHELL_KIRCHHOFF`,<br>`SHELL_REISSNER` | Yes | -- |
| `density` | Material density | double | -- | Yes, for `BEAM_ANCF` | -- |
| `Young_modulus` | Young's modulus | double | -- | Yes, for `BEAM_ANCF` | -- |
| `Poisson_ratio` | Poisson's ratio | double | -- | Yes, for `BEAM_ANCF` | -- |
| `shear_correction` | Shear correction factors along the section Y and Z axes (`BEAM_ANCF`) | array[2] | -- | No | factors of a rectangular section |

A `BEAM_ANCF` material is isotropic and is used by the `ANCF_3243` and `ANCF_3333` beams.

#### Beams

Each beam is a straight run of `num_elements` elements from `start_point` to `end_point` and constitutes one mesh,
referenced by name from the FEA constraints.

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the beam, used as the mesh name in FEA constraints | string | -- | Yes | -- |
| `type` | Beam element type | string | `EULER`,`ANCF_CABLE`,<br>`ANCF_3243`,`ANCF_3333`,<br>`IGA`,`TIMOSHENKO` | Yes | -- |
| `num_elements` | Number of elements along the beam | integer | -- | Yes | -- |
| `start_point` | Location of the first beam node | array[3] | -- | Yes | -- |
| `end_point` | Location of the last beam node | array[3] | -- | Yes | -- |
| `section` | Name of a section defined in `beam_sections` | string | -- | Yes, for `EULER`, `ANCF_CABLE`, `IGA`, `TIMOSHENKO` | -- |
| `section_end` | Name of the section at `end_point`, for a tapered beam (`TIMOSHENKO`) | string | -- | No | uniform beam |
| `material` | Name of a material defined in `materials` | string | -- | Yes, for `ANCF_3243`, `ANCF_3333` | -- |
| `section_dimensions` | Dimensions of the rectangular cross-section, along its Y and Z axes | array[2] | -- | Yes, for `ANCF_3243`, `ANCF_3333` | -- |
| `up` | Direction of the Y axis of the cross-section; must not be parallel to the beam | array[3] | -- | Yes, except for `ANCF_CABLE` | -- |
| `struct_damping` | Structural damping coefficient (`ANCF_3243` and `ANCF_3333`) | double | -- | No | 0 |
| `spline_order` | Order of the spline (`IGA`) | integer | -- | No | 3 |
| `initial_velocity_body` | Name of a body whose rigid motion the beam has initially | string | -- | No | -- |
| `initial_linear_velocity` | Initial linear velocity of the beam at `start_point` | array[3] | -- | No | [0, 0, 0] |
| `initial_angular_velocity` | Initial angular velocity of the beam, in radians per unit of time | array[3] | -- | No | [0, 0, 0] |
| `visualization` | Visualization settings for this beam mesh | object | -- | No | no visualization |
| `output_nodes` | Beam nodes included in the simulation output | string or array[int] | `all` or a list of node indices | No | no output |

A `TIMOSHENKO` beam is tapered if `section_end` is specified: `section` is then the section at `start_point`, and
`section_end` the section at `end_point`. Both must define the cross-section in the same way, with `diameter`, `dimensions`, or
the area properties. The dimensions and the material properties vary linearly along the beam. If the area properties are given,
they vary like those of a section with linearly varying dimensions: the square root of the area and the fourth roots of
`Iyy`, `Izz`, and `J` vary linearly. Each element uses the average stiffness between its two nodes, so the number of elements
affects the accuracy.

The initial velocities of the beam nodes are those of a rigid motion of the undeformed beam. This motion is either that of a
body, at the initial velocities of the body (`initial_velocity_body`), or specified by the linear velocity of the first beam
node and the angular velocity, in the same frame as `start_point`. These two options cannot be combined. For a beam attached
to a moving body, use `initial_velocity_body`, so that the velocities satisfy the constraints from the start.

The beam nodes are numbered from 1 (the node at `start_point`) to the number of nodes (the node at `end_point`), which
depends on the beam type:

| Beam type | Number of nodes | Notes |
|-----------|-----------------|-------|
| `EULER`, `TIMOSHENKO`, `ANCF_CABLE`, `ANCF_3243` | `num_elements + 1` | nodes at the element ends |
| `ANCF_3333` | `2 * num_elements + 1` | nodes at the element ends and midpoints |
| `IGA` | `num_elements + spline_order` | control points of the spline; only the first and last ones are always on the beam centerline |

If output is enabled in the simulation specification file, the selected beam nodes are written to output with their
positions and velocities, as well as their orientations and angular velocities (`EULER`, `IGA`, and `TIMOSHENKO` beams) or
their first slope vector (ANCF beams), all expressed in the absolute frame. The first slope vector is along the beam for
`ANCF_CABLE` and `ANCF_3243` beams, and along the section Y axis for `ANCF_3333` beams.

#### FEA constraints

Each entry of `constraints` specifies the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `name` | Unique identifier for the constraint | string | -- | Yes | -- |
| `type` | Constraint type | string | `NODE_FRAME`,`NODESLOPE_FRAME`,<br>`NODE_NODE`,`NODE_FACE` | Yes | -- |
| `node` | Constrained node | object | -- | Yes, for `NODE_FRAME` and `NODESLOPE_FRAME` | -- |
| `body` | Name of the connected body | string | -- | Yes, for `NODE_FRAME` and `NODESLOPE_FRAME` | -- |
| `body_direction` | Direction on the body to which the node slope is constrained, in the body frame | array[3] | -- | Yes, for `NODESLOPE_FRAME` | -- |
| `node1` | First constrained node | object | -- | Yes, for `NODE_NODE` | -- |
| `node2` | Second constrained node | object | -- | Yes, for `NODE_NODE` | -- |
| `lock_rotation` | Whether to constrain also the relative rotation (`NODE_FRAME` and `NODE_NODE`) | boolean | -- | No | `false` |

The constraint types are:
- `NODE_FRAME` connects a node to a body. The node stays at its initial location relative to the body. With
  `lock_rotation`, the beam is clamped to the body at that node.
- `NODE_NODE` connects two nodes, which must be at the same location. With `lock_rotation`, the two beams keep their
  relative orientation at these nodes, as if they were welded. The beams can be of different types, but `lock_rotation`
  is not available if both are ANCF beams (`ANCF_CABLE`, `ANCF_3243`, or `ANCF_3333`).
- `NODESLOPE_FRAME` constrains only the direction of the first slope vector of a node of an ANCF beam (see above), without
  connecting the node to the body.

What `lock_rotation` constrains depends on the beam type, because their nodes have different coordinates:

| Beam type | Constrained with `lock_rotation` |
|-----------|----------------------------------|
| `EULER`, `TIMOSHENKO`, `IGA` | rotation of the node, and with it of the cross-section |
| `ANCF_3243`, `ANCF_3333` | directions of the two slope vectors in the cross-section |
| `ANCF_CABLE` | direction of the cable axis; the twist about this axis is not constrained |

Of the nodes of an `IGA` beam, connect only the first and the last one: the other nodes are control points of the spline.

A node reference (`node`, `node1`, `node2`) is an object with the following properties, both required:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `mesh` | Name of the FEA mesh, e.g. the name of a beam | string | -- | Yes | -- |
| `index` | 1-based index of the node within that mesh | integer | -- | Yes | -- |

#### FEA mesh visualization

The `visualization` object of an FEA mesh supports a `data` object for colormap-based rendering of a nodal or elemental
quantity, and a `glyphs` object for glyph rendering.

The `data` key, if present, specifies the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `type` | Quantity used for coloring | string | `NONE`, `SURFACE`,<br>`NODE_DISP_NORM`, `NODE_SPEED_NORM`,<br>`NODE_ACCEL_NORM`, `NODE_FIELD_VALUE`,<br>`ELEM_STRAIN_VONMISES`, `ELEM_STRESS_VONMISES`,<br>`ELEM_BEAM_MX`, `ELEM_BEAM_MY`,<br>`ELEM_BEAM_TX`, `ELEM_BEAM_TY`,<br>`ANCF_BEAM_AX`, `ANCF_BEAM_BD` | Yes | -- |
| `range` | Color data range [min, max] | array[2] | -- | No | [0, 1] |
| `colormap` | Colormap | string | `BLACK_BODY`,`BLUE`,`BROWN`,<br>`COPPER`,`FAST`,`INFERNO`,<br>`JET`,`KINDLMANN`,`PLASMA`,<br>`RED_BLUE` | No | `FAST` |
| `smooth_faces` | Whether to render with smooth (averaged) normals | boolean | -- | No | `true` |
| `wireframe` | Whether to render the mesh in wireframe mode | boolean | -- | No | `false` |

The `glyphs` key, if present, specifies the following properties:

| Property | Description | Type | Available Values | Required | Default | 
|----------|-------------|------|------------------|----------|---------|
| `type` | Glyph type | string | `NONE`, `NODE_DOT_POS`,<br>`NODE_CSYS`, `NODE_VECT_SPEED`,<br>`NODE_VECT_ACCEL`, `ELEM_TENS_STRAIN`,<br>`ELEM_TENS_STRESS`, `ELEM_VECT_DP` | Yes | -- |
| `size` | Glyph size | double | -- | No | 0.002 |
| `color` | Glyph color in RGB format [r, g, b] | array[3] | -- | No | [1, 1, 1] |

#### Example

Below is an example of a model with ANCF cable elements:

\include data/yaml/fea/model_cables.yaml

The next example is a model with all types of beams, clamped to the ground and connected to each other:

\include data/yaml/fea/model_beams.yaml

## YAML schema

The YAML MBS model specification file must follow the ``data/yaml/schema/mbs_model.schema.yaml`` provided in the Chrono data directory: 

\include data/yaml/schema/mbs_model.schema.yaml
