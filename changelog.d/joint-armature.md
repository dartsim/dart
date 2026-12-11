Section: Dynamics

  * Added joint armature, an inertia added to a degree of freedom such as the
    reflected inertia of a geared motor's rotor: `Joint::setArmature()`,
    `Joint::getArmature()` and `DegreeOfFreedom::setArmature()`, also in
    dartpy. The armature is part of the forward and inverse dynamics, the mass
    matrix and the kinetic energy. It defaults to 0, which keeps the previous
    behavior.
    [#4011](https://github.com/dartsim/dart/pull/4011)
