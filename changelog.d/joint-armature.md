Section: Dynamics

  * Model reflected motor inertia with joint armature in C++ and dartpy.
    Use `setArmature()` and `getArmature()` on `Joint` or `DegreeOfFreedom`,
    or `GenericJoint::setArmatures()` and `getArmatures()` for all axes.
    Initialize `mArmatures` in joint properties or pass the optional final
    argument to the C++ `GenericJointUniqueProperties` constructor.
    Armature contributes to dynamics, mass matrices and kinetic energy.
    It defaults to zero. Rebuild C++ clients because joint layouts changed.
    [#4011](https://github.com/dartsim/dart/pull/4011)
