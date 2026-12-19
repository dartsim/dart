Section: API

  * Add `MetaSkeleton::getPositions(Eigen::VectorXd&)` and matching overloads
    of `getCommands()`, `getVelocities()`, `getAccelerations()` and
    `getForces()`. Reuse a vector with `getNumDofs()` entries to read state
    each step without a heap allocation. The getters resize other vectors
    to fit.
    [#3995](https://github.com/dartsim/dart/pull/3995)
