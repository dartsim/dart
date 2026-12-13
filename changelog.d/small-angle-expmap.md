Section: Math

  * Fix the loss of rotation accuracy for angles below 0.001 radians in
    `expMapRot`, including small steps of ball and free joints. The Jacobian
    and its time derivative now use matching small-angle series.
    [#3981](https://github.com/dartsim/dart/issues/3981),
    [#3982](https://github.com/dartsim/dart/pull/3982)
