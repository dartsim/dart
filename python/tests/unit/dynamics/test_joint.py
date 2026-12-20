import math

import dartpy as dart
import numpy as np
import pytest


def kinematics_tester(joint):
    num_tests = 2

    joint.setTransformFromChildBodyNode(dart.math.expMap(np.random.rand(6)))
    joint.setTransformFromParentBodyNode(dart.math.expMap(np.random.rand(6)))

    dof = joint.getNumDofs()

    q = np.zeros(dof)
    dq = np.zeros(dof)

    for _ in range(num_tests):
        q_delta = 1e-5

        for i in range(dof):
            q[i] = dart.math.Random.uniform(-math.pi, math.pi)
            dq[i] = dart.math.Random.uniform(-math.pi, math.pi)

        joint.setPositions(q)
        joint.setVelocities(dq)

        if dof == 0:
            return

        T = joint.getRelativeTransform()
        J = joint.getRelativeJacobian(q)
        dJ = joint.getRelativeJacobianTimeDeriv()

        # Verify transform
        assert dart.math.verifyTransform(T)

        # Test analytic Jacobian and numerical Jacobian
        numericJ = np.zeros((6, dof))
        for i in range(dof):
            q_a = q.copy()
            joint.setPositions(q_a)
            T_a = joint.getRelativeTransform()

            q_b = q.copy()
            q_b[i] += q_delta
            joint.setPositions(q_b)
            T_b = joint.getRelativeTransform()

            Tinv_a = T_a.inverse()

            dTdq = (T_b.matrix() - T_a.matrix()) / q_delta

            Ji_4x4matrix = np.matmul(Tinv_a.matrix(), dTdq)
            Ji = np.zeros(6)
            Ji[0] = Ji_4x4matrix[2, 1]
            Ji[1] = Ji_4x4matrix[0, 2]
            Ji[2] = Ji_4x4matrix[1, 0]
            Ji[3] = Ji_4x4matrix[0, 3]
            Ji[4] = Ji_4x4matrix[1, 3]
            Ji[5] = Ji_4x4matrix[2, 3]
            numericJ[:, i] = Ji

        assert np.allclose(J, numericJ, atol=1e-5)


def test_kinematics():
    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createWeldJointAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createRevoluteJointAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createPrismaticJointAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createScrewJointAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createUniversalJointAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createTranslationalJoint2DAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createEulerJointAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createTranslationalJointAndBodyNodePair()
    kinematics_tester(joint)

    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createPlanarJointAndBodyNodePair()
    kinematics_tester(joint)


def test_universal_joint_properties_axes():
    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createUniversalJointAndBodyNodePair()
    joint.setAxis1([0, 0, 1])
    joint.setAxis2([0, 1, 0])

    axes = joint.getUniversalJointProperties().mAxis
    assert isinstance(axes, list)
    assert len(axes) == 2
    assert np.allclose(axes[0], joint.getAxis1())
    assert np.allclose(axes[1], joint.getAxis2())


def test_access_to_parent_child_transforms():
    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createRevoluteJointAndBodyNodePair()

    parentToJointTf = dart.math.Isometry3.Identity()
    parentToJointTf.set_translation(np.random.rand(3, 1))
    childToJointTf = dart.math.Isometry3.Identity()
    childToJointTf.set_translation(np.random.rand(3, 1))

    joint.setTransformFromParentBodyNode(parentToJointTf)
    joint.setTransformFromChildBodyNode(childToJointTf)

    storedParentTf = joint.getTransformFromParentBodyNode()
    storedChildTf = joint.getTransformFromChildBodyNode()

    assert np.allclose(parentToJointTf.matrix(), storedParentTf.matrix())
    assert np.allclose(childToJointTf.matrix(), storedChildTf.matrix())


def test_BallJoint_positions_conversion():
    assert np.allclose(
        dart.dynamics.BallJoint.convertToPositions(np.eye(3)), np.zeros((1, 3))
    )
    assert np.allclose(
        dart.dynamics.BallJoint.convertToPositions(
            np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
        ),
        np.array([0, 0, -np.pi / 2]),
    )

    for i in range(30):
        ballJointPos = np.random.uniform(-np.pi / 2, np.pi / 2, 3)
        assert np.allclose(
            dart.dynamics.BallJoint.convertToRotation(
                dart.dynamics.BallJoint.convertToPositions(
                    dart.dynamics.BallJoint.convertToRotation(ballJointPos)
                )
            ),
            dart.dynamics.BallJoint.convertToRotation(ballJointPos),
        )


def test_armature():
    skel = dart.dynamics.Skeleton()
    joint, body = skel.createRevoluteJointAndBodyNodePair()
    body.setInertia(dart.dynamics.Inertia(1.0, [0, 0, 0], np.diag([0.1, 0.1, 0.1])))
    joint.setAxis([0, 0, 1])
    skel.setGravity([0, 0, 0])

    assert joint.getArmature(0) == 0.0
    joint.setArmature(0, 0.3)
    assert joint.getArmature(0) == pytest.approx(0.3)
    assert skel.getDof(0).getArmature() == pytest.approx(0.3)
    skel.getDof(0).setArmature(0.4)
    assert joint.getArmature(0) == pytest.approx(0.4)

    # The armature adds to the mass matrix and slows the acceleration down.
    assert skel.getMassMatrix()[0, 0] == pytest.approx(0.1 + 0.4)
    joint.setForce(0, 1.0)
    skel.computeForwardDynamics()
    assert joint.getAcceleration(0) == pytest.approx(1.0 / (0.1 + 0.4))


@pytest.mark.parametrize("index", [-1, 1])
def test_armature_invalid_index(index):
    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createRevoluteJointAndBodyNodePair()
    joint.setArmature(0, 0.3)
    with pytest.raises(IndexError):
        joint.getArmature(index)
    with pytest.raises(IndexError):
        joint.setArmature(index, 0.4)
    assert joint.getArmature(0) == pytest.approx(0.3)


@pytest.mark.parametrize("values", [np.array([]), np.array([0.1, 0.2])])
def test_armature_invalid_length(values):
    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createRevoluteJointAndBodyNodePair()
    joint.setArmature(0, 0.3)
    with pytest.raises(ValueError):
        joint.setArmatures(values)
    assert joint.getArmature(0) == pytest.approx(0.3)


@pytest.mark.parametrize("invalid", [-0.1, np.nan, np.inf])
def test_armature_invalid_value(invalid):
    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createBallJointAndBodyNodePair()
    values = np.array([0.1, 0.2, 0.3])
    joint.setArmatures(values)
    with pytest.raises(ValueError):
        joint.setArmature(0, invalid)
    with pytest.raises(ValueError):
        skel.getDof(1).setArmature(invalid)
    with pytest.raises(ValueError):
        joint.setArmatures(np.array([0.4, invalid, 0.5]))
    np.testing.assert_array_equal(joint.getArmatures(), values)
    properties = joint.getGenericJointProperties()
    with pytest.raises(ValueError):
        properties.mArmatures = np.array([0.4, invalid, 0.5])
    np.testing.assert_array_equal(properties.mArmatures, values)


def test_armature_vector():
    skel = dart.dynamics.Skeleton()
    joint, _ = skel.createBallJointAndBodyNodePair()
    values = np.array([0.1, 0.2, 0.3])
    joint.setArmatures(values)
    np.testing.assert_array_equal(joint.getArmatures(), values)
    joint.setArmature(1, 0.4)
    np.testing.assert_array_equal(joint.getArmatures(), [0.1, 0.4, 0.3])
    properties = joint.getGenericJointProperties()
    properties.mArmatures = values
    joint.setProperties(properties)
    np.testing.assert_array_equal(joint.getArmatures(), values)


if __name__ == "__main__":
    pytest.main()
