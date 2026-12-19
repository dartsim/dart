/*
 * Copyright (c) 2011, The DART development contributors
 * All rights reserved.
 *
 * The list of contributors can be found at:
 *   https://github.com/dartsim/dart/blob/main/LICENSE
 *
 * This file is provided under the following "BSD-style" License:
 *   Redistribution and use in source and binary forms, with or
 *   without modification, are permitted provided that the following
 *   conditions are met:
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 *   CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 *   INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *   MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *   DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 *   CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *   SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *   LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF
 *   USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 *   AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *   LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *   ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *   POSSIBILITY OF SUCH DAMAGE.
 */

// Tests for the joint armature (inertia added to a degree of freedom).

#include <dart/simulation/World.hpp>

#include <dart/dynamics/BallJoint.hpp>
#include <dart/dynamics/BodyNode.hpp>
#include <dart/dynamics/EulerJoint.hpp>
#include <dart/dynamics/FreeJoint.hpp>
#include <dart/dynamics/PlanarJoint.hpp>
#include <dart/dynamics/PrismaticJoint.hpp>
#include <dart/dynamics/RevoluteJoint.hpp>
#include <dart/dynamics/Skeleton.hpp>
#include <dart/dynamics/SoftBodyNode.hpp>
#include <dart/dynamics/TranslationalJoint.hpp>
#include <dart/dynamics/UniversalJoint.hpp>
#include <dart/dynamics/WeldJoint.hpp>

#include <dart/math/Random.hpp>

#include <gtest/gtest.h>

using namespace dart;
using namespace dart::dynamics;

namespace {

template <class JointT>
BodyNode* addBody(const SkeletonPtr& skel, BodyNode* parent, int i)
{
  typename JointT::Properties jointProps;
  jointProps.mName = "joint" + std::to_string(i);
  jointProps.mT_ParentBodyToJoint.translation() = Eigen::Vector3d(0, 0, -0.3);
  BodyNode::Properties bodyProps;
  bodyProps.mName = "body" + std::to_string(i);
  bodyProps.mInertia.setMass(0.2 + 0.1 * i);
  bodyProps.mInertia.setMoment(
      0.01 + 0.001 * i, 0.02, 0.015, 0.001, -0.002, 0.0005);
  bodyProps.mInertia.setLocalCOM(Eigen::Vector3d(0.05, -0.02, -0.1));
  return skel->createJointAndBodyNodePair<JointT>(parent, jointProps, bodyProps)
      .second;
}

SkeletonPtr createChain()
{
  auto skel = Skeleton::create("chain");
  BodyNode* bn = addBody<FreeJoint>(skel, nullptr, 0);
  bn = addBody<RevoluteJoint>(skel, bn, 1);
  bn = addBody<BallJoint>(skel, bn, 2);
  bn = addBody<UniversalJoint>(skel, bn, 3);
  bn = addBody<PrismaticJoint>(skel, bn, 4);
  bn = addBody<EulerJoint>(skel, bn, 5);
  bn = addBody<PlanarJoint>(skel, bn, 6);
  addBody<TranslationalJoint>(skel, bn, 7);
  return skel;
}

void randomize(const SkeletonPtr& skel)
{
  for (std::size_t i = 0; i < skel->getNumDofs(); ++i) {
    DegreeOfFreedom* dof = skel->getDof(i);
    dof->getJoint()->setArmature(
        dof->getIndexInJoint(), math::Random::uniform(0.0, 2.0));
    dof->setPosition(math::Random::uniform(-1.0, 1.0));
    dof->setVelocity(math::Random::uniform(-1.0, 1.0));
  }
}

} // namespace

//==============================================================================
TEST(JointArmature, DefaultsToZero)
{
  auto skel = createChain();
  for (std::size_t i = 0; i < skel->getNumJoints(); ++i) {
    Joint* joint = skel->getJoint(i);
    for (std::size_t j = 0; j < joint->getNumDofs(); ++j)
      EXPECT_EQ(joint->getArmature(j), 0.0);
  }
}

//==============================================================================
TEST(JointArmature, InvalidValuesAreClamped)
{
  auto skel = createChain();
  Joint* joint = skel->getJoint(1);
  joint->setArmature(0, -1.0);
  EXPECT_EQ(joint->getArmature(0), 0.0);
  joint->setArmature(0, std::nan(""));
  EXPECT_EQ(joint->getArmature(0), 0.0);
  joint->setArmature(0, 0.5);
  EXPECT_EQ(joint->getArmature(0), 0.5);
}

//==============================================================================
// The armature is part of the joint properties: it can be set when the joint
// is created, and it is kept when the skeleton is cloned.
TEST(JointArmature, Properties)
{
  auto skel = Skeleton::create("properties");
  RevoluteJoint::Properties jointProps;
  jointProps.mArmatures[0] = 0.25;
  auto pair = skel->createJointAndBodyNodePair<RevoluteJoint>(
      nullptr, jointProps, BodyNode::Properties());
  EXPECT_EQ(pair.first->getArmature(0), 0.25);
  EXPECT_EQ(pair.first->getRevoluteJointProperties().mArmatures[0], 0.25);

  auto clone = skel->cloneSkeleton();
  EXPECT_EQ(clone->getJoint(0)->getArmature(0), 0.25);
  clone->getJoint(0)->setArmature(0, 0.75);
  EXPECT_EQ(pair.first->getArmature(0), 0.25);
  EXPECT_EQ(clone->getDof(0)->getArmature(), 0.75);

  auto chain = createChain();
  randomize(chain);
  auto chainClone = chain->cloneSkeleton();
  for (std::size_t i = 0; i < chain->getNumDofs(); ++i) {
    EXPECT_EQ(
        chainClone->getDof(i)->getArmature(), chain->getDof(i)->getArmature());
  }
}

//==============================================================================
// A single horizontal hinge without gravity: ddq = tau / (I + armature).
TEST(JointArmature, SingleHinge)
{
  auto skel = Skeleton::create("hinge");
  RevoluteJoint::Properties jointProps;
  jointProps.mAxis = Eigen::Vector3d::UnitZ();
  BodyNode::Properties bodyProps;
  bodyProps.mInertia.setMass(1.0);
  bodyProps.mInertia.setMoment(0.1, 0.1, 0.0004, 0, 0, 0);
  auto pair = skel->createJointAndBodyNodePair<RevoluteJoint>(
      nullptr, jointProps, bodyProps);
  skel->setGravity(Eigen::Vector3d::Zero());
  Joint* joint = pair.first;

  joint->setForce(0, 0.01);
  skel->computeForwardDynamics();
  EXPECT_NEAR(joint->getAcceleration(0), 0.01 / 0.0004, 1e-9);

  joint->setArmature(0, 0.0072);
  skel->computeForwardDynamics();
  EXPECT_NEAR(joint->getAcceleration(0), 0.01 / 0.0076, 1e-9);
  EXPECT_NEAR(skel->getMassMatrix()(0, 0), 0.0076, 1e-12);
}

//==============================================================================
// Forward dynamics, inverse dynamics, the mass matrix, its inverse and the
// kinetic energy agree with each other: M(q) + diag(armature).
TEST(JointArmature, EquationsOfMotionAgree)
{
  for (int trial = 0; trial < 50; ++trial) {
    auto skel = createChain();
    randomize(skel);
    const std::size_t n = skel->getNumDofs();

    // Mass matrix is the one without armature plus the armature on the
    // diagonal.
    Eigen::VectorXd armature(n);
    for (std::size_t i = 0; i < n; ++i) {
      DegreeOfFreedom* dof = skel->getDof(i);
      armature[i] = dof->getJoint()->getArmature(dof->getIndexInJoint());
    }
    const Eigen::MatrixXd M = skel->getMassMatrix();
    auto noArmature = skel->cloneSkeleton();
    for (std::size_t i = 0; i < n; ++i) {
      DegreeOfFreedom* dof = noArmature->getDof(i);
      dof->getJoint()->setArmature(dof->getIndexInJoint(), 0.0);
    }
    noArmature->setPositions(skel->getPositions());
    noArmature->setVelocities(skel->getVelocities());
    const Eigen::MatrixXd M0 = noArmature->getMassMatrix();
    EXPECT_TRUE(M.isApprox(M0 + Eigen::MatrixXd(armature.asDiagonal()), 1e-10));

    // The inverse mass matrix (articulated body algorithm) is its inverse.
    EXPECT_TRUE((skel->getInvMassMatrix() * M)
                    .isApprox(Eigen::MatrixXd::Identity(n, n), 1e-8));

    // Forward dynamics: M ddq + Cg = tau
    Eigen::VectorXd tau(n);
    for (std::size_t i = 0; i < n; ++i)
      tau[i] = math::Random::uniform(-5.0, 5.0);
    skel->setForces(tau);
    skel->computeForwardDynamics();
    const Eigen::VectorXd ddq = skel->getAccelerations();
    EXPECT_TRUE(
        (M * ddq + skel->getCoriolisAndGravityForces()).isApprox(tau, 1e-8));

    // Inverse dynamics gives the forces back.
    skel->setForces(Eigen::VectorXd::Zero(n));
    skel->setAccelerations(ddq);
    skel->computeInverseDynamics();
    EXPECT_TRUE(skel->getForces().isApprox(tau, 1e-8));

    // Kinetic energy: 0.5 dq^T M dq
    const Eigen::VectorXd dq = skel->getVelocities();
    EXPECT_NEAR(skel->computeKineticEnergy(), 0.5 * dq.dot(M * dq), 1e-9);
  }
}

//==============================================================================
TEST(JointArmature, SoftBodyMassIncludesParentArmature)
{
  auto skeleton = Skeleton::create();
  SoftBodyNode::Properties body;
  // A point at the pivot contributes no inertia about the hinge.
  PointMass::Properties point;
  point.mX0.setZero();
  point.mMass = 1.0;
  body.addPointMass(point);
  const auto pair
      = skeleton->createJointAndBodyNodePair<RevoluteJoint, SoftBodyNode>(
          nullptr, RevoluteJoint::Properties(), body);
  skeleton->setGravity(Eigen::Vector3d::Zero());
  const double bare = skeleton->getMassMatrix()(0, 0);
  ASSERT_GT(bare, 0.0);
  pair.first->setArmature(0, 0.5);
  pair.first->setForce(0, 1.0);
  skeleton->computeForwardDynamics();
  const double expected = bare + 0.5;
  EXPECT_NEAR(pair.first->getAcceleration(0), 1.0 / expected, 1e-12);
  EXPECT_NEAR(skeleton->getMassMatrix()(0, 0), expected, 1e-12);
  EXPECT_NEAR(skeleton->getAugMassMatrix()(0, 0), expected, 1e-12);
  EXPECT_NEAR(skeleton->getInvMassMatrix()(0, 0), 1.0 / expected, 1e-12);
  EXPECT_NEAR(skeleton->getInvAugMassMatrix()(0, 0), 1.0 / expected, 1e-12);
}

//==============================================================================
TEST(JointArmature, ChangingArmatureAdvancesCompiledWorldParameterRevision)
{
  auto world = dart::simulation::World::create();
  auto skeleton = Skeleton::create();
  auto* joint = skeleton->createJointAndBodyNodePair<RevoluteJoint>().first;
  world->addSkeleton(skeleton);
  world->compile();
  const auto topology = world->getTopologyRevision();
  const auto before = world->getParameterRevision();
  joint->setArmature(0, 0.5);
  const auto after = world->getParameterRevision();
  EXPECT_GT(after, before);
  joint->setArmature(0, 0.5);
  EXPECT_EQ(world->getParameterRevision(), after);
  EXPECT_EQ(world->getTopologyRevision(), topology);
}

//==============================================================================
TEST(JointArmature, PrescribedAccelerationIncludesRotorTorque)
{
  auto skeleton = Skeleton::create();
  auto* joint = skeleton->createJointAndBodyNodePair<RevoluteJoint>().first;
  skeleton->setGravity(Eigen::Vector3d::Zero());
  joint->setActuatorType(Joint::ACCELERATION);
  joint->setCommand(0, 2.0);
  skeleton->computeForwardDynamics();
  const double bare = joint->getForce(0);
  joint->setArmature(0, 0.5);
  skeleton->computeForwardDynamics();
  EXPECT_NEAR(joint->getAcceleration(0), 2.0, 1e-12);
  EXPECT_NEAR(joint->getForce(0), bare + 1.0, 1e-12);
}

//==============================================================================
TEST(JointArmature, JointWithoutStorageIgnoresArmature)
{
  auto skeleton = Skeleton::create();
  Joint* joint = skeleton->createJointAndBodyNodePair<WeldJoint>().first;
  const auto version = joint->getVersion();
  joint->setArmature(0, 0.0);
  joint->setArmature(0, 1.0);
  EXPECT_EQ(joint->getArmature(0), 0.0);
  EXPECT_EQ(joint->getVersion(), version);
}

//==============================================================================
TEST(JointArmature, FreeBodyTransmitsImpulseToArmature)
{
  auto skeleton = Skeleton::create();
  auto [joint, body] = skeleton->createJointAndBodyNodePair<FreeJoint>();
  skeleton->setTimeStep(0.001);
  skeleton->setGravity(Eigen::Vector3d::Zero());
  skeleton->computeForwardDynamics();
  joint->setArmature(5, 1.0);
  Eigen::Vector6d impulse = Eigen::Vector6d::Zero();
  impulse[5] = 1.0;
  body->setConstraintImpulse(impulse);
  skeleton->computeImpulseForwardDynamics();

  // The unit-mass body and unit armature each take half the impulse.
  EXPECT_NEAR(joint->getVelocity(5), 0.5, 1e-12);
  EXPECT_NEAR(body->getBodyForce()[5] * skeleton->getTimeStep(), -0.5, 1e-12);
}
