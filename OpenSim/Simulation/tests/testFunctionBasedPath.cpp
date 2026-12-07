/* -------------------------------------------------------------------------- *
 *                    OpenSim:  testFunctionBasedPath.cpp                     *
 * -------------------------------------------------------------------------- *
 * The OpenSim API is a toolkit for musculoskeletal modeling and simulation.  *
 * See http://opensim.stanford.edu and the NOTICE file for more information.  *
 * OpenSim is developed at Stanford University and supported by the US        *
 * National Institutes of Health (U54 GM072970, R24 HD065690) and by DARPA    *
 * through the Warrior Web program.                                           *
 *                                                                            *
 * Copyright (c) 2005-2025 Stanford University and the Authors                *
 * Author(s): Nicholas Bianco                                                 *
 *                                                                            *
 * Licensed under the Apache License, Version 2.0 (the "License"); you may    *
 * not use this file except in compliance with the License. You may obtain a  *
 * copy of the License at http://www.apache.org/licenses/LICENSE-2.0.         *
 *                                                                            *
 * Unless required by applicable law or agreed to in writing, software        *
 * distributed under the License is distributed on an "AS IS" BASIS,          *
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
 * See the License for the specific language governing permissions and        *
 * limitations under the License.                                             *
 * -------------------------------------------------------------------------- */

#include <OpenSim/Simulation/Model/FunctionBasedPath.h>
#include <OpenSim/Common/CommonUtilities.h>
#include <OpenSim/Common/LinearFunction.h>
#include <OpenSim/Common/PolynomialFunction.h>
#include <OpenSim/Common/MultivariatePolynomialFunction.h>
#include <OpenSim/Actuators/ModelFactory.h>
#include <OpenSim/Simulation/Model/PathActuator.h>
#include <OpenSim/Simulation/Model/Scholz2015GeometryPath.h>
#include <OpenSim/Simulation/SimbodyEngine/EllipsoidJoint.h>
#include <OpenSim/Simulation/SimbodyEngine/CoordinateCouplerConstraint.h>

#include <catch2/catch_all.hpp>

#include <algorithm>

using namespace OpenSim;
using Catch::Matchers::WithinAbs;

TEST_CASE("testFunctionBasedPath") {
    
    const double q_x = 0.12;
    const double q_y = 0.34;
    const double qdot_x = 0.56;
    const double qdot_y = 0.78;
    const double tension = 0.91;
    
    SECTION("Sliding point mass, length function") {
        // 1-DOF polynomial path function.
        // length = q^3 + 2*q^2 + 3*q + 4
        PolynomialFunction poly(createVector({1.0, 2.0, 3.0, 4.0}));
        
        // Test values.
        // momentArm = -dl/dq = -3*q^2 - 4*q - 3
        // speed = -qdot * momentArm
        const double length = q_x*q_x*q_x + 2*q_x*q_x + 3*q_x + 4;
        const double momentArm = -3*q_x*q_x - 4*q_x - 3;
        const double speed = -qdot_x * momentArm;
        const double genForce = tension * momentArm;
        
        // Create a sliding mass model and add a PathActuator with a 1-DOF
        // FunctionBasedPath.
        Model model = ModelFactory::createSlidingPointMass();
        
        FunctionBasedPath fbPath;
        fbPath.setName("polynomial_path_1dof");
        fbPath.setLengthFunction(poly);
        fbPath.setCoordinatePaths({"/slider/position"});
        
        auto* actu = new PathActuator();
        actu->set_path(fbPath);
        actu->setName("actuator");
        actu->setOptimalForce(1);
        model.addComponent(actu);
        model.finalizeConnections();
        
        // Initialize the system and set the state and controls.
        SimTK::State state = model.initSystem();
        model.getCoordinateSet()[0].setValue(state, q_x);
        model.getCoordinateSet()[0].setSpeedValue(state, qdot_x);
        model.setControls(state, createVector({tension, 0.0, 0.0}));
        model.realizeAcceleration(state);
        
        // Run inverse dynamics to compute the generalized force applied by the
        // PathActuator.
        auto& matter = model.updMatterSubsystem();
        SimTK::Vector residuals(1, 0.0);
        matter.calcResidualForce(state, 
                createVector({0.0}), 
                SimTK::Vector_<SimTK::SpatialVec>(2, 
                    SimTK::SpatialVec(SimTK::Vec3(0), SimTK::Vec3(0))),
                state.getUDot(), 
                SimTK::Vector(0),
                residuals);
        
        // Check that the length, moment arms, speed, and generalized forces are
        // correct. Compare quantities that should have been calculated to 
        // machine tolerance given the problem size, which we'll characterize by 
        // the number of mobilities (based on Simbody's testing).
        const auto& path = actu->getPath();
        const double tol = 10 * state.getNU() * SimTK::Test::defTol<double>();
        CHECK_THAT(length, WithinAbs(path.getLength(state), tol));
        auto& coord = model.getCoordinateSet()[0];
        CHECK_THAT(momentArm, 
            WithinAbs(path.computeMomentArm(state, coord), tol));
        CHECK_THAT(speed, 
            WithinAbs(path.getLengtheningSpeed(state), tol));
        CHECK_THAT(genForce, WithinAbs(residuals[0], tol));
    }
    
    SECTION("Planar point mass, length function") {
        // 2-DOF polynomial path function.
        // length = 1 + 2*q_y + 3*q_y^2 + 4*q_x + 5*q_x*q_y + 6*q_x^2
        MultivariatePolynomialFunction poly(
                createVector({1.0, 2.0, 3.0, 4.0, 5.0, 6.0}), 2, 2);
        
        // Test values.
        // momentArm_x = -dl/dq_x = -4 - 5*q_y - 12*q_x
        // momentArm_y = -dl/dq_y = -2 - 5*q_x - 6*q_y
        // speed = -qdot_x * momentArm_x - qdot_y * momentArm_y
        const double length = 1.0 + 2.0 * q_y + 3.0 * q_y * q_y + 4.0 * q_x + 
                              5.0 * q_x * q_y + 6.0 * q_x * q_x;
        const double momentArm_x = -4.0 - 5.0 * q_y - 12.0 * q_x;
        const double momentArm_y = -2.0 - 5.0 * q_x - 6.0 * q_y;
        const double speed = -qdot_x * momentArm_x - qdot_y * momentArm_y;
        const double genForce_x = tension * momentArm_x;
        const double genForce_y = tension * momentArm_y;
        
        // Create a planar point mass model and add a PathActuator with a 2-DOF
        // FunctionBasedPath.
        Model model = ModelFactory::createPlanarPointMass();
        model.setGravity(SimTK::Vec3(0.0));
        
        FunctionBasedPath fbPath;
        fbPath.setName("polynomial_path_2dof");
        fbPath.setLengthFunction(poly);
        fbPath.setCoordinatePaths({"/jointset/tx/tx", "/jointset/ty/ty"});
        
        auto* actu = new PathActuator();
        actu->set_path(fbPath);
        actu->setName("actuator");
        actu->setOptimalForce(1);
        model.addComponent(actu);
        model.finalizeConnections();
        
        // Initialize the system and set the state and controls.
        SimTK::State state = model.initSystem();
        model.getCoordinateSet()[0].setValue(state, q_x);
        model.getCoordinateSet()[1].setValue(state, q_y);
        model.getCoordinateSet()[0].setSpeedValue(state, qdot_x);
        model.getCoordinateSet()[1].setSpeedValue(state, qdot_y);
        model.setControls(state, createVector({tension, 0.0, 0.0}));
        model.realizeAcceleration(state);
        
        // Run inverse dynamics to compute the generalized forces applied by the
        // PathActuator.
        auto& matter = model.updMatterSubsystem();
        SimTK::Vector residuals(2, 0.0);
        matter.calcResidualForce(state, 
                SimTK::Vector(2, 0.0), 
                SimTK::Vector_<SimTK::SpatialVec>(3, 
                    SimTK::SpatialVec(SimTK::Vec3(0), SimTK::Vec3(0))),
                state.getUDot(), 
                SimTK::Vector(0),
                residuals);
        
        // Check that the length, moment arms, speed, and generalized forces are
        // correct. Compare quantities that should have been calculated to 
        // machine tolerance given the problem size, which we'll characterize by 
        // the number of mobilities (based on Simbody's testing).
        const auto& path = actu->getPath();
        const double tol = 10 * state.getNU() * SimTK::Test::defTol<double>();
        CHECK_THAT(length, WithinAbs(path.getLength(state), tol));
        auto& tx = model.getCoordinateSet()[0];
        auto& ty = model.getCoordinateSet()[1];
        CHECK_THAT(momentArm_x, 
                WithinAbs(path.computeMomentArm(state, tx), tol));
        CHECK_THAT(momentArm_y, 
                WithinAbs(path.computeMomentArm(state, ty), tol));
        CHECK_THAT(speed, 
                WithinAbs(path.getLengtheningSpeed(state), tol));
        CHECK_THAT(genForce_x, WithinAbs(residuals[0], tol));
        CHECK_THAT(genForce_y, WithinAbs(residuals[1], tol));
    }
    
    SECTION("Planar point mass, all functions") {
        // 2-DOF polynomial path function.
        // length = 1 + 2*q_y + 3*q_y^2 + 4*q_x + 5*q_x*q_y + 6*q_x^2
        MultivariatePolynomialFunction lengthFunc(
                createVector({1.0, 2.0, 3.0, 4.0, 5.0, 6.0}), 2, 2);

        // Moment arm functions.
        // momentArm_x = -dl/dq_x = -4 - 5*q_y - 12*q_x
        // momentArm_y = -dl/dq_y = -2 - 6*q_y - 5*q_x
        MultivariatePolynomialFunction momentArmFunc_x(
                createVector({-4.0, -5.0, -12.0}), 2, 1);
        MultivariatePolynomialFunction momentArmFunc_y(
                createVector({-2.0, -6.0, -5.0}), 2, 1);

        // Speed function.
        // speed = -qdot_x * momentArm_x - qdot_y * momentArm_y
        //       = qdot_x * (4 + 5*q_y + 12*q_x) + qdot_y * (2 + 5*q_x + 6*q_y)
        //       = 4*qdot_x + 5*qdot_x*q_y + 12*qdot_x*q_x + 2*qdot_y +
        //         5*qdot_y*q_x + 6*qdot_y*q_y
        // 
        // See the documentation for MultivariatePolynomialFunction for an
        // explanation of the coefficients.
        SimTK::Vector speedCoeffs(15, 0.0);
        speedCoeffs[1] = 2.0;
        speedCoeffs[3] = 4.0;
        speedCoeffs[7] = 6.0;
        speedCoeffs[8] = 5.0;
        speedCoeffs[11] = 5.0;
        speedCoeffs[12] = 12.0;
        MultivariatePolynomialFunction speedFunc(speedCoeffs, 4, 2);

        // Test values.
        const double length = 1.0 + 2.0 * q_y + 3.0 * q_y * q_y + 4.0 * q_x + 
                              5.0 * q_x * q_y + 6.0 * q_x * q_x;
        const double momentArm_x = -4.0 - 5.0 * q_y - 12.0 * q_x;
        const double momentArm_y = -2.0 - 5.0 * q_x - 6.0 * q_y;
        const double speed = -qdot_x * momentArm_x - qdot_y * momentArm_y;
        const double genForce_x = tension * momentArm_x;
        const double genForce_y = tension * momentArm_y;

        // Create a planar point mass model and add a PathActuator with a 2-DOF
        // FunctionBasedPath.
        Model model = ModelFactory::createPlanarPointMass();
        model.setGravity(SimTK::Vec3(0.0));

        FunctionBasedPath fbPath;
        fbPath.setName("polynomial_path_2dof");
        fbPath.setLengthFunction(lengthFunc);
        fbPath.appendMomentArmFunction(momentArmFunc_x);
        fbPath.appendMomentArmFunction(momentArmFunc_y);
        fbPath.setLengtheningSpeedFunction(speedFunc);
        fbPath.setCoordinatePaths({"/jointset/tx/tx", "/jointset/ty/ty"});

        auto* actu = new PathActuator();
        actu->set_path(fbPath);
        actu->setName("actuator");
        actu->setOptimalForce(1);
        model.addComponent(actu);
        model.finalizeConnections();

        // Initialize the system and set the state and controls.
        SimTK::State state = model.initSystem();
        model.getCoordinateSet()[0].setValue(state, q_x);
        model.getCoordinateSet()[1].setValue(state, q_y);
        model.getCoordinateSet()[0].setSpeedValue(state, qdot_x);
        model.getCoordinateSet()[1].setSpeedValue(state, qdot_y);
        model.setControls(state, createVector({tension, 0.0, 0.0}));
        model.realizeAcceleration(state);

        // Run inverse dynamics to compute the generalized forces applied by the
        // PathActuator.
        auto& matter = model.updMatterSubsystem();
        SimTK::Vector residuals(2, 0.0);
        matter.calcResidualForce(state, 
                SimTK::Vector(2, 0.0), 
                SimTK::Vector_<SimTK::SpatialVec>(3, 
                    SimTK::SpatialVec(SimTK::Vec3(0), SimTK::Vec3(0))),
                state.getUDot(), 
                SimTK::Vector(0),
                residuals);

        // Check that the length, moment arms, speed, and generalized forces are
        // correct. Compare quantities that should have been calculated to 
        // machine tolerance given the problem size, which we'll characterize by 
        // the number of mobilities (based on Simbody's testing).
        const auto& path = actu->getPath();
        const double tol = 10 * state.getNU() * SimTK::Test::defTol<double>();
        CHECK_THAT(length, WithinAbs(path.getLength(state), tol));
        auto& tx = model.getCoordinateSet()[0];
        auto& ty = model.getCoordinateSet()[1];
        CHECK_THAT(momentArm_x,
                WithinAbs(path.computeMomentArm(state, tx), tol));
        CHECK_THAT(momentArm_y, 
                WithinAbs(path.computeMomentArm(state, ty), tol));
        CHECK_THAT(speed, 
                WithinAbs(path.getLengtheningSpeed(state), tol));
        CHECK_THAT(genForce_x, WithinAbs(residuals[0], tol));
        CHECK_THAT(genForce_y, WithinAbs(residuals[1], tol));
    }

    SECTION("Planar point mass, MultivariatePolynoimalFunction helpers") {
        // 2-DOF polynomial path function.
        // length = 1 + 2*q_y + 3*q_y^2 + 4*q_x + 5*q_x*q_y + 6*q_x^2
        MultivariatePolynomialFunction lengthFunc(
                createVector({1.0, 2.0, 3.0, 4.0, 5.0, 6.0}), 2, 2);

        // Moment arm functions.
        // These functions are the first derivative with respect to the
        // corresponding coordinate of the length function. The coefficients are
        // negated to match the convention in OpenSim.
        bool negateCoefficients = true;
        MultivariatePolynomialFunction momentArmFunc_x = 
            lengthFunc.generateDerivativeFunction(0, negateCoefficients);
        MultivariatePolynomialFunction momentArmFunc_y =
            lengthFunc.generateDerivativeFunction(1, negateCoefficients);

        // Speed function.
        // The lengthening speed function is the time derivative of the length
        // length function, which be computed by 
        MultivariatePolynomialFunction speedFunc = 
                lengthFunc.generatePartialVelocityFunction();

        // Test values.
        const double length = 1.0 + 2.0 * q_y + 3.0 * q_y * q_y + 4.0 * q_x + 
                              5.0 * q_x * q_y + 6.0 * q_x * q_x;
        const double momentArm_x = -4.0 - 5.0 * q_y - 12.0 * q_x;
        const double momentArm_y = -2.0 - 5.0 * q_x - 6.0 * q_y;
        const double speed = -qdot_x * momentArm_x - qdot_y * momentArm_y;
        const double genForce_x = tension * momentArm_x;
        const double genForce_y = tension * momentArm_y;

        // Create a planar point mass model and add a PathActuator with a 2-DOF
        // FunctionBasedPath.
        Model model = ModelFactory::createPlanarPointMass();
        model.setGravity(SimTK::Vec3(0.0));

        FunctionBasedPath fbPath;
        fbPath.setName("polynomial_path_2dof");
        fbPath.setLengthFunction(lengthFunc);
        fbPath.appendMomentArmFunction(momentArmFunc_x);
        fbPath.appendMomentArmFunction(momentArmFunc_y);
        fbPath.setLengtheningSpeedFunction(speedFunc);
        fbPath.setCoordinatePaths({"/jointset/tx/tx", "/jointset/ty/ty"});

        auto* actu = new PathActuator();
        actu->set_path(fbPath);
        actu->setName("actuator");
        actu->setOptimalForce(1);
        model.addComponent(actu);
        model.finalizeConnections();

        // Initialize the system and set the state and controls.
        SimTK::State state = model.initSystem();
        model.getCoordinateSet()[0].setValue(state, q_x);
        model.getCoordinateSet()[1].setValue(state, q_y);
        model.getCoordinateSet()[0].setSpeedValue(state, qdot_x);
        model.getCoordinateSet()[1].setSpeedValue(state, qdot_y);
        model.setControls(state, createVector({tension, 0.0, 0.0}));
        model.realizeAcceleration(state);

        // Run inverse dynamics to compute the generalized forces applied by the
        // PathActuator.
        auto& matter = model.updMatterSubsystem();
        SimTK::Vector residuals(2, 0.0);
        matter.calcResidualForce(state, 
                SimTK::Vector(2, 0.0), 
                SimTK::Vector_<SimTK::SpatialVec>(3, 
                    SimTK::SpatialVec(SimTK::Vec3(0), SimTK::Vec3(0))),
                state.getUDot(), 
                SimTK::Vector(0),
                residuals);

        // Check that the length, moment arms, speed, and generalized forces are
        // correct. Compare quantities that should have been calculated to 
        // machine tolerance given the problem size, which we'll characterize by 
        // the number of mobilities (based on Simbody's testing).
        const auto& path = actu->getPath();
        const double tol = 10 * state.getNU() * SimTK::Test::defTol<double>();
        CHECK_THAT(length, WithinAbs(path.getLength(state), tol));
        auto& tx = model.getCoordinateSet()[0];
        auto& ty = model.getCoordinateSet()[1];
        CHECK_THAT(momentArm_x,
                WithinAbs(path.computeMomentArm(state, tx), tol));
        CHECK_THAT(momentArm_y, 
                WithinAbs(path.computeMomentArm(state, ty), tol));
        CHECK_THAT(speed, 
                WithinAbs(path.getLengtheningSpeed(state), tol));
        CHECK_THAT(genForce_x, WithinAbs(residuals[0], tol));
        CHECK_THAT(genForce_y, WithinAbs(residuals[1], tol));
    }

    SECTION("findIndependentCoordinates") {
        // Create a planar point mass model and add a PathActuator with a 2-DOF
        // FunctionBasedPath.
        Model model = ModelFactory::createPlanarPointMass();

        FunctionBasedPath fbPath;
        fbPath.setName("polynomial_path_2dof");
        fbPath.setLengthFunction(MultivariatePolynomialFunction(
            createVector({1.0, 2.0, 3.0, 4.0, 5.0, 6.0}), 2, 2));
        fbPath.setCoordinatePaths({"/jointset/tx/tx", "/jointset/ty/ty"});
        auto* actu = new PathActuator();
        actu->set_path(fbPath);
        model.addComponent(actu);
        model.finalizeConnections();

        // findIndependentCoordinates() should return the coordinates we
        // prescribed in the FunctionBasedPath above.
        SimTK::State state = model.initSystem();
        auto coords = fbPath.findIndependentCoordinates(state);
        CHECK(coords.size() == 2);
        CHECK(coords[0].toString() == "/jointset/tx/tx");
        CHECK(coords[1].toString() == "/jointset/ty/ty");
    }
}

// The largest difference between the coordinate speed (u) and the time
// derivative of the coordinate value (qdot) over the coordinates of a joint
// (accounting for unused quaternion slots).
static double calcMaxSpeedDifference(const Joint& joint,
        const SimTK::State& state) {
    double maxDifference = 0;
    for (int i = 0; i < joint.numCoordinates(); ++i) {
        const Coordinate& coordinate = joint.get_coordinates(i);
        maxDifference = std::max(maxDifference, std::abs(
                coordinate.getQDotValue(state) -
                coordinate.getSpeedValue(state)));
    }
    return maxDifference;
}

TEST_CASE("FunctionBasedPath with u != qdot") {

    // A body connected to ground with an EllipsoidJoint, whose generalized
    // speeds are angular velocity components (u != qdot).
    Model model;
    model.setGravity(SimTK::Vec3(0));
    auto* body = new Body("body", 1.0, SimTK::Vec3(0),
            SimTK::Inertia::brick(SimTK::Vec3(0.05)));
    model.addBody(body);
    auto* joint = new EllipsoidJoint("ellipsoid", model.getGround(),
            SimTK::Vec3(0), SimTK::Vec3(0), *body, SimTK::Vec3(0),
            SimTK::Vec3(0), SimTK::Vec3(0.5, 0.5, 0.3));
    model.addJoint(joint);
    model.finalizeConnections();

    // A path whose length is a quadratic polynomial of the first and third
    // coordinates of the joint only.
    FunctionBasedPath fbPath;
    fbPath.setName("path");
    fbPath.setLengthFunction(MultivariatePolynomialFunction(
            createVector({1.0, -0.3, -0.2, 0.2, 0.05, 0.1}), 2, 2));
    fbPath.setCoordinatePaths({
            joint->get_coordinates(0).getAbsolutePathString(),
            joint->get_coordinates(2).getAbsolutePathString()});

    auto* actu = new PathActuator();
    actu->set_path(fbPath);
    actu->setName("actuator");
    actu->setOptimalForce(1);
    model.addComponent(actu);
    model.finalizeConnections();

    const double tension = 0.91;
    SimTK::State state = model.initSystem();
    const double values[] = {-0.5, 0.4, 0.6};
    const double speeds[] = {0.3, -0.7, 0.5};
    for (int i = 0; i < 3; ++i) {
        joint->get_coordinates(i).setValue(state, values[i], false);
        joint->get_coordinates(i).setSpeedValue(state, speeds[i]);
    }
    actu->overrideActuation(state, true);
    actu->setOverrideActuation(state, tension);
    model.realizeDynamics(state);
    REQUIRE(calcMaxSpeedDifference(*joint, state) > 1e-2);

    // The mobility forces produced by the path must do the same virtual work
    // as the tension, i.e., f_u . u = -tension * lengthening speed. This
    // includes the mobility force for the second coordinate, which the path
    // does not depend on, but which is coupled to the others via N.
    const auto& path = actu->getPath();
    const SimTK::Vector& mobilityForces =
            model.getMultibodySystem().getMobilityForces(state,
                    SimTK::Stage::Dynamics);
    CHECK(std::abs(mobilityForces[joint->get_coordinates(1).getUIndex(state)])
            > 1e-3);
    CHECK_THAT(~mobilityForces * state.getU(),
            WithinAbs(-tension * path.getLengtheningSpeed(state), 1e-10));
}

TEST_CASE("FunctionBasedPath with u != qdot and a dependent coordinate") {

    // A body connected to ground with an EllipsoidJoint (u != qdot), whose
    // third coordinate is coupled to its first coordinate. The function-based
    // path depends only on the independent coordinates, q0 and q1. Check that
    // FunctionBasedPath produces the same accelerations as
    // Scholz2015GeometryPath.
    const double tension = 0.91;
    const double q0Value = -0.5;
    const double q1Value = 0.4;
    const auto createModel = [&](bool useFunctionBasedPath,
            const SimTK::Vector& momentArms, double length) {
        auto model = std::make_unique<Model>();
        model->setGravity(SimTK::Vec3(0));
        auto* body = new Body("body", 1.0, SimTK::Vec3(0),
                SimTK::Inertia::brick(SimTK::Vec3(0.05)));
        model->addBody(body);
        auto* joint = new EllipsoidJoint("ellipsoid", model->getGround(),
                SimTK::Vec3(0), SimTK::Vec3(0), *body, SimTK::Vec3(0),
                SimTK::Vec3(0), SimTK::Vec3(0.5, 0.5, 0.3));
        model->addJoint(joint);

        auto* coupler = new CoordinateCouplerConstraint();
        coupler->setName("coupler");
        coupler->setIndependentCoordinateNames(
                Array<std::string>(joint->get_coordinates(0).getName(), 1));
        coupler->setDependentCoordinateName(
                joint->get_coordinates(2).getName());
        coupler->setFunction(LinearFunction(0.5, 0.1));
        model->addConstraint(coupler);

        auto* actu = new PathActuator();
        actu->setName("actuator");
        actu->setOptimalForce(1);
        if (useFunctionBasedPath) {
            FunctionBasedPath path;
            path.setCoordinatePaths({
                    joint->get_coordinates(0).getAbsolutePathString(),
                    joint->get_coordinates(1).getAbsolutePathString()});
            path.setLengthFunction(MultivariatePolynomialFunction(
                    createVector({length + momentArms[0] * q0Value +
                                          momentArms[1] * q1Value,
                            -momentArms[1], -momentArms[0]}), 2, 1));
            actu->set_path(path);
            model->addComponent(actu);
        } else {
            actu->set_path(Scholz2015GeometryPath());
            model->addComponent(actu);
            auto& path = actu->updPath<Scholz2015GeometryPath>();
            path.appendPathPoint(model->getGround(),
                    SimTK::Vec3(0.3, 0.4, 0.2));
            path.appendPathPoint(*body, SimTK::Vec3(-0.1, 0.2, 0.15));
        }
        model->finalizeConnections();
        return model;
    };

    // The reference model with the Scholz2015GeometryPath.
    auto refModelPtr = createModel(false, SimTK::Vector(2, 0.0), 0.0);
    Model& refModel = *refModelPtr;
    SimTK::State refState = refModel.initSystem();
    const auto& refJoint = refModel.getComponent<Joint>("/jointset/ellipsoid");
    const Coordinate& q0 = refJoint.get_coordinates(0);
    const Coordinate& q1 = refJoint.get_coordinates(1);
    const Coordinate& q2 = refJoint.get_coordinates(2);
    const auto& refActu = refModel.getComponent<PathActuator>("/actuator");
    const auto& refPath = refActu.getPath();
    q0.setValue(refState, q0Value, false);
    q1.setValue(refState, q1Value, false);
    q2.setValue(refState, 0.5 * q0Value + 0.1, false);
    q0.setSpeedValue(refState, 0.3);
    q1.setSpeedValue(refState, -0.7);
    refModel.realizeVelocity(refState);
    refModel.getMultibodySystem().projectU(refState, 1e-12);
    refModel.realizeVelocity(refState);
    REQUIRE(calcMaxSpeedDifference(refJoint, refState) > 1e-2);

    // Moment arms with respect to the independent coordinates, from central
    // finite differences of the path length, with q2 moving with q0 as
    // required by the coupler. This matches the generalized force method,
    // r_i = ~f * C_i / s, since C_i moves the coupled coordinates in the same
    // way.
    const auto calcLength = [&](double dq0, double dq1) {
        SimTK::State s = refState;
        q0.setValue(s, q0Value + dq0, false);
        q1.setValue(s, q1Value + dq1, false);
        q2.setValue(s, 0.5 * (q0Value + dq0) + 0.1, false);
        refModel.realizePosition(s);
        return refPath.getLength(s);
    };
    const double h = 1e-6;
    SimTK::Vector momentArms(2);
    momentArms[0] = -(calcLength(h, 0) - calcLength(-h, 0)) / (2 * h);
    momentArms[1] = -(calcLength(0, h) - calcLength(0, -h)) / (2 * h);
    REQUIRE(momentArms.normRMS() > 1e-2);

    // The model with the FunctionBasedPath, at the same state.
    auto fbModelPtr = createModel(true, momentArms, refPath.getLength(refState));
    Model& fbModel = *fbModelPtr;
    SimTK::State fbState = fbModel.initSystem();
    REQUIRE(fbState.getNQ() == refState.getNQ());
    REQUIRE(fbState.getNU() == refState.getNU());
    fbState.updQ() = refState.getQ();
    fbState.updU() = refState.getU();
    const auto& fbActu = fbModel.getComponent<PathActuator>("/actuator");

    // The FunctionBasedPath has the same length and moment arms at the state.
    fbModel.realizePosition(fbState);
    const auto& fbPath = fbActu.getPath();
    const auto& fbJoint = fbModel.getComponent<Joint>("/jointset/ellipsoid");
    CHECK_THAT(fbPath.getLength(fbState),
            WithinAbs(refPath.getLength(refState), 1e-10));
    for (int i = 0; i < 2; ++i) {
        CHECK_THAT(fbPath.computeMomentArm(fbState,
                           fbJoint.get_coordinates(i)),
                WithinAbs(momentArms[i], 1e-10));
    }

    for (auto [model, state, actu] : {
            std::make_tuple(&refModel, &refState, &refActu),
            std::make_tuple(&fbModel, &fbState, &fbActu)}) {
        actu->overrideActuation(*state, true);
        actu->setOverrideActuation(*state, tension);
        model->realizeAcceleration(*state);
    }

    // The generalized forces differ...
    const auto calcGeneralizedForces = [](const Model& model,
            const SimTK::State& state) {
        const auto& system = model.getMultibodySystem();
        SimTK::Vector forces;
        model.getMatterSubsystem().multiplyBySystemJacobianTranspose(state,
                system.getRigidBodyForces(state, SimTK::Stage::Dynamics),
                forces);
        return SimTK::Vector(forces +
                system.getMobilityForces(state, SimTK::Stage::Dynamics));
    };
    const SimTK::Vector fbForces = calcGeneralizedForces(fbModel, fbState);
    CHECK(std::abs(fbForces[q2.getUIndex(fbState)]) > 1e-3);
    CHECK((calcGeneralizedForces(refModel, refState) - fbForces).normRMS()
            > 1e-3);

    // ...but only by a constraint force, so the accelerations are the same.
    CHECK((refState.getUDot() - fbState.getUDot()).normRMS() < 1e-6);
}
