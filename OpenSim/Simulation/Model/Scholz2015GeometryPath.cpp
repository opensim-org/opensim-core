/* -------------------------------------------------------------------------- *
 *                   OpenSim:  Scholz2015GeometryPath.cpp                     *
 * -------------------------------------------------------------------------- *
 * The OpenSim API is a toolkit for musculoskeletal modeling and simulation.  *
 * See http://opensim.stanford.edu and the NOTICE file for more information.  *
 * OpenSim is developed at Stanford University and supported by the US        *
 * National Institutes of Health (U54 GM072970, R24 HD065690) and by DARPA    *
 * through the Warrior Web program.                                           *
 *                                                                            *
 * Copyright (c) 2005-2026 Stanford University and the Authors                *
 * Author(s): Nicholas Bianco                                                 *
 * Contributor(s): Pepijn van den Bos, Andreas Scholz                         *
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

#include "Scholz2015GeometryPath.h"

#include <OpenSim/Common/Constant.h>
#include <OpenSim/Common/ScaleSet.h>
#include <OpenSim/Simulation/Model/ForceConsumer.h>
#include <OpenSim/Simulation/SimbodyEngine/Coordinate.h>
#include <OpenSim/Simulation/Model/Model.h>
#include <OpenSim/Simulation/SimulationUtilities.h>

using namespace OpenSim;

namespace {

// The location of a moving path point in the base frame B of its parent frame
// F, X_BF * (x(q), y(q), z(q)), from the point's scalar location functions.
class MovingPointFunction : public SimTK::Function_<SimTK::Vec3> {
public:
    MovingPointFunction(const SimTK::Transform& X_BF,
            const Function& x, const Function& y, const Function& z) :
            m_X_BF(X_BF),
            m_x(x.createSimTKFunction()),
            m_y(y.createSimTKFunction()),
            m_z(z.createSimTKFunction()) {}

    SimTK::Vec3 calcValue(const SimTK::Vector& q) const override {
        return m_X_BF * SimTK::Vec3(m_x->calcValue(q), m_y->calcValue(q),
                m_z->calcValue(q));
    }

    SimTK::Vec3 calcDerivative(const SimTK::Array_<int>& derivComponents,
            const SimTK::Vector& q) const override {
        return m_X_BF.R() * SimTK::Vec3(
                m_x->calcDerivative(derivComponents, q),
                m_y->calcDerivative(derivComponents, q),
                m_z->calcDerivative(derivComponents, q));
    }

    int getArgumentSize() const override { return m_x->getArgumentSize(); }

    int getMaxDerivativeOrder() const override {
        return std::min({m_x->getMaxDerivativeOrder(),
                m_y->getMaxDerivativeOrder(), m_z->getMaxDerivativeOrder()});
    }

private:
    SimTK::Transform m_X_BF;
    std::unique_ptr<SimTK::Function> m_x;
    std::unique_ptr<SimTK::Function> m_y;
    std::unique_ptr<SimTK::Function> m_z;
};

} // namespace

//=============================================================================
// SCHOLZ 2015 GEOMETRY PATH ABSTRACT POINT
//=============================================================================
const PhysicalFrame&
Scholz2015GeometryPathAbstractPoint::getParentFrame() const {
    return getConnectee<PhysicalFrame>("parent_frame");
}

const PhysicalFrame&
Scholz2015GeometryPathAbstractPoint::findBaseFrame() const {
    return static_cast<const PhysicalFrame&>(getParentFrame().findBaseFrame());
}

//=============================================================================
// SCHOLZ 2015 GEOMETRY PATH POINT
//=============================================================================
Scholz2015GeometryPathPoint::Scholz2015GeometryPathPoint() {
    constructProperty_location(SimTK::Vec3(0.));
}

SimTK::CableSpanStation
Scholz2015GeometryPathPoint::createCableSpanStation() const {
    return getParentFrame().findTransformInBaseFrame() * get_location();
}

void Scholz2015GeometryPathPoint::updateFromXMLNode(SimTK::Xml::Element& node,
        int versionNumber) {
    auto pathPoint = node.element_begin("PathPoint");
    if (pathPoint != node.element_end()) {
        for (const std::string tag : {"socket_parent_frame", "location"}) {
            auto child = pathPoint->element_begin(tag);
            if (child == pathPoint->element_end()) {
                continue;
            }
            std::string value = child->getValue();
            if (tag == "socket_parent_frame" && value.rfind("../", 0) == 0) {
                value = value.substr(3);
            }
            node.appendNode(SimTK::Xml::Element(tag, value));
        }
        node.eraseNode(pathPoint);
    }
    Super::updateFromXMLNode(node, versionNumber);
}

void Scholz2015GeometryPathPoint::extendScale(const SimTK::State& s,
        const ScaleSet& scaleSet) {
    Super::extendScale(s, scaleSet);
    const SimTK::Vec3& scaleFactors =
            getScaleFactors(scaleSet, getParentFrame());
    if (scaleFactors == ModelComponent::InvalidScaleFactors) {
        return;
    }
    upd_location() = get_location().elementwiseMultiply(scaleFactors);
}

//=============================================================================
// SCHOLZ 2015 GEOMETRY PATH MOVING POINT
//=============================================================================
Scholz2015GeometryPathMovingPoint::Scholz2015GeometryPathMovingPoint() {
    constructProperty_x_location(Constant(0.));
    constructProperty_y_location(Constant(0.));
    constructProperty_z_location(Constant(0.));
}

std::vector<const Coordinate*>
Scholz2015GeometryPathMovingPoint::getCoordinates() const {
    std::vector<const Coordinate*> coordinates;
    const auto& socket = getSocket<Coordinate>("coordinates");
    for (unsigned i = 0; i < socket.getNumConnectees(); ++i) {
        coordinates.push_back(&socket.getConnectee(i));
    }
    return coordinates;
}

SimTK::CableSpanStation
Scholz2015GeometryPathMovingPoint::createCableSpanStation() const {
    SimTK::Array_<SimTK::MobilizedBodyIndex> coordBodies;
    SimTK::Array_<SimTK::MobilizerQIndex> coordIndices;
    for (const Coordinate* coord : getCoordinates()) {
        coordBodies.push_back(coord->getBodyIndex());
        coordIndices.push_back(coord->getMobilizerQIndex());
    }
    return SimTK::CableSpanStation(
            std::make_shared<MovingPointFunction>(
                    getParentFrame().findTransformInBaseFrame(),
                    get_x_location(), get_y_location(), get_z_location()),
            coordBodies, coordIndices);
}

void Scholz2015GeometryPathMovingPoint::extendFinalizeFromProperties() {
    Super::extendFinalizeFromProperties();
    const int numCoordinates = (int)getSocket("coordinates").getNumConnectees();
    for (const Function* function : {&get_x_location(), &get_y_location(),
                 &get_z_location()}) {
        OPENSIM_THROW_IF_FRMOBJ(
                function->getArgumentSize() != numCoordinates, Exception,
                "Expected the location functions to take one argument per "
                "coordinate ({}), but function '{}' takes {}.",
                numCoordinates, function->getName(),
                function->getArgumentSize());
    }
}

//=============================================================================
// SCHOLZ 2015 GEOMETRY PATH OBSTACLE
//=============================================================================
Scholz2015GeometryPathObstacle::Scholz2015GeometryPathObstacle() {
    constructProperty_contact_hint(SimTK::Vec3(SimTK::NaN));
}

const ContactGeometry&
Scholz2015GeometryPathObstacle::getContactGeometry() const {
    return getSocket<ContactGeometry>("contact_geometry").getConnectee();
}

const SimTK::Vec3& Scholz2015GeometryPathObstacle::getContactHint() const {
    return get_contact_hint();
}

//=============================================================================
// CONSTRUCTION
//=============================================================================
Scholz2015GeometryPath::Scholz2015GeometryPath() : AbstractGeometryPath() {
    constructProperties();
}

//=============================================================================
// PATH CONFIGURATION
//=============================================================================
void Scholz2015GeometryPath::appendPathPoint(const PhysicalFrame& frame,
        const SimTK::Vec3& location) {

    // Construct a new path point.
    append_path_elements(Scholz2015GeometryPathPoint());
    auto& point = updElement<Scholz2015GeometryPathPoint>(
            getProperty_path_elements().size() - 1);
    point.setName("path_point_" + std::to_string(getNumPathPoints() - 1));

    // Set the path point's frame and location.
    point.connectSocket_parent_frame(frame);
    point.set_location(location);

    // Call finalizeFromProperties() to ensure that the path point is recognized
    // as a subcomponent.
    finalizeFromProperties();
}

void Scholz2015GeometryPath::appendPathPoint(const PhysicalFrame& frame,
        const Function& xLocation, const Function& yLocation,
        const Function& zLocation,
        const std::vector<std::string>& coordinatePaths) {

    // Construct the moving path point and validate its location functions
    // before appending it, so that the path is left unchanged if they are
    // invalid.
    Scholz2015GeometryPathMovingPoint newPoint;
    newPoint.set_x_location(xLocation);
    newPoint.set_y_location(yLocation);
    newPoint.set_z_location(zLocation);
    for (const auto& path : coordinatePaths) {
        newPoint.updSocket("coordinates").appendConnecteePath(path);
    }
    newPoint.finalizeFromProperties();

    // Append the path point, then set its name and frame.
    append_path_elements(newPoint);
    auto& point = updElement<Scholz2015GeometryPathMovingPoint>(
            getProperty_path_elements().size() - 1);
    point.setName("path_point_" + std::to_string(getNumPathPoints() - 1));
    point.connectSocket_parent_frame(frame);

    // Call finalizeFromProperties() to ensure that the path point is recognized
    // as a subcomponent.
    finalizeFromProperties();
}

const Scholz2015GeometryPathAbstractPoint&
Scholz2015GeometryPath::getOrigin() const {
    OPENSIM_THROW_IF_FRMOBJ(getNumPathPoints() == 0, Exception,
            "Tried retrieving the origin point, but the path contains no path "
            "points.");

    const auto* point = tryGetElement<Scholz2015GeometryPathAbstractPoint>(0);
    OPENSIM_THROW_IF_FRMOBJ(point == nullptr, Exception,
            "Tried retrieving the origin point, but the first element in the "
            "path is not a path point.");

    return *point;
}

const Scholz2015GeometryPathAbstractPoint&
Scholz2015GeometryPath::getInsertion() const {
    OPENSIM_THROW_IF_FRMOBJ(getNumPathPoints() < 2, Exception,
            "Tried retrieving the insertion point, but the path contains less "
            "than two path points.");

    const auto* point = tryGetElement<Scholz2015GeometryPathAbstractPoint>(
            getProperty_path_elements().size() - 1);
    OPENSIM_THROW_IF_FRMOBJ(point == nullptr, Exception,
            "Tried retrieving the insertion point, but the last element in the "
            "path is not a path point.");

    return *point;
}

const Scholz2015GeometryPathAbstractPoint&
Scholz2015GeometryPath::getPathPoint(int pathPointIndex) const {
    OPENSIM_THROW_IF_FRMOBJ(
            pathPointIndex < 0 || pathPointIndex >= getNumPathPoints(),
            Exception,
            "Index {} is out of range. There are {} path points in the path.",
            pathPointIndex, getNumPathPoints());

    int count = 0;
    for (int i = 0; i < getNumPathElements(); ++i) {
        if (const auto* point =
                    tryGetElement<Scholz2015GeometryPathAbstractPoint>(i)) {
            if (count == pathPointIndex) {
                return *point;
            }
            ++count;
        }
    }

    // We should never reach this point.
    OPENSIM_THROW_FRMOBJ(Exception,
            "Path point index {} could not be found.", pathPointIndex);
}

SimTK::Vec3 Scholz2015GeometryPath::calcOriginLocationInGround(
        const SimTK::State& s) const {
    return getOrigin().getParentFrame().getMobilizedBody()
            .findStationLocationInGround(s,
                    getCableSpan().calcOriginStation(s));
}

SimTK::Vec3 Scholz2015GeometryPath::calcInsertionLocationInGround(
        const SimTK::State& s) const {
    return getInsertion().getParentFrame().getMobilizedBody()
            .findStationLocationInGround(s,
                    getCableSpan().calcTerminationStation(s));
}

SimTK::Vec3 Scholz2015GeometryPath::calcViaPointLocationInGround(
        const SimTK::State& s, int viaPointIndex) const {
    OPENSIM_THROW_IF_FRMOBJ(
            viaPointIndex < 0 || viaPointIndex >= getNumViaPoints(),
            Exception,
            "Index {} is out of range. There are {} via points in the path.",
            viaPointIndex, getNumViaPoints());

    const auto& [ix, eltIx] = _viaPointIndexes.at(viaPointIndex);
    const auto& point = getElement<Scholz2015GeometryPathAbstractPoint>(eltIx);
    return point.getParentFrame().getMobilizedBody()
            .findStationLocationInGround(s,
                    getCableSpan().calcViaPointStation(s, ix));
}

void Scholz2015GeometryPath::appendObstacle(
        const ContactGeometry& contactGeometry,
        const SimTK::Vec3& contactHint) {

    // Construct a new obstacle.
    append_path_elements(Scholz2015GeometryPathObstacle());
    auto& obstacle = updElement<Scholz2015GeometryPathObstacle>(
            getProperty_path_elements().size() - 1);
    obstacle.setName("obstacle_" + std::to_string(getNumObstacles() - 1));

    // Set the obstacle's ContactGeometry and contact hint.
    obstacle.connectSocket_contact_geometry(contactGeometry);
    obstacle.set_contact_hint(contactHint);
}

const ContactGeometry& Scholz2015GeometryPath::getContactGeometry(
        int obstacleIndex) const {
    const Scholz2015GeometryPathObstacle* obstacle = getObstacle(obstacleIndex);
    return obstacle->getContactGeometry();
}

const SimTK::Vec3& Scholz2015GeometryPath::getContactHint(
        int obstacleIndex) const {
    const Scholz2015GeometryPathObstacle* obstacle = getObstacle(obstacleIndex);
    return obstacle->getContactHint();
}

int Scholz2015GeometryPath::getNumPathPoints() const {
    int count = 0;
    for (int i = 0; i < getNumPathElements(); ++i) {
        if (tryGetElement<Scholz2015GeometryPathAbstractPoint>(i) != nullptr) {
            ++count;
        }
    }
    return count;
}

int Scholz2015GeometryPath::getNumViaPoints() const {
    return std::max(0, getNumPathPoints() - 2);
}

int Scholz2015GeometryPath::getNumObstacles() const {
    int count = 0;
    for (int i = 0; i < getNumPathElements(); ++i) {
        if (tryGetElement<Scholz2015GeometryPathObstacle>(i) != nullptr) {
            ++count;
        }
    }
    return count;
}

int Scholz2015GeometryPath::getNumPathElements() const {
    return getProperty_path_elements().size();
}

void Scholz2015GeometryPath::setUseWarmStart(bool useWarmStart) {
    if (_index.isValid()) {
        updCableSpan().setUseWarmStart(useWarmStart);
    }
    set_use_warm_start(useWarmStart);
}

bool Scholz2015GeometryPath::getUseWarmStart() const {
    return get_use_warm_start();
}

//=============================================================================
// ABSTRACT PATH INTERFACE
//=============================================================================
double Scholz2015GeometryPath::getLength(const SimTK::State& s) const {
    return getCableSpan().calcLength(s);
}

double Scholz2015GeometryPath::getLengtheningSpeed(
        const SimTK::State& s) const {
    return getCableSpan().calcLengthDot(s);
}

double Scholz2015GeometryPath::computeMomentArm(const SimTK::State& s,
        const Coordinate& coord) const {

    // The coordinate may also be prescribed by a SimTK::Motion on its
    // mobilizer (e.g., from a PositionMotion), which Coordinate::isPrescribed()
    // does not detect.
    const SimTK::MobilizedBody& mobod =
            getModel().getMatterSubsystem().getMobilizedBody(
                    coord.getBodyIndex());
    const bool hasEnabledMotion =
            mobod.hasMotion() && !mobod.getMotion().isDisabled(s);

    // If the coordinate is not locked or prescribed and the state is already
    // realized to SimTK::Stage::Velocity, then we can compute the moment arm
    // directly from the passed state.
    if (!coord.getLocked(s) && !coord.isPrescribed(s) && !hasEnabledMotion &&
            s.getSystemStage() >= SimTK::Stage::Velocity) {
        return getCableSpan().calcMomentArm(s, coord.getQIndex(s));
    }

    // Otherwise, we need to make a copy of the state to unlock the coordinate
    // or disable prescribed motion. We also ensure that the auto-update
    // discrete variables contain the previous path solution (e.g., from a
    // warm start) so that the path solution is the same as the original state.
    SimTK::State state = s;
    state.autoUpdateDiscreteVariables();
    coord.setLocked(state, false);
    coord.setIsPrescribed(state, false);
    if (hasEnabledMotion) {
        mobod.getMotion().disable(state);
    }
    getModel().getMultibodySystem().realize(state, SimTK::Stage::Velocity);
    return getCableSpan().calcMomentArm(state, coord.getQIndex(state));
}

bool Scholz2015GeometryPath::isVisualPath() const {
    return true;
}

std::vector<ComponentPath>
Scholz2015GeometryPath::
findIndependentCoordinates(const SimTK::State& s) const {
    const PhysicalFrame& originFrame = getOrigin().getParentFrame();
    const PhysicalFrame& insertionFrame = getInsertion().getParentFrame();

    std::vector<SimTK::ReferencePtr<const Joint>>
    jointsBetweenFrames = findJointsBetweenPhysicalFrames(
            getModel(),
            originFrame.getAbsolutePathString(),
            insertionFrame.getAbsolutePathString());

    std::vector<ComponentPath> coordinates;
    for (const auto& joint : jointsBetweenFrames) {
        for (int i = 0; i < joint->numCoordinates(); ++i) {
            const Coordinate& coord = joint->get_coordinates(i);
            if (!coord.isConstrained(s)) {
                coordinates.push_back(
                    ComponentPath(coord.getAbsolutePathString()));
            }
        }
    }

    // Moving path points also depend on the coordinates of their location
    // functions.
    for (int ielt = 0; ielt < getNumPathElements(); ++ielt) {
        const auto* point =
                tryGetElement<Scholz2015GeometryPathMovingPoint>(ielt);
        if (!point) { continue; }
        for (const Coordinate* coord : point->getCoordinates()) {
            ComponentPath path(coord->getAbsolutePathString());
            if (!coord->isConstrained(s) &&
                    std::find(coordinates.begin(), coordinates.end(), path) ==
                            coordinates.end()) {
                coordinates.push_back(path);
            }
        }
    }
    return coordinates;
}

//=============================================================================
// FORCE PRODUCER INTERFACE
//=============================================================================
void Scholz2015GeometryPath::implForEachDecorativePathPoint(
    const SimTK::State& state,
    const ModelDisplayHints& hints,
    const std::function<void(const DecorativePathPoint&)>& callback) const
{
    const auto sink = [&callback](SimTK::Vec3 p) {
        callback(DecorativePathPoint{p});
    };

    if (hints.get_discretize_path()) {
        getCableSpan().calcResampledDecorativePathPoints(
            state,
            hints.get_num_samples_per_wrap_segment(),
            sink
        );
    } else {
        getCableSpan().calcDecorativePathPoints(state, sink);
    }
}

void Scholz2015GeometryPath::produceForces(const SimTK::State& state,
        double tension, ForceConsumer& forceConsumer) const {

    if (tension < 0.) {
        return;
    }

    const SimTK::CableSpan& cable = getCableSpan();
    const auto& origin = getOrigin();
    const auto& insertion = getInsertion();

    // Force applied at path origin point.
    // CableSpan::calcOriginTangentDirection() returns the tangent direction of
    // the cable at origin point, pointing away from the origin in the direction
    // of the tension force.
    forceConsumer.consumePointForce(state,
            origin.findBaseFrame(),
            cable.calcOriginStation(state),
            tension * cable.calcOriginTangentDirection(state));


    // Forces applied to each obstacle body.
    for (const auto& [ix, eltIx] : _obstacleIndexes) {
        if (!cable.isInContactWithObstacle(state, ix)) {
            continue;
        }

        // Compute the initial and final Frenet frame for the curve segment.
        const SimTK::Transform X_GP =
                cable.calcCurveSegmentInitialFrenetFrame(state, ix);
        const SimTK::Transform X_GQ =
                cable.calcCurveSegmentFinalFrenetFrame(state, ix);

        // The tangent direction of the curve segment at the obstacle contact
        // point is the x-axis of the Frenet frame. The force applied to the
        // obstacle at the initial contact point is in the negative direction
        // of the tangent.
        const SimTK::UnitVec3& t_P = -X_GP.R().getAxisUnitVec(SimTK::XAxis);
        const SimTK::UnitVec3& t_Q = X_GQ.R().getAxisUnitVec(SimTK::XAxis);

        // Transform the Frenet frame positions from the ground frame G to the
        // obstacle frame O, to conform with the ForceConsumer interface.
        const Ground& ground = getModel().getGround();
        const auto& obstacle = getElement<Scholz2015GeometryPathObstacle>(eltIx);
        const auto& frame = obstacle.getContactGeometry().getFrame();
        const SimTK::Vec3& p_GP = X_GP.p();
        const SimTK::Vec3& p_GQ = X_GQ.p();
        const SimTK::Vec3 p_OP = ground.findStationLocationInAnotherFrame(
                state, p_GP, frame);
        const SimTK::Vec3 p_OQ = ground.findStationLocationInAnotherFrame(
                state, p_GQ, frame);

        // Consume the forces applied at the initial and final Frenet frames
        // associated with the obstacle.
        forceConsumer.consumePointForce(state, frame, p_OP, tension * t_P);
        forceConsumer.consumePointForce(state, frame, p_OQ, tension * t_Q);
    }

    // Forces applied to each via point.
    for (const auto& [ix, eltIx] : _viaPointIndexes) {
        // Calculate the via point's initial tangent direction (point from the
        // via point torwards the origin) and the final tangent direction
        // (point from the via point towards the insertion).
        const SimTK::UnitVec3 t_P =
                -cable.calcViaPointIncomingTangentDirection(state, ix);
        const SimTK::UnitVec3 t_Q =
                cable.calcViaPointOutgoingTangentDirection(state, ix);

        // Consume the forces applied at the via point.
        const auto& point =
                getElement<Scholz2015GeometryPathAbstractPoint>(eltIx);
        const auto& frame = point.findBaseFrame();
        const SimTK::Vec3 location = cable.calcViaPointStation(state, ix);
        forceConsumer.consumePointForce(state, frame, location, tension * t_P);
        forceConsumer.consumePointForce(state, frame, location, tension * t_Q);
    }

    // Force applied at path insertion point.
    // CableSpan::calcTerminationTangentDirection() returns the tangent
    // direction of the cable at insertion point, pointing towards the insertion
    // in the opposite direction of the tension force.
    forceConsumer.consumePointForce(state,
            insertion.findBaseFrame(),
            cable.calcTerminationStation(state),
            -tension * cable.calcTerminationTangentDirection(state));

    // Add in mobility forces that account for the work done by moving path
    // points.
    const SimTK::Array_<SimTK::MobilizedBodyIndex> bodies =
            cable.getMovingStationBodies();
    if (!bodies.empty()) {
        SimTK::Vector mobilityForces(state.getNU(), 0.);
        cable.applyMobilityForces(state, tension, mobilityForces);
        const auto& matter = getModel().getMatterSubsystem();
        for (SimTK::MobilizedBodyIndex mbx : bodies) {
            const SimTK::MobilizedBody& mobod = matter.getMobilizedBody(mbx);
            const int firstU = mobod.getFirstUIndex(state);
            for (SimTK::MobilizerUIndex iu(0); iu < mobod.getNumU(state);
                    ++iu) {
                forceConsumer.consumeMobilityForce(state, mbx, iu,
                        mobilityForces[firstU + iu]);
            }
        }
    }
}

//=============================================================================
// MODEL COMPONENT INTERFACE
//=============================================================================
void Scholz2015GeometryPath::extendConnectToModel(Model& model) {
    Super::extendConnectToModel(model);

    OPENSIM_THROW_IF_FRMOBJ(getNumPathPoints() < 2, Exception,
            "Expected at least two path points before finalizing the path, but "
            "{} path point(s) were found. Use addPathPoint() to add a path "
            "point to the path.", getNumPathPoints());
    OPENSIM_THROW_IF_FRMOBJ(
            tryGetElement<Scholz2015GeometryPathAbstractPoint>(0) == nullptr,
            Exception, "Expected the first element of the path to be a path "
            "point, but it is an obstacle.");
    OPENSIM_THROW_IF_FRMOBJ(
            tryGetElement<Scholz2015GeometryPathAbstractPoint>(
                    getNumPathElements() - 1) == nullptr,
            Exception, "Expected the last element of the path to be a path "
            "point, but it is an obstacle.");
}

void Scholz2015GeometryPath::extendAddToSystem(
        SimTK::MultibodySystem& system) const {
    Super::extendAddToSystem(system);

    // First, we need to clear the via point and obstacle indexes so that
    // repeated calls to addToSystem() do not add the same via points and
    // obstacles to the list of indexes multiple times.
    _viaPointIndexes.clear();
    _obstacleIndexes.clear();

    const Scholz2015GeometryPathAbstractPoint& origin = getOrigin();
    const Scholz2015GeometryPathAbstractPoint& insertion = getInsertion();
    SimTK::CableSubsystem& cables = system.updCableSubsystem();
    SimTK::CableSpan cable(cables,
        origin.getParentFrame().getMobilizedBodyIndex(),
        origin.createCableSpanStation(),
        insertion.getParentFrame().getMobilizedBodyIndex(),
        insertion.createCableSpanStation());

    for (int ielt = 1; ielt < getProperty_path_elements().size() - 1; ++ielt) {
        if (const auto* point =
                    tryGetElement<Scholz2015GeometryPathAbstractPoint>(ielt)) {
            SimTK::CableSpanViaPointIndex ix = cable.addViaPoint(
                point->getParentFrame().getMobilizedBodyIndex(),
                point->createCableSpanStation());
            _viaPointIndexes.emplace_back(std::make_pair(ix, ielt));
        } else if (const auto* obstacle =
                    tryGetElement<Scholz2015GeometryPathObstacle>(ielt)) {
            SimTK::CableSpanObstacleIndex ix = cable.addObstacle(
                obstacle->getContactGeometry().getFrame()
                                              .getMobilizedBodyIndex(),
                obstacle->getContactGeometry().getTransform(),
                std::make_shared<SimTK::ContactGeometry>(
                    obstacle->getContactGeometry().createSimTKContactGeometry()),
                obstacle->getContactHint());
            _obstacleIndexes.emplace_back(std::make_tuple(ix, ielt));
        }
    }

    cable.setSmoothnessTolerance(1e-5);
    cable.setCurveSegmentAccuracy(1e-10);
    cable.setSolverMaxIterations(50);
    cable.setAlgorithm(SimTK::CableSpanAlgorithm::Scholz2015);
    cable.setUseWarmStart(get_use_warm_start());
    _index = cable.getIndex();
}


void Scholz2015GeometryPath::extendPreScale(const SimTK::State& s,
        const ScaleSet& scaleSet) {
    Super::extendPreScale(s, scaleSet);
    setPreScaleLength(s, getLength(s));
}

void Scholz2015GeometryPath::extendPostScale(const SimTK::State& s,
        const ScaleSet& scaleSet) {
    Super::extendPostScale(s, scaleSet);
    getLength(s);
}

//=============================================================================
// CONVENIENCE METHODS
//=============================================================================
void Scholz2015GeometryPath::constructProperties() {
    constructProperty_path_elements();
    constructProperty_use_warm_start(false);
}

const Scholz2015GeometryPathObstacle* Scholz2015GeometryPath::getObstacle(
        int obstacleIndex) const {
    OPENSIM_THROW_IF_FRMOBJ(
            obstacleIndex < 0 || obstacleIndex >= getNumObstacles(), Exception,
            "Index {} is out of range. There are {} obstacles in the path.",
            obstacleIndex, getNumObstacles());

    int count = 0;
    for (int i = 0; i < getNumPathElements(); ++i) {
        if (const auto* obstacle =
                tryGetElement<Scholz2015GeometryPathObstacle>(i)) {
            if (count == obstacleIndex) {
                return obstacle;
            }
            ++count;
        }
    }

    // We should never reach this point.
    OPENSIM_THROW_FRMOBJ(Exception,
            "Obstacle index {} could not be found.", obstacleIndex);
}

const SimTK::CableSpan& Scholz2015GeometryPath::getCableSpan() const {
    return getModel().getMultibodySystem().getCableSubsystem().getCable(_index);
}

SimTK::CableSpan& Scholz2015GeometryPath::updCableSpan() {
    return getModel().updMultibodySystem().updCableSubsystem().updCable(_index);
}
