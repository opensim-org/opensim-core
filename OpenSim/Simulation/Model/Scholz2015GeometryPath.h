#ifndef OPENSIM_SCHOLZ_2015_GEOMETRY_PATH_H
#define OPENSIM_SCHOLZ_2015_GEOMETRY_PATH_H
/* -------------------------------------------------------------------------- *
 *                   OpenSim:  Scholz2015GeometryPath.h                       *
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

#include <OpenSim/Simulation/Model/AbstractGeometryPath.h>

#include <OpenSim/Common/Function.h>

#include <OpenSim/Simulation/Model/ContactGeometry.h>
#include <OpenSim/Simulation/MomentArmSolver.h>
#include <OpenSim/Simulation/SimbodyEngine/Coordinate.h>

#include <simbody/internal/CableSpan.h>
namespace OpenSim {

/**
 * \section Scholz2015GeometryPathElement
 * An abstract class representing an element in a `Scholz2015GeometryPath`.
 *
 * Concrete implementations of this class should represent geometric elements
 * in a path (e.g., path points and obstacles). Path elements of a
 * `Scholz2015GeometryPath` are stored as an ordered list in the `path_elements`
 * property.
 *
 * @see Scholz2015GeometryPathAbstractPoint
 * @see Scholz2015GeometryPathObstacle
 * @see Scholz2015GeometryPath
 */
class OSIMSIMULATION_API Scholz2015GeometryPathElement : public ModelComponent {
OpenSim_DECLARE_ABSTRACT_OBJECT(Scholz2015GeometryPathElement, ModelComponent);
};

/**
 * \section Scholz2015GeometryPathAbstractPoint
 * An abstract class representing a point in a `Scholz2015GeometryPath`, which
 * the path must pass through.
 *
 * Concrete implementations of this class define the location of the point in
 * the `PhysicalFrame` connected to the `parent_frame` socket, which may be
 * fixed or depend on the state.
 *
 * @see Scholz2015GeometryPathPoint
 * @see Scholz2015GeometryPathMovingPoint
 * @see Scholz2015GeometryPath
 */
class OSIMSIMULATION_API Scholz2015GeometryPathAbstractPoint :
        public Scholz2015GeometryPathElement {
OpenSim_DECLARE_ABSTRACT_OBJECT(Scholz2015GeometryPathAbstractPoint,
        Scholz2015GeometryPathElement);
public:
//=============================================================================
// SOCKETS
//=============================================================================
    OpenSim_DECLARE_SOCKET(parent_frame, PhysicalFrame,
            "The frame in which the point's location is defined.");

//=============================================================================
// METHODS
//=============================================================================
    /**
     * Get the frame in which the point's location is defined.
     */
    const PhysicalFrame& getParentFrame() const;

    /**
     * Find the base frame of the point's parent frame.
     */
    const PhysicalFrame& findBaseFrame() const;

    /**
     * Create the `SimTK::CableSpanStation` for this point, defined in the base
     * frame of the parent frame (see findBaseFrame()).
     */
    virtual SimTK::CableSpanStation createCableSpanStation() const = 0;
};

/**
 * \section Scholz2015GeometryPathPoint
 * A class representing a point in a `Scholz2015GeometryPath` that is fixed in
 * its parent frame, at the location given by the `location` property.
 *
 * Users should not create instances of this class directly. Instead, use the
 * `appendPathPoint()` method of `Scholz2015GeometryPath` to append path
 * points.
 *
 * @see Scholz2015GeometryPath
 */
class OSIMSIMULATION_API Scholz2015GeometryPathPoint :
        public Scholz2015GeometryPathAbstractPoint {
OpenSim_DECLARE_CONCRETE_OBJECT(Scholz2015GeometryPathPoint,
        Scholz2015GeometryPathAbstractPoint);
public:
//=============================================================================
// PROPERTIES
//=============================================================================
    OpenSim_DECLARE_PROPERTY(location, SimTK::Vec3,
            "The location of the point in the parent frame.");

//=============================================================================
// METHODS
//=============================================================================
    // CONSTRUCTOR(S)
    Scholz2015GeometryPathPoint();

    // PATH ELEMENT INTERFACE
    SimTK::CableSpanStation createCableSpanStation() const override;

    // OBJECT INTERFACE
    void updateFromXMLNode(SimTK::Xml::Element& node,
            int versionNumber) override;

protected:
    void extendScale(const SimTK::State& s, const ScaleSet& scaleSet) override;
};

/**
 * \section Scholz2015GeometryPathMovingPoint
 * A class representing a moving point in a `Scholz2015GeometryPath`.
 *
 * The location of the point in its parent frame is a function of a set of
 * generalized coordinates, with components given by the properties
 * `x_location`, `y_location`, and `z_location`. The arguments of the functions
 * are the coordinates connected to the `coordinates` socket, in order. The
 * functions must support first derivatives, which the path uses for its
 * lengthening speed and for the generalized forces it applies through the
 * coordinates.
 *
 * Users should not create instances of this class directly. Instead, use the
 * `appendPathPoint()` methods of `Scholz2015GeometryPath` to append path
 * points.
 *
 * @note The location functions are not currently updated when the model is
 * scaled (e.g., via `Model::scale()`), so moving path points keep their
 * unscaled locations in the parent frame.
 *
 * @see Scholz2015GeometryPath
 */
class OSIMSIMULATION_API Scholz2015GeometryPathMovingPoint :
        public Scholz2015GeometryPathAbstractPoint {
OpenSim_DECLARE_CONCRETE_OBJECT(Scholz2015GeometryPathMovingPoint,
        Scholz2015GeometryPathAbstractPoint);
public:
//=============================================================================
// PROPERTIES
//=============================================================================
    OpenSim_DECLARE_PROPERTY(x_location, Function,
            "The x-component of the point's location in the parent frame as a "
            "function of the connected coordinates.");
    OpenSim_DECLARE_PROPERTY(y_location, Function,
            "The y-component of the point's location in the parent frame as a "
            "function of the connected coordinates.");
    OpenSim_DECLARE_PROPERTY(z_location, Function,
            "The z-component of the point's location in the parent frame as a "
            "function of the connected coordinates.");

//=============================================================================
// SOCKETS
//=============================================================================
    OpenSim_DECLARE_LIST_SOCKET(coordinates, Coordinate,
            "The coordinates associated with the location function arguments, "
            "in order.");

//=============================================================================
// METHODS
//=============================================================================
    // CONSTRUCTOR(S)
    Scholz2015GeometryPathMovingPoint();

    // ACCESSOR(S)
    /**
     * Get the coordinates associated with the location function arguments, in
     * order.
     */
    std::vector<const Coordinate*> getCoordinates() const;

    // PATH ELEMENT INTERFACE
    SimTK::CableSpanStation createCableSpanStation() const override;

protected:
    // COMPONENT INTERFACE
    void extendFinalizeFromProperties() override;
};

/**
 * \section Scholz2015GeometryPathObstacle
 * A class representing an obstacle in a `Scholz2015GeometryPath`.
 *
 * A path obstacle consists of a `Socket` connected to a `ContactGeometry` and
 * an initial guess for the wrapping solver via the `contact_hint` property. The
 * `ContactGeometry` is used internally to provide an equivalent
 * `SimTK::ContactGeometry` which is needed by `SimTK::CableSpan` to define a
 * wrapping surface. The contact hint is a `SimTK::Vec3` defining a
 * point on the surface, in the surface coordinates, which `SimTK::CableSpan`
 * uses to shoot a zero-length geodesic to initialize the wrapping solver. The
 * contact hint need not lie on the surface, nor does it need to belong to a
 * valid (i.e., converged) wrapping path.
 *
 * Users should not create instances of this class directly. Instead, use the
 * `appendObstacle()` method of `Scholz2015GeometryPath` to append obstacles.
 *
 * @see Scholz2015GeometryPath
 */
class OSIMSIMULATION_API Scholz2015GeometryPathObstacle :
        public Scholz2015GeometryPathElement {
OpenSim_DECLARE_CONCRETE_OBJECT(Scholz2015GeometryPathObstacle,
        Scholz2015GeometryPathElement);
public:
//=============================================================================
// SOCKETS
//=============================================================================
    OpenSim_DECLARE_SOCKET(contact_geometry, ContactGeometry,
            "The contact geometry representing the obstacle.");

//=============================================================================
// PROPERTIES
//=============================================================================
    OpenSim_DECLARE_PROPERTY(contact_hint, SimTK::Vec3,
            "The contact hint for the obstacle.");

//=============================================================================
// METHODS
//=============================================================================
    // CONSTRUCTOR(S)
    Scholz2015GeometryPathObstacle();

    // ACCESSOR(S)
    /**
     * Get the ContactGeometry associated with this obstacle.
     */
    const ContactGeometry& getContactGeometry() const;

    /**
     * Get the contact hint for the obstacle.
     */
    const SimTK::Vec3& getContactHint() const;
};

//=============================================================================
//                       SCHOLZ 2015 GEOMETRY PATH
//=============================================================================

/**
 * @section Scholz2015GeometryPath
 * A concrete class representing a geometric path object defined by a list of
 * path points and wrapping obstacles.
 *
 * @note `Scholz2015GeometryPath` is an experimental class. The default settings
 *       and algorithms in the underlying wrapping engine (`SimTK::CableSpan`)
 *       may change in future releases to address robustness issues.
 *
 * The path consists of straight line segments and curved line segments: a
 * curved segment over each obstacle, and straight segments connecting path
 * points to obstacles. If no obstacle lies between two path points, the points
 * will be connected by a straight line segment. The path is computed as a
 * geodesic to provide a shortest path over the surface. During a simulation,
 * the cable can slide freely over the obstacle surfaces. It can lose contact
 * with a surface and miss that obstacle in a straight line. Similarly the cable
 * can touchdown on the obstacle if the surface obstructs the straight line
 * segment again.
 *
 * The path is computed as an optimization problem by computing natural geodesic
 * corrections for each curve segment to compute the locally shortest path,
 * as described in the following publication:
 *
 *     Scholz, A., Sherman, M., Stavness, I. et al (2015). A fast multi-obstacle
 *     muscle wrapping method using natural geodesic variations. Multibody
 *     System Dynamics 36, 195–219.
 *
 * The overall path is locally the shortest, allowing winding over an obstacle
 * multiple times, without flipping to the other side. By default, path
 * solutions are computed from scratch using the user-specified "contact hints"
 * associated with each wrap obstacle (see @ref appending_obstacles for
 * details). Alternatively, the wrapping solver can use the most recently
 * computed solution (e.g., from a previous time step in a forward integration)
 * as a warm start to improve performance (see method `getUseWarmStart()` for
 * more information). In other scenarios where the configuration of the model,
 * and therefore path solutions, may change rapidly, it is recommended to
 * disable this warm starts to avoid inconsistent path solutions.
 *
 * This class encapsulates `SimTK::CableSpan`, the Simbody implementation of
 * this algorithm. For the full details concerning this class, see the Simbody
 * API documentation.
 *
 * @subsection construction Constructing a Scholz2015GeometryPath
 *
 * The simplest valid path consists of two path points: an origin and an
 * insertion point:
 *
 * \code{.cpp}
 * Model model = ModelFactory::createDoublePendulum();
 * Scholz2015GeometryPath* path = new Scholz2015GeometryPath();
 * path.appendPathPoint(model.getGround(), SimTK::Vec3(0.05, 0.05, 0.));
 * path.appendPathPoint(model.getComponent<Body>("/bodyset/b0"),
 *         SimTK::Vec3(-0.5, 0.1, 0.));
 * model.addComponent(path);
 * \endcode
 *
 * Typically, a Scholz2015GeometryPath will be used to define the geometry of
 * path-based force generating elements, e.g., `PathSpring`, `PathActuator`,
 * `Muscle`, etc. This example shows how to create a `PathSpring` and set the
 * 'path' property to a Scholz2015GeometryPath:
 *
 * \code{.cpp}
 * auto* spring = new PathSpring();
 * spring->setName("path_spring");
 * spring->setRestingLength(0.25);
 * spring->setDissipation(0.75);
 * spring->setStiffness(10.0);
 * spring->set_path(Scholz2015GeometryPath());
 * model.addComponent(spring);
 *
 * auto& path = spring->updPath<Scholz2015GeometryPath>();
 * path.setName("path");
 * path.appendPathPoint(model.getGround(), SimTK::Vec3(0.05, 0.05, 0));
 * path.appendPathPoint(model.getComponent<Body>("/bodyset/b1"),
 *         SimTK::Vec3(-0.25, 0.1, 0));
 * \endcode
 *
 * @note We append path points *after* the `Scholz2015GeometryPath` has been
 * added to the `PathSpring`, so that the connections for each path point's
 * parent frame `Socket` remain valid. If we instead called `set_path()` after
 * each path point was appended, the `Socket` connections would be broken when
 * the `Scholz2015GeometryPath` is copied into the `PathSpring`.
 *
 * @subsection appending_obstacles Appending Wrap Obstacles
 *
 * Wrap obstacles are defined by `ContactGeometry` objects which encapsulate
 * a wrapping geometry, the `PhysicalFrame` that the geometry is attached to,
 * and the location and orientation of the geometry in that frame. The following
 * concrete implementations of `ContactGeometry` are recommended for use with
 * `Scholz2015GeometryPath`:
 * - `ContactSphere`
 * - `ContactCylinder`
 * - `ContactEllipsoid`
 * - `ContactTorus`
 *
 * Use `appendObstacle()` to append a `ContactGeometry` wrapping obstacle to
 * path, along with a "contact hint" that is used to initialize the wrapping
 * solver:
 *
 * \code{.cpp}
 * auto* obstacle = new ContactCylinder(0.15,
 *         SimTK::Vec3(-0.2, 0.2, 0), SimTK::Vec3(0),
 *         model.getComponent<Body>("/bodyset/b0"));
 * model.addComponent(obstacle);
 * path.appendObstacle(*obstacle, SimTK::Vec3(0., 0.15, 0.));
 * \endcode
 *
 * The contact hint is a `SimTK::Vec3` defining a point on the surface in local
 * surface frame coordinates. The point will be used to provide an initial guess
 * when solving for the path. As such, it does not have to lie on the contact
 * geometry's surface, nor does it have to belong to a valid cable path. For
 * obstacles with symmetry, the choice of the contact hint will determine which
 * side of the obstacle the path will wrap around.
 *
 * A `Scholz2015GeometryPath` must begin and end with a path point. Since we
 * appended an obstacle, we must append an additional path point to "close" the
 * path:
 *
 * \code{.cpp}
 * path.appendPathPoint(model.getComponent<Body>("/bodyset/b1"),
 *         SimTK::Vec3(-0.5, 0.1, 0.));
 * \endcode
 *
 * @subsection path_ordering Path Ordering
 *
 * The order in which obstacles and path points are appended to the path is
 * important. For example, consider the path we constructed above:
 *
 * \code{.cpp}
 * path.appendPathPoint(model.getGround(), SimTK::Vec3(0.05, 0.05, 0.));
 * path.appendPathPoint(model.getComponent<Body>("/bodyset/b0"),
 *         SimTK::Vec3(-0.5, 0.1, 0.));
 * path.appendObstacle(*obstacle, SimTK::Vec3(0., 0.15, 0.));
 * path.appendPathPoint(model.getComponent<Body>("/bodyset/b1"),
 *         SimTK::Vec3(-0.5, 0.1, 0.));
 * \endcode
 *
 * Using the order of calls above, we have explicitly defined a cylinder
 * obstacle to apply only to the portion of the path between the second and
 * third path points.
 *
 * By changing the order of the `appendObstacle()` and `appendPathPoint()`
 * calls, we could define a different path where a cylinder obstacle is applied
 * to the portion of the path between the first and second path points:
 *
 * \code{.cpp}
 * path.appendPathPoint(model.getGround(), SimTK::Vec3(0.05, 0.05, 0.));
 * path.appendObstacle(*obstacle, SimTK::Vec3(0., 0.15, 0.));
 * path.appendPathPoint(model.getComponent<Body>("/bodyset/b0"),
 *         SimTK::Vec3(-0.5, 0.1, 0.));
 * path.appendPathPoint(model.getComponent<Body>("/bodyset/b1"),
 *         SimTK::Vec3(-0.5, 0.1, 0.));
 * \endcode
 *
 * The location of the cylinder obstacle in this new path would likely need to
 * be updated to a new location that is consistent with the portion of the path
 * between the first and second path points to produce the desired wrapping
 * behavior. Note also that both of the path examples above are valid, since
 * each begins and ends with a path point.
 *
 * @subsection obstacle_properties Changing Obstacle Properties
 *
 * The properties of a `ContactGeometry` obstacle can be changed after it has
 * been appended to the path. However, if `ContactGeometry` properties are
 * changed, you must both rebuild the system *and* generate a new `SimTK::State`
 * in order for the change to take effect. For example, the following code shows
 * how to change the radius of a `ContactCylinder` obstacle and compute the new
 * path length:
 *
 * \code{.cpp}
 * model.updComponent<ContactCylinder>("/cylinder").setRadius(0.2);
 * SimTK::State state = model.initSystem();
 * model.realizePosition(state);
 * SimTK::Real length = path.getLength(state);
 * \endcode
 *
 * @note A new `SimTK::State` must be generated because changing
 * `ContactGeometry` properties will not invalidate the `SimTK::State` cache.
 * Reusing a previous `SimTK::State` with `path.getLength(state)` will return
 * the cached (and likely incorrect) path length value computed prior to the
 * property change.
 *
 * @subsection moment_arms Moment Arms
 *
 * computeMomentArm() computes the moment arm of the path with respect to a
 * coordinate q_i using the generalized force method of Sherman, Seth, and Delp
 * (2013), "What is a moment arm? Calculating muscle effectiveness in
 * biomechanical models using generalized coordinates", as implemented by
 * `SimTK::CableSpan::calcMomentArm()`:
 *
 * <pre>
 * r_i = ~f * C_i / s
 * </pre>
 *
 * where s is a unit path tension, f are the resulting mobility forces, and C_i
 * is the coupling vector: the generalized speeds u that satisfy the
 * velocity-level constraints enabled in the state when the rate of q_i is 1
 * (qdot_i = 1). The moment arm is therefore with respect to the coordinate's
 * value (q), not its speed (u).
 *
 * Joints whose generalized speeds are not the time derivatives of their
 * coordinates (u != qdot; e.g., BallJoint, EllipsoidJoint) are supported.
 * Additionaly, moment arm calculations account for any coordinates that are
 * coupled to the coordinate via the constraints enabled in the state (e.g., a
 * `CoordinateCouplerConstraint`). If the coordinate is locked or prescribed,
 * either by its `prescribed_function` or by a `SimTK::Motion` (e.g., from a
 * `PositionMotion`), the moment arm is computed as if it were free. An
 * exception is thrown if the coordinate cannot move without violating the
 * constraints enabled in the state.
 *
 * @note For best performance, realize the state to `SimTK::Stage::Velocity`
 * before calling computeMomentArm(). Otherwise, and whenever the coordinate is
 * locked or prescribed, the moment arm is computed on a copy of the
 * `SimTK::State`, which requires re-solving the path. Additionally, if the
 * coordinate is locked or prescribed, an internal copy of the `SimTK::State` is
 * required to disable the locks or prescribed motions before computing the
 * moment arm.
 *
 * @see Scholz2015GeometryPathPoint
 * @see Scholz2015GeometryPathObstacle
 */
class OSIMSIMULATION_API Scholz2015GeometryPath : public AbstractGeometryPath {
OpenSim_DECLARE_CONCRETE_OBJECT(Scholz2015GeometryPath, AbstractGeometryPath);

public:
//=============================================================================
// METHODS
//=============================================================================

    /** Default constructor. */
    Scholz2015GeometryPath();

    //** @name Path configuration */
    // @{
    /**
     * Append a path point to the path.
     */
    void appendPathPoint(const PhysicalFrame& frame,
            const SimTK::Vec3& location);

    /**
     * Append a moving path point to the path.
     *
     * The location in `frame` is a function of the coordinates at
     * `coordinatePaths` (in order), with components given by `xLocation`,
     * `yLocation`, and `zLocation`. The functions must take one argument per
     * coordinate and support first derivatives.
     *
     * @see Scholz2015GeometryPathMovingPoint
     */
    void appendPathPoint(const PhysicalFrame& frame,
            const Function& xLocation, const Function& yLocation,
            const Function& zLocation,
            const std::vector<std::string>& coordinatePaths);

    /**
     * Get the origin point of the path (i.e., the first path point).
     */
    const Scholz2015GeometryPathAbstractPoint& getOrigin() const;

    /**
     * Get the insertion point of the path (i.e., the last path point).
     */
    const Scholz2015GeometryPathAbstractPoint& getInsertion() const;

    /**
     * Get the path point at the specified index.
     *
     * The argument `pathPointIndex` is the index to the list of path points in
     * the path, not all path elements (e.g., obstacles). For example, if the
     * path consists of two path points and one obstacle, the valid indices are
     * 0 and 1.
     *
     * @note Avoid repeated calls to this method in performance-critical
     * code, as it may involve searching through the path elements.
     */
    const Scholz2015GeometryPathAbstractPoint& getPathPoint(
            int pathPointIndex) const;

    /**
     * Calculate the location of the origin point in the ground frame.
     *
     * @pre The underlying system must be created (e.g., via
     * Model::initSystem()) and the state realized to `SimTK::Stage::Position`.
     */
    SimTK::Vec3 calcOriginLocationInGround(const SimTK::State& s) const;

    /**
     * Calculate the location of the insertion point in the ground frame.
     *
     * @pre The underlying system must be created (e.g., via
     * Model::initSystem()) and the state realized to `SimTK::Stage::Position`.
     */
    SimTK::Vec3 calcInsertionLocationInGround(const SimTK::State& s) const;

    /**
     * Calculate the location of the via point at the specified index in the
     * ground frame.
     *
     * @pre The underlying system must be created (e.g., via
     * Model::initSystem()) and the state realized to `SimTK::Stage::Position`.
     * @throws Exception if `viaPointIndex` is less than 0 or greater than or
     * equal to the number of via points.
     *
     * @see getNumViaPoints()
     */
    SimTK::Vec3 calcViaPointLocationInGround(const SimTK::State& s,
            int viaPointIndex) const;

    /**
     * Add an obstacle to the path.
     *
     * The contact hint is a `SimTK::Vec3` defining a point on the surface, in
     * the surface coordinates, used to initialize the wrapping solver. The
     * contact hint need not lie on the surface, nor does it need to belong to a
     * valid wrapping path.
     *
     * @param contactGeometry  the ContactGeometry representing the obstacle.
     * @param contactHint      the point on the contact geometry surface, in
     *                         surface coordinates, that is used to initialize
     *                         the wrapping solver.
     *
     * @see Scholz2015GeometryPathObstacle
     */
    void appendObstacle(const ContactGeometry& contactGeometry,
            const SimTK::Vec3& contactHint);

    /**
     * Get the `ContactGeometry` associated with the obstacle at the specified
     * index.
     *
     * The argument `obstacleIndex` is the index to the list of obstacles in
     * the path, not all path elements (e.g., path points). For example, if the
     * path consists of two path points and one obstacle, the only valid index
     * is 0.
     *
     * @note Avoid repeated calls to this method in performance-critical
     * code, as it may involve searching through the path elements.
     */
    const ContactGeometry& getContactGeometry(int obstacleIndex) const;

    /**
     * Get the contact hint associated with the obstacle at the specified
     * index.
     *
     * The argument `obstacleIndex` is the index to the list of obstacles in
     * the path, not all path elements (e.g., path points). For example, if the
     * path consists of two path points and one obstacle, the only valid index
     * is 0.
     *
     * @note Avoid repeated calls to this method in performance-critical
     * code, as it may involve searching through the path elements.
     */
    const SimTK::Vec3& getContactHint(int obstacleIndex) const;

    /**
     * Get the number of path points in the path.
     */
    int getNumPathPoints() const;

    /**
     * Get the number of via points in the path.
     */
    int getNumViaPoints() const;

    /**
     * Get the number of obstacles in the path.
     */
    int getNumObstacles() const;

    /**
     * Get the total number of path elements (path points and obstacles) in the
     * path.
     */
    int getNumPathElements() const;

     /**
     * Set whether the path uses the most recently computed solution as a warm
     * start for the wrapping solver.
     *
     * Enable this setting when performing forward dynamics simulations or any
     * simulation where path solutions will be computed sequentially in time
     * (using reasonably small time steps). In other scenarios where the
     * configuration of the model, and therefore path solutions, may change
     * rapidly, it is recommended to disable this setting to avoid inconsistent
     * path solutions. If false, the path will always be computed from the curve
     * contact hints when realizing to SimTK::Stage::Position. Default: false.
     */
    void setUseWarmStart(bool useWarmStart);

    /**
     * Get whether the path uses the most recently computed solution as a warm
     * start for the wrapping solver.
     *
     * @see setUseWarmStart()
     */
    bool getUseWarmStart() const;

    // @}

    //** @name `AbstractGeometryPath` interface */
    // @{
    double getLength(const SimTK::State& s) const override;
    double getLengtheningSpeed(const SimTK::State& s) const override;
    double computeMomentArm(const SimTK::State& s,
            const Coordinate& coord) const override;
    bool isVisualPath() const override;

    /**
     * Find the list of paths to the independent coordinates on which the
     * kinematic state of this path depends.
     *
     * `Scholz2015GeometryPath`'s concrete implementation of this method finds
     * the joints lying between the frames associated with the path's origin and
     * insertion points and returns the coordinate paths associated with these
     * joints. Locked coordinates, prescribed coordinates, and coordinates
     * dependent on other coordinates via a `CoordinateCouplerConstraint` are
     * excluded from the list.
     *
     * @note An Exception is thrown if the joints between the frames associated
     * with the path's origin and insertion points pass through a kinematic
     * loop.
     *
     * @note This method uses several passes through the model's topology to
     * form the list of coordinate paths, so avoid repeated calls in performance
     * critical applications.
     *
     * @see SimulationUtilities::findJointsBetweenPhysicalFrames()
     */
    std::vector<ComponentPath>
    findIndependentCoordinates(const SimTK::State&) const override;
    // @}

    //** @name `ForceProducer` interface */
    // @{
    void produceForces(const SimTK::State& s, double tension,
            ForceConsumer& consumer) const override;
    // @}

private:
    void implForEachDecorativePathPoint(
        const SimTK::State&,
        const ModelDisplayHints&,
        const std::function<void(const DecorativePathPoint&)>&) const override;

    // PROPERTIES
    OpenSim_DECLARE_LIST_PROPERTY(path_elements, Scholz2015GeometryPathElement,
        "The list of elements (path points or obstacles) defining the path.");
    OpenSim_DECLARE_PROPERTY(use_warm_start, bool,
        "Whether to use the most recently computed soluation as a warm start "
        "for the wrapping solver. If false, the path will always be computed "
        "from the curve contact hints when realizing to SimTK::Stage::Position. "
        "Default: false.");

    // MODEL COMPONENT INTERFACE
    void extendConnectToModel(Model& model) override;
    void extendAddToSystem(SimTK::MultibodySystem& system) const override;
    void extendPreScale(const SimTK::State&, const ScaleSet&) override;
    void extendPostScale(const SimTK::State&, const ScaleSet&) override;

    // CONVENIENCE METHODS
    void constructProperties();

    // Get the obstacle at the specified index.
    // The argument `obstacleIndex` is the index to the list of obstacles in
    // the path, not all path elements (e.g., path points). For example, if the
    // path consists of two path points and one obstacle, the only valid index
    // is 0.
    const Scholz2015GeometryPathObstacle* getObstacle(int obstacleIndex) const;

    // Get a non-modifiable reference to a path element based on the element
    // index and type. Use this if you certain of the element type; otherwise,
    // use tryGetElement().
    template <typename ElementType>
    const ElementType& getElement(int index) const {
        OPENSIM_ASSERT_ALWAYS(index >= 0 && index < getNumPathElements());
        return dynamic_cast<const ElementType&>(get_path_elements(index));
    }

    // Get a modifiable reference to a path element based on the element index
    // and type. Use this if you certain of the element type; otherwise, use
    // tryUpdElement().
    template <typename ElementType>
    ElementType& updElement(int index) {
        OPENSIM_ASSERT_ALWAYS(index >= 0 && index < getNumPathElements());
        return dynamic_cast<ElementType&>(upd_path_elements(index));
    }

    // Attempt to get a non-modifiable pointer to a path element based on the
    // element index and type. Returns nullptr if the element is not of the
    // requested type.
    template <typename ElementType>
    const ElementType* tryGetElement(int index) const {
        OPENSIM_ASSERT_ALWAYS(index >= 0 && index < getNumPathElements());
        return dynamic_cast<const ElementType*>(&get_path_elements(index));
    }

    // Attempt to get a modifiable pointer to a path element based on the
    // element index and type. Returns nullptr if the element is not of the
    // requested type.
    template <typename ElementType>
    ElementType* tryUpdElement(int index) {
        OPENSIM_ASSERT_ALWAYS(index >= 0 && index < getNumPathElements());
        return dynamic_cast<ElementType*>(&upd_path_elements(index));
    }

    // Internal mutable access to the underlying SimTK::CableSpan.
    const SimTK::CableSpan& getCableSpan() const;
    SimTK::CableSpan& updCableSpan();

    // MEMBER VARIABLES
    mutable SimTK::ResetOnCopy<SimTK::CableSpanIndex> _index;
    using ObstacleIndexes = std::vector<std::tuple<
            SimTK::CableSpanObstacleIndex, int>>;
    mutable SimTK::ResetOnCopy<ObstacleIndexes> _obstacleIndexes;
    using ViaPointIndexes = std::vector<std::pair<
            SimTK::CableSpanViaPointIndex, int>>;
    mutable SimTK::ResetOnCopy<ViaPointIndexes> _viaPointIndexes;

};


} // namespace OpenSim

#endif // OPENSIM_SCHOLZ_2015_GEOMETRY_PATH_H
