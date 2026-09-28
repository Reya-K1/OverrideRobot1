
/**
 * @file gg_types.h
 * @brief Shared data types for field state: colors, coordinates and robot load.
 *
 * Included by gg_utils.h and by any file that needs these types without
 * pulling in the field-AI and scoring functions.
 */
#pragma once

#include <array>
#include <map>
#include <optional>
#include <vector>

/**
 * @brief Color of a pin or toggle on the field.
 *
 * The underlying char matches the single-letter codes (B/R/Y), so a value can
 * be printed or logged with `static_cast<char>(color)`.
 */
enum class OverrideColor : char {
    Blue   = 'B',  ///< Blue alliance / blue element
    Red    = 'R',  ///< Red alliance / red element
    Yellow = 'Y'   ///< Neutral yellow element
};

/**
 * @brief A 2D location on the field.
 *
 * Units and origin must match the robot's odometry (e.g. inches from the
 * field's bottom-left corner). Provides ordering so it can be a std::map key.
 */
struct Point {
    double x;  ///< Horizontal field coordinate
    double y;  ///< Vertical field coordinate

    /**
     * @brief Constructs a point.
     * @param xVal X coordinate of point.
     * @param yVal Y coordinate of point.
     */
    Point(float xVal, float yVal) : x(xVal), y(yVal) {}

    /**
     * @brief Orders points by x, then y. Required for use as a std::map key.
     * @param other Point to compare against.
     * @return true if this point sorts before @p other.
     */
    bool operator<(const Point& other) const {
        return (x < other.x) || (x == other.x && y < other.y);
    }

    /**
     * @brief Exact equality of both coordinates.
     * @param other Point to compare against.
     * @return true if x and y are both equal.
     */
    bool operator==(const Point& other) const {
        return x == other.x && y == other.y;
    }
};

/**
 * @brief A rectangular region of the field that the robot is not allowed to enter.
 *
 * Defined by its center point, width (x-axis extent), and length (y-axis
 * extent), using the same units and origin as Point (e.g. inches from the
 * field's bottom-left corner). Bounds are precomputed at construction so
 * contains() is just comparisons — safe to call every control loop iteration.
 * Provides ordering so it can be a std::map key.
 */
struct GameObjectZone {
    Point center;   ///< Center of the rectangle
    double width;   ///< Full extent along x
    double length;  ///< Full extent along y

    double minX;  ///< Precomputed left edge
    double maxX;  ///< Precomputed right edge
    double minY;  ///< Precomputed bottom edge
    double maxY;  ///< Precomputed top edge

    /**
     * @brief Constructs a zone and precomputes its bounding edges.
     * @param c Center of the rectangle.
     * @param w Full width (x-axis extent).
     * @param l Full length (y-axis extent).
     */
    GameObjectZone(Point c, double w, double l)
        : center(c), width(w), length(l),
          minX(c.x - w / 2.0), maxX(c.x + w / 2.0),
          minY(c.y - l / 2.0), maxY(c.y + l / 2.0) {}

    /**
     * @brief Checks whether a point falls inside (or on the border of) this zone.
     * @param p Point to test.
     * @return true if @p p is within the rectangle's bounds, inclusive.
     */
    bool contains(const Point& p) const {
        return p.x >= minX && p.x <= maxX &&
               p.y >= minY && p.y <= maxY;
    }

    /**
     * @brief Orders zones by center, then width, then length.
     * @param other KeepOutZone to compare against.
     * @return true if this zone sorts before @p other.
     */
    bool operator<(const GameObjectZone& other) const {
        return (center < other.center) ||
               (center == other.center && width < other.width) ||
               (center == other.center && width == other.width && length < other.length);
    }

    /**
     * @brief Exact equality of center, width, and length.
     * @param other KeepOutZone to compare against.
     * @return true if center, width, and length are all equal.
     */
    bool operator==(const GameObjectZone& other) const {
        return center == other.center && width == other.width && length == other.length;
    }
};

/**
 * @brief What the robot is currently holding.
 */
struct RobotLoad {
    bool hasCup = false;              ///< true if a cup is in the robot
    bool hasPin = false;              ///< true if a pin is in the robot
    OverrideColor pinColor = OverrideColor::Yellow;   ///< Color of the held pin; only valid when hasPin is true
};

/**
 * @brief Index of each robot within a RobotPositions array.
 */
enum RobotIndex {
    SELF       = 0,  ///< This robot
    PARTNER    = 1,  ///< Alliance partner
    OPPONENT_1 = 2,  ///< First opposing robot
    OPPONENT_2 = 3   ///< Second opposing robot
};

/// Goal location -> sequence of pin colors stacked on that goal (bottom to top).
using PinMap = std::map<Point, std::vector<OverrideColor>>;

/// Toggle location -> current color of that toggle.
using ToggleMap = std::map<Point, OverrideColor>;

/// Positions of all four robots, indexed by RobotIndex.
using RobotPositions = std::array<Point, 4>;