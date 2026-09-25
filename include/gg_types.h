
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