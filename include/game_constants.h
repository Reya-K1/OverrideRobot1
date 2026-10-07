/**
 * @file game_constants.h
 * @brief Locations of game elements that stay fixed throughout the game.
 *
 * Units are inches, origin at the field center, matching V5 GPS field
 * coordinates. Only the center goal, front toggle and top-right loader are
 * confirmed values; everything marked TODO is a placeholder to be measured.
 */
#pragma once

#include "gg_types.h"

// ---------------------------------------------------------------- Goals
inline const Point center_goal_point(0, 0);
inline const GameObjectZone center_goal_zone(center_goal_point, 8, 8);

// TODO: replace these placeholder coordinates with measured values
inline const Point blue_front_goal_point(24, 48);
inline const GameObjectZone blue_front_goal_zone(blue_front_goal_point, 8, 8);

inline const Point blue_right_goal_point(48, 24);
inline const GameObjectZone blue_right_goal_zone(blue_right_goal_point, 8, 8);

inline const Point red_left_goal_point(-48, -24);
inline const GameObjectZone red_left_goal_zone(red_left_goal_point, 8, 8);

inline const Point red_back_goal_point(-24, -48);
inline const GameObjectZone red_back_goal_zone(red_back_goal_point, 8, 8);

inline const Point neutral_front_goal_point(-24, 48);
inline const GameObjectZone neutral_front_goal_zone(neutral_front_goal_point, 8, 8);

inline const Point neutral_right_goal_point(48, -24);
inline const GameObjectZone neutral_right_goal_zone(neutral_right_goal_point, 8, 8);

inline const Point neutral_left_goal_point(-48, 24);
inline const GameObjectZone neutral_left_goal_zone(neutral_left_goal_point, 8, 8);

inline const Point neutral_back_goal_point(24, -48);
inline const GameObjectZone neutral_back_goal_zone(neutral_back_goal_point, 8, 8);

inline const Point goal_points[] = {
    center_goal_point, blue_front_goal_point, blue_right_goal_point,
    red_left_goal_point, red_back_goal_point, neutral_front_goal_point,
    neutral_right_goal_point, neutral_left_goal_point, neutral_back_goal_point};

inline const GameObjectZone goal_zones[] = {
    center_goal_zone, blue_front_goal_zone, blue_right_goal_zone,
    red_left_goal_zone, red_back_goal_zone, neutral_front_goal_zone,
    neutral_right_goal_zone, neutral_left_goal_zone, neutral_back_goal_zone};

// -------------------------------------------------------------- Toggles
// Thin bars along each wall (width = x extent, length = y extent).
// TODO: back/left/right are symmetric extrapolations from the front toggle.
inline const Point front_toggle_point(0, 72);
inline const GameObjectZone front_toggle_zone(front_toggle_point, 30, 1);

inline const Point back_toggle_point(0, -72);
inline const GameObjectZone back_toggle_zone(back_toggle_point, 30, 1);

inline const Point left_toggle_point(-72, 0);
inline const GameObjectZone left_toggle_zone(left_toggle_point, 1, 30);

inline const Point right_toggle_point(72, 0);
inline const GameObjectZone right_toggle_zone(right_toggle_point, 1, 30);

inline const Point toggle_points[] = {
    front_toggle_point, back_toggle_point, left_toggle_point, right_toggle_point};

inline const GameObjectZone toggle_zones[] = {
    front_toggle_zone, back_toggle_zone, left_toggle_zone, right_toggle_zone};

// -------------------------------------------------------------- Loaders
// TODO: bottom/left loaders are mirrored from the top-right loader.
inline const Point top_right_loader_point(69, 60);
inline const GameObjectZone top_right_loader_zone(top_right_loader_point, 6, 6);

inline const Point bottom_right_loader_point(69, -60);
inline const GameObjectZone bottom_right_loader_zone(bottom_right_loader_point, 6, 6);

inline const Point top_left_loader_point(-69, 60);
inline const GameObjectZone top_left_loader_zone(top_left_loader_point, 6, 6);

inline const Point bottom_left_loader_point(-69, -60);
inline const GameObjectZone bottom_left_loader_zone(bottom_left_loader_point, 6, 6);

inline const Point loader_points[] = {
    top_right_loader_point, bottom_right_loader_point,
    top_left_loader_point, bottom_left_loader_point};

inline const GameObjectZone loader_zones[] = {
    top_right_loader_zone, bottom_right_loader_zone,
    top_left_loader_zone, bottom_left_loader_zone};