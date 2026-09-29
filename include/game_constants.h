/**
 * @file game_constants.h
 * @brief Field-state accessors, decision helpers and scoring-mechanism commands.
 * Stores loactions of game elements that stay fixed throughout the game
 */
#pragma once

#include "gg_types.h"

//Goals
inline const Point center_goal_point = Point(0,0);
inline const GameObjectZone center_goal_zone = GameObjectZone(center_goal_point,8,8);

inline const Point blue_front_goal_point;
inline const GameObjectZone blue_front_goal_zone;

inline const Point blue_right_goal_point;
inline const GameObjectZone blue_right_goal_zone;

inline const Point red_left_goal_point;
inline const GameObjectZone red_left_goal_zone;

inline const Point red_back_goal_point;
inline const GameObjectZone red_back_goal_zone;

inline const Point neutral_front_goal_point;
inline const GameObjectZone neutral_front_goal_zone;

inline const Point neutral_right_goal_point;
inline const GameObjectZone neutral_right_goal_zone;

inline const Point neutral_left_goal_point;
inline const GameObjectZone neutral_left_goal_zone;

inline const Point neutral_back_goal_point;
inline const GameObjectZone neutral_back_goal_zone;

inline const Point goal_points[] = {center_goal_point, blue_front_goal_point, blue_right_goal_point,
red_left_goal_point, red_back_goal_point, neutral_front_goal_point,
neutral_right_goal_point, neutral_left_goal_point, neutral_back_goal_point};

inline const GameObjectZone goal_zones[] = {center_goal_zone, blue_front_goal_zone, blue_right_goal_zone,
red_left_goal_zone, red_back_goal_zone, neutral_front_goal_zone,
neutral_right_goal_zone, neutral_left_goal_zone, neutral_back_goal_zone};

//Toggles
inline const Point front_toggle_point = Point(0,72);
inline const GameObjectZone front_toggle_zone = GameObjectZone(front_toggle_point,30,1);

inline const Point back_toggle_point;
inline const GameObjectZone back_toggle_zone;

inline const Point left_toggle_point;
inline const GameObjectZone left_toggle_zone;

inline const Point right_toggle_point;
inline const GameObjectZone right_toggle_zone;

inline const Point toggle_points[] = {front_toggle_point, back_toggle_point, left_toggle_point, right_toggle_point};
inline const GameObjectZone toggle_zones[] = {front_toggle_zone, back_toggle_zone, left_toggle_zone, right_toggle_zone};

//Loaders
inline const Point top_right_loader_point = Point(69,60);
inline const GameObjectZone top_right_loader_zone = GameObjectZone(top_right_loader_point,6,6);

inline const Point bottom_right_loader_point;
inline const GameObjectZone bottom_right_loader_zone;

inline const Point top_left_loader_point;
inline const GameObjectZone top_left_loader_zone;

inline const Point bottom_left_loader_point;
inline const GameObjectZone bottom_left_loader_zone;

inline const Point loader_points[] = {top_right_loader_point, bottom_right_loader_point, top_left_loader_point, bottom_left_loader_point};

inline const GameObjectZone loader_zones[] = {top_right_loader_zone, bottom_right_loader_zone, top_left_loader_zone, bottom_left_loader_zone};