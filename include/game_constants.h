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

//Toggles
inline const Point front_toggle_point = Point(0,72);
inline const GameObjectZone front_toggle_zone = GameObjectZone(front_toggle_point,30,1);

//Loaders
inline const Point top_right_loader_point = Point(69,60);
inline const GameObjectZone top_right_loader_zone = GameObjectZone(top_right_loader_point,6,6);
