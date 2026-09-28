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

//Loaders