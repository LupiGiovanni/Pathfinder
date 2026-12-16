//
// Created by gionimbus on 7/13/26.
//

#ifndef LITTLE_PROGRAM_BOARD_H
#define LITTLE_PROGRAM_BOARD_H


#include "helper.h"

enum class Board_type { board_0, board_1, board_2 }; // See documentation for CAD reference

class Board {
    friend class Board_set;
    friend class Animation;

private:
    Polygon profile;        // the buffer is a distance, not a second polygon (see helper.h)

    Point pom_position;
    Point pom_home_position;
    Polygon pom_range;
    Polygon pom_safe_zone;

    Vector axis_up;         // unit vectors of the two motion axes (they define the search lattice)
    Vector axis_right;

    double velocity;
    Board_type type;

    explicit Board (Board_type t);

    bool teleport (double pom_position_delta_x, double pom_position_delta_y);
    bool teleport (const Point& pom_destination);
    void teleport_home ();

    bool step_move (const Point& pom_destination);

    bool is_point_in_pom_range (const Point& point) const;
    bool is_destination_reached (const Point& pom_destination, double tolerance = DESTINATION_REACHED_TOLERANCE) const;

    double calculate_distance (const Point& pom_destination) const;
    double calculate_distance (const Board& other) const;     // real distance between the two profiles
    double calculate_distance (const Polygon& area) const;    // real distance between the profile and an area
};


#endif //LITTLE_PROGRAM_BOARD_H
