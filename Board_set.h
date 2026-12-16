//
// Created by gionimbus on 7/13/26.
//

#ifndef LITTLE_PROGRAM_BOARD_SET_H
#define LITTLE_PROGRAM_BOARD_SET_H


#include <array>
#include "Asterism.h"
#include "Board.h"

class Board_set {
    friend class Animation;

public:
    Board_set ();

    bool detect_collision (bool buffer_active) const ;
    bool detect_collision (bool buffer_active, const std::array<bool, 3>& active_boards) const ;
    double calculate_pair_distance (int i, int j) const;   // real distance between the profiles of boards i and j
    bool detect_vignette_fov_small (bool buffer_active) const;
    bool detect_vignette_fov_large (bool buffer_active) const;

    // All the valid assignments star -> board for 'destination', the best first: in range, real profiles
    // not touching at the arrival, FoV free if requested. Ordered by the longest travel (it sets the
    // duration of the move), then by the total travel.
    std::vector<Asterism> list_alignments (const Asterism& destination) const;

    bool align (Asterism& destination);
    bool align (Asterism& start, Asterism& destination);

    double calculate_distance (const Asterism& aligned_destination) const;

    void teleport (const Asterism& aligned_destination);
    void teleport_home ();

    void step_move (const Asterism& aligned_destination);

    bool is_destination_in_range (const Asterism& aligned_destination) const;
    bool is_destination_reached (const Asterism& aligned_destination, double tolerance = DESTINATION_REACHED_TOLERANCE) const;

    // Motion axes of board i (used by the lattice of the search)
    Vector axis_up (int i) const { return boards[i].axis_up; }
    Vector axis_right (int i) const { return boards[i].axis_right; }

private:
    std::array<Board, 3> boards;

    Circle technical_field;
    Polygon fov_small;
    Polygon fov_large;
};


#endif //LITTLE_PROGRAM_BOARD_SET_H
