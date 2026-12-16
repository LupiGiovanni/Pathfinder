//
// Created by gionimbus on 7/13/26.
//

#ifndef PATHFINDER_BOARD_SET_H
#define PATHFINDER_BOARD_SET_H


#include <array>
#include <vector>
#include "Asterism.h"
#include "Board.h"

// The three pairs of boards, always in this order
constexpr int PAIRS[3][2] = { {0, 1}, {1, 2}, {0, 2} };

// Safety thresholds of one move. A pair is safe at a sample if the distance between the two profiles is
// >= pair[p]; samples are never more than 'spacing' mm of travel apart, so the real distance stays
// >= pair[p] - spacing (5 mm with the default buffer) during the whole motion.
struct Safety {
    std::array<double, 3> pair;   // per pair (PAIRS order), normally 2 * buffer = 20 mm
    std::array<double, 3> fov;    // per board, distance from the FoV to keep (< 0: not checked)
    double spacing;               // largest travel of one board between two samples (mm)
};

class Board_set {
    friend class Animation;

public:
    Board_set ();

    bool detect_collision (bool buffer_active) const ;
    bool detect_collision (bool buffer_active, const std::array<bool, 3>& active_boards) const ;
    bool detect_vignette_fov_small (bool buffer_active) const;
    bool detect_vignette_fov_large (bool buffer_active) const;

    // Real distance between the profiles of boards i and j, and between board i and the FoV to keep free
    double calculate_pair_distance (int i, int j) const;
    double calculate_fov_distance (int i) const;

    // Thresholds for the move start -> destination (both aligned). If the start or the destination
    // themselves are closer than the buffer, the threshold of that pair is lowered to what is available.
    Safety safety (const Asterism& aligned_start, const Asterism& aligned_destination);

    // All the valid assignments star -> board for 'destination', the best first: in range, profiles
    // not touching at the arrival, FoV free if requested. Ordered by the longest travel (it sets the
    // duration of the move), then by the total travel.
    std::vector<Asterism> list_alignments (const Asterism& destination) const;

    bool align (Asterism& destination);
    bool align (Asterism& start, Asterism& destination);

    double calculate_distance (const Asterism& aligned_destination) const;

    void teleport (const Asterism& aligned_destination);
    void teleport_home ();
    Asterism get_position () const;

    bool is_destination_in_range (const Asterism& aligned_destination) const;
    bool is_destination_reached (const Asterism& aligned_destination, double tolerance = 1e-6) const;

    // Motion axes and range of board i (used by the lattice search)
    Vector axis_up (int i) const { return boards[i].axis_up; }
    Vector axis_right (int i) const { return boards[i].axis_right; }
    bool is_point_in_pom_range (int i, const Point& point) const { return boards[i].is_point_in_pom_range(point); }

private:
    std::array<Board, 3> boards;

    Circle technical_field;
    Polygon fov_small;
    Polygon fov_large;
};


#endif //PATHFINDER_BOARD_SET_H
