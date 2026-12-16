//
// Created by gionimbus on 7/13/26.
//

#ifndef PATHFINDER_STATE_H
#define PATHFINDER_STATE_H


#include <array>
#include "Discrete_point.h"

// Phase of a board in the A* WITHOUT PAUSES
enum class Phase : unsigned char {
    waiting, // still at the start: it may wait here (this is its start delay)
    moving,  // it has left: it takes a step at every step of the search, never stops, never reverses
    arrived  // it is on its EXACT goal and never moves again
};

struct State {
    State ();
    explicit State (const std::array<Discrete_point, 3>& points);
    void print () const;

    std::array<Discrete_point, 3> p;  // lattice node of every board (meaningless once arrived)
    std::array<Phase, 3> phase;
    std::array<int, 3> direction;     // last lattice step of every board (index in DIRECTIONS, 0 = none)
    long time;                        // step index: used only by the prioritised search (moving obstacles)
    long g;
    long f;
};


#endif //PATHFINDER_STATE_H
