//
// Created by gionimbus on 7/13/26.
//

#ifndef LITTLE_PROGRAM_STATE_H
#define LITTLE_PROGRAM_STATE_H


#include <array>
#include "Discrete_point.h"

struct State {
    State ();
    explicit State (const std::array<Discrete_point, 3>& points);
    void print () const;

    std::array<Discrete_point, 3> p;  // lattice node of every board (until it arrives)
    std::array<int, 3> arrival;       // NOT_ARRIVED, or how the board reached its star with the final L (see A_star)
    long g;
    long f;
};


#endif //LITTLE_PROGRAM_STATE_H
