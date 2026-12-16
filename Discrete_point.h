//
// Created by gionimbus on 7/13/26.
//

#ifndef LITTLE_PROGRAM_DISCRETE_POINT_H
#define LITTLE_PROGRAM_DISCRETE_POINT_H


#include "helper.h"

// A node of the search lattice of one board: number of cells along its two motion axes
// (x along 'up', y along 'right'), counted from the start position of the board.
struct Discrete_point {
    Discrete_point ();
    Discrete_point (long x, long y);

    bool operator== (const Discrete_point& other) const;
    bool operator!= (const Discrete_point& other) const;

    long x;
    long y;
};


#endif //LITTLE_PROGRAM_DISCRETE_POINT_H
