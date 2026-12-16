//
// Created by gionimbus on 7/13/26.
//

#ifndef PATHFINDER_DISCRETE_POINT_H
#define PATHFINDER_DISCRETE_POINT_H


// A node of the search lattice of one board: number of cells along its two motion axes
// ('up' and 'right'), counted from the start position of the board. The start is always a node.
struct Discrete_point {
    Discrete_point ();
    Discrete_point (long x, long y);

    bool operator== (const Discrete_point& other) const;
    bool operator!= (const Discrete_point& other) const;

    long x; // cells along the 'up' axis
    long y; // cells along the 'right' axis
};


#endif //PATHFINDER_DISCRETE_POINT_H
