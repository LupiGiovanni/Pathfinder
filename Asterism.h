//
// Created by gionimbus on 7/13/26.
//

#ifndef PATHFINDER_ASTERISM_H
#define PATHFINDER_ASTERISM_H

#include <array>
#include "helper.h"

struct Asterism {
    Asterism ();
    explicit Asterism (const std::array<Point, 3>& points);
    Asterism (double p0_x, double p1_x, double p2_x, double p0_y, double p1_y, double p2_y);
    bool is_valid () const;
    void print (bool error_stream = false) const;

    bool operator== (const Asterism& other) const { return p == other.p; }

    std::array<Point, 3> p;
};


#endif //PATHFINDER_ASTERISM_H
