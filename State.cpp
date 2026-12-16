//
// Created by gionimbus on 7/13/26.
//

#include <iostream>
#include <limits>
#include "State.h"

State::State(): p { Discrete_point(0, 0), Discrete_point(0, 0), Discrete_point(0, 0) },
    phase { Phase::waiting, Phase::waiting, Phase::waiting }, direction { 0, 0, 0 }, time(0),
    g( std::numeric_limits<long>::max() ), f( std::numeric_limits<long>::max() ) {}

State::State (const std::array<Discrete_point, 3>& points): p(points),
    phase { Phase::waiting, Phase::waiting, Phase::waiting }, direction { 0, 0, 0 }, time(0),
    g( std::numeric_limits<long>::max() ), f( std::numeric_limits<long>::max() ) {}

void State::print () const {
    const char* names[3] = {"waiting", "moving", "arrived"};
    std::cout << "("
              << p[0].x << ", " << p[0].y << ", " << names[static_cast<int>(phase[0])] << "), ("
              << p[1].x << ", " << p[1].y << ", " << names[static_cast<int>(phase[1])] << "), ("
              << p[2].x << ", " << p[2].y << ", " << names[static_cast<int>(phase[2])] << "), g: " << g << ", f: " << f
              << "\n";
}
