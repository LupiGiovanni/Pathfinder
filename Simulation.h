//
// Created by gionimbus on 7/17/26.
//

#ifndef PATHFINDER_SIMULATION_H
#define PATHFINDER_SIMULATION_H


#include "Trajectory.h"

// Independent replay of a trajectory with a fixed time step on the real profiles
struct Simulation {
        Asterism start;
        bool start_valid;

        Asterism destination;
        bool destination_valid;
        bool destination_reached;
        double distance_from_destination;

        bool collision_detected;
        bool fov_small_vignette_detected;
        bool fov_large_vignette_detected;
        double min_distance;        // smallest distance between two profiles during the motion (mm)
        bool speed_rule_respected;  // no board faster than the cruise speed, no stop before the arrival

        double duration; // s
        int iterations;

        Simulation ();
        void reset_fields ();
        void run (const Trajectory& trajectory);
        void print_results () const;
};


#endif //PATHFINDER_SIMULATION_H
