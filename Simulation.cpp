//
// Created by gionimbus on 7/17/26.
//

#include "Simulation.h"
#include "Board_set.h"

Simulation::Simulation () {
    reset_fields();
}

void Simulation::reset_fields () {
    Asterism zero;
    start = zero;
    start_valid = false;
    destination = zero;
    destination_valid = false;
    destination_reached = false;
    distance_from_destination = std::numeric_limits<double>::infinity();
    collision_detected = false;
    fov_small_vignette_detected = false;
    fov_large_vignette_detected = false;
    min_distance = std::numeric_limits<double>::infinity();
    speed_rule_respected = true;
    duration = 0.;
    iterations = 0;
}

void Simulation::run (const Trajectory& trajectory) {
    reset_fields();

    const auto& path = trajectory.get_waypoints();
    if ( path.empty() ) {
        std::cerr << "Warning: attempted to execute Simulation::run but the trajectory is empty" << std::endl;
        return;
    }

    start = path.front();
    destination = path.back();
    start_valid = start.is_valid();
    destination_valid = destination.is_valid();

    Board_set bs;
    Asterism previous = trajectory.position(0.);
    const int steps = static_cast<int>(std::ceil(trajectory.duration() / SIMULATION_TIME_STEP));

    for (int k = 0; k <= steps; k++) {
        const double t = std::min(k * SIMULATION_TIME_STEP, trajectory.duration());
        const Asterism now = trajectory.position(t);
        bs.teleport(now);

        for (const auto& pair : PAIRS)
            min_distance = std::min(min_distance, bs.calculate_pair_distance(pair[0], pair[1]));
        if ( bs.detect_collision(false) )
            collision_detected = true;
        if ( bs.detect_vignette_fov_small(false) )
            fov_small_vignette_detected = true;
        if ( bs.detect_vignette_fov_large(false) )
            fov_large_vignette_detected = true;

        // the rule: never faster than the cruise speed; once it has left, a board moves until it arrives
        for (int b = 0; b < 3 && k > 0; b++) {
            const double travelled = distance(previous.p[b], now.p[b]);
            if ( travelled > BOARDS_CRUISE_VELOCITY * SIMULATION_TIME_STEP + 1e-6 )
                speed_rule_respected = false;
            const bool between = t > trajectory.get_delays()[b] + 1e-9 && t < trajectory.arrival(b) - 1e-9;
            if ( between && travelled < 1e-12 )
                speed_rule_respected = false;
        }
        previous = now;
        iterations = k;
    }

    duration = trajectory.duration();
    distance_from_destination = bs.calculate_distance(destination);
    destination_reached = bs.is_destination_reached(destination);

    if ( collision_detected ) {
        std::cerr << "---------------------------------------------------------------------\n";
        std::cerr << "Warning: collision detected in running simulation from start asterism\n\n";
        start.print(true);
        std::cerr << "\nto destination asterism\n\n";
        destination.print(true);
        std::cerr << "---------------------------------------------------------------------\n";
    }
}

void Simulation::print_results () const {
    std::cout << "\n---------------------------------------------------------------------------------------------------------\n";

    std::cout << "> Start asterism\t\t\t";
    start.print();
    std::cout << "> Start valid\t\t\t\t" << (start_valid? "true\n":"false\n");
    std::cout << "> Destination asterism\t\t";
    destination.print();
    std::cout << "> Destination valid\t\t\t" << (destination_valid? "true\n\n":"false\n\n");

    std::cout << "> Boards cruise velocity\t" << BOARDS_CRUISE_VELOCITY << " mm/s\n";
    std::cout << "> Movement duration\t\t\t" << duration << " s\n";
    std::cout << "> Simulation iterations\t\t" << iterations << "\n";
    std::cout << "> Simulation time step\t\t" << SIMULATION_TIME_STEP << " s\n";
    std::cout << "> Destination reached\t\t" << (destination_reached? "true\n":"false\n");
    std::cout << "> Distance from dest\t\t" << distance_from_destination << " mm\n";
    std::cout << "> Collision detected\t\t" << (collision_detected? "true\n":"false\n");
    std::cout << "> Min distance\t\t\t\t" << min_distance << " mm\n";
    std::cout << "> Speed rule respected\t\t" << (speed_rule_respected? "true\n":"false\n");
    std::cout << "> FoV small vignetting\t\t" << (fov_small_vignette_detected? "true\n":"false\n");
    std::cout << "> FoV large vignetting\t\t" << (fov_large_vignette_detected? "true\n":"false\n");

    std::cout << "---------------------------------------------------------------------------------------------------------\n\n";
}
