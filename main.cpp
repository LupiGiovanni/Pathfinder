#include <algorithm>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <random>
#include <string>

#include "Asterism.h"
#include "Motion_planner.h"
#include "datasets.h"
#include "Simulation.h"
#include "Animation.h"

// Usage
//   Pathfinder                          the Cedric dataset, move after move, in the animation (as the original)
//   Pathfinder show FILE [INDEX]        the moves of a CSV dataset from INDEX on, in the animation
//   Pathfinder bench FILE [--sequence] [--random N [--seed S]] [--strategy no_pauses|pauses|prioritized] [--csv OUT]
//                                      every consecutive pair of the dataset, without animation: solved moves,
//                                      durations, planning times, independent simulation (collisions, distances)
//                                      --sequence: every move starts where the previous one arrived
//                                      --random N: N random pairs of asterisms of the dataset instead
//                                      --strategy: only that geometry (no direct motion, no backups), to test it

namespace {

bool load (const std::string& name, std::vector<Asterism>& dataset) {
    if ( name == "cedric" ) { dataset = cedric_dataset; return true; }
    if ( name == "cedric_extended" ) { dataset = cedric_dataset_extended; return true; }
    if ( !load_dataset(name, dataset) ) {
        std::cerr << "Cannot read " << name << "\n";
        return false;
    }
    return true;
}

int show (const std::vector<Asterism>& dataset, std::size_t from) {
    Motion_planner planner;
    Animation animator;
    for (std::size_t i = from; i + 1 < dataset.size(); i++) {
        Asterism start = dataset[i], destination = dataset[i + 1];
        const Trajectory trajectory = planner.plan(start, destination);
        char title[128];
        std::snprintf(title, sizeof(title), "Move %zu -> %zu   (%s, planned in %.1f ms)", i, i + 1,
                      trajectory.verified ? "solved" : "unsolved", planner.last_planning_time);
        animator.animate(trajectory, title);
    }
    return 0;
}

int bench (const std::vector<Asterism>& input, bool sequence, int random_pairs, unsigned seed, Motion_planner::Strategy strategy, const std::string& csv_name) {
    Motion_planner planner;
    planner.strategy = strategy;
    // random pairs: the dataset becomes start, destination, start, destination...
    std::vector<Asterism> dataset = input;
    if ( random_pairs > 0 ) {
        std::mt19937 rng (seed);
        std::uniform_int_distribution<std::size_t> pick (0, input.size() - 1);
        dataset.clear();
        for (int k = 0; k < random_pairs; k++) {
            const std::size_t a = pick(rng);
            std::size_t b = pick(rng);
            while ( b == a ) b = pick(rng);
            dataset.push_back(input[a]);
            dataset.push_back(input[b]);
        }
    }
    const std::size_t stride = random_pairs > 0 ? 2 : 1;
    Simulation simulation;
    std::ofstream csv;
    if ( !csv_name.empty() ) {
        csv.open(csv_name);
        csv << "move,solved,a_star,backup,cut_corners,duration_s,delay_max_s,planning_ms,min_distance_mm,collision,arrival_error_mm,speed_rule,note\n";
    }

    int below_guarantee = 0;
    int with_backup = 0, cut_corners = 0;
    int moves = 0, solved = 0, with_a_star = 0, with_delays = 0, collisions = 0, rule_broken = 0, not_reached = 0;
    double total_duration = 0., worst_distance = 1e300;
    std::vector<double> times;
    Asterism current;
    bool have_current = false;

    for (std::size_t i = 0; i + 1 < dataset.size(); i += stride) {
        Asterism start = dataset[i], destination = dataset[i + 1];
        Trajectory trajectory;
        if ( sequence && have_current && random_pairs == 0 ) {
            trajectory = planner.plan_from(current, destination);
        } else {
            trajectory = planner.plan(start, destination);
        }
        if ( !trajectory.verified && planner.last_planning_time == 0. )
            continue; // asterism not valid
        moves++;
        times.push_back(planner.last_planning_time);
        if ( planner.last_used_a_star ) with_a_star++;
        if ( planner.last_used_backup ) with_backup++;

        double max_delay = 0.;
        if ( trajectory.verified ) {
            solved++;
            current = trajectory.get_waypoints().back();
            have_current = true;
            total_duration += trajectory.duration();
            max_delay = *std::ranges::max_element(trajectory.get_delays());
            if ( max_delay > 0. ) with_delays++;
            cut_corners += trajectory.get_cut_corners();
            simulation.run(trajectory);
            if ( simulation.collision_detected ) collisions++;
            if ( !simulation.speed_rule_respected ) rule_broken++;
            if ( !simulation.destination_reached ) not_reached++;
            worst_distance = std::min(worst_distance, simulation.min_distance);
            // guaranteed distance of this move: 5 mm, less only where the stars themselves are closer
            Board_set board_set;
            const Safety safety = board_set.safety(trajectory.get_waypoints().front(), trajectory.get_waypoints().back());
            const double guarantee = std::min({ safety.pair[0], safety.pair[1], safety.pair[2] }) - safety.spacing;
            if ( simulation.min_distance < guarantee - 1e-6 ) below_guarantee++;
        } else {
            have_current = false; // the boards stay where they are: the next move starts again from the dataset
        }
        if ( csv.is_open() )
            csv << i << ',' << trajectory.verified << ',' << planner.last_used_a_star << ',' << planner.last_used_backup << ',' << trajectory.get_cut_corners() << ',' << trajectory.duration() << ','
                << max_delay << ',' << planner.last_planning_time << ',' << (trajectory.verified ? simulation.min_distance : 0.) << ','
                << (trajectory.verified && simulation.collision_detected) << ',' << (trajectory.verified ? simulation.distance_from_destination : 0.) << ','
                << (trajectory.verified && simulation.speed_rule_respected) << ",\"" << trajectory.note << "\"\n";
    }

    std::ranges::sort(times);
    auto percentile = [&](double q) { return times.empty() ? 0. : times[static_cast<std::size_t>(q * (times.size() - 1))]; };
    const double mean_time = times.empty() ? 0. : std::accumulate(times.begin(), times.end(), 0.) / times.size();

    std::printf("moves                   %d\n", moves);
    std::printf("solved                  %d   (unsolved %d)\n", solved, moves - solved);
    std::printf("A* used                 %d\n", with_a_star);
    std::printf("backup strategies used  %d\n", with_backup);
    std::printf("with start delays       %d\n", with_delays);
    std::printf("corners cut             %d\n", cut_corners);
    std::printf("mean duration           %.2f s\n", solved ? total_duration / solved : 0.);
    std::printf("planning time           mean %.2f ms, median %.2f ms, p99 %.1f ms, max %.1f ms\n",
                mean_time, percentile(0.5), percentile(0.99), times.empty() ? 0. : times.back());
    std::printf("simulation              collisions %d, speed rule broken %d, goal missed %d, below the guarantee %d, min distance %.2f mm\n",
                collisions, rule_broken, not_reached, below_guarantee, worst_distance);
    return 0;
}

} // namespace

int main (int argc, char** argv) {
    std::vector<Asterism> dataset;
    const std::string command = argc > 1 ? argv[1] : "";

    if ( command.empty() )
        return show(cedric_dataset, 0);

    if ( command == "show" && argc >= 3 ) {
        if ( !load(argv[2], dataset) ) return 1;
        return show(dataset, argc >= 4 ? std::stoul(argv[3]) : 0);
    }

    if ( command == "bench" && argc >= 3 ) {
        if ( !load(argv[2], dataset) ) return 1;
        bool sequence = false;
        int random_pairs = 0;
        unsigned seed = 1;
        Motion_planner::Strategy strategy = Motion_planner::Strategy::normal;
        std::string csv;
        for (int i = 3; i < argc; i++) {
            const std::string a = argv[i];
            const std::string next = i + 1 < argc ? argv[i + 1] : "";
            if ( a == "--sequence" ) sequence = true;
            else if ( a == "--csv" && !next.empty() ) { csv = next; i++; }
            else if ( a == "--random" && !next.empty() ) { random_pairs = std::stoi(next); i++; }
            else if ( a == "--seed" && !next.empty() ) { seed = static_cast<unsigned>(std::stoul(next)); i++; }
            else if ( a == "--strategy" && !next.empty() ) {
                i++;
                if ( next == "no_pauses" ) strategy = Motion_planner::Strategy::only_no_pauses;
                else if ( next == "pauses" ) strategy = Motion_planner::Strategy::only_pauses;
                else if ( next == "prioritized" ) strategy = Motion_planner::Strategy::only_prioritized;
                else { std::cerr << "unknown strategy " << next << "\n"; return 1; }
            }
        }
        return bench(dataset, sequence, random_pairs, seed, strategy, csv);
    }

    std::cerr << "usage: Pathfinder | Pathfinder show FILE [INDEX] | Pathfinder bench FILE [--sequence] [--random N] [--seed S] [--strategy no_pauses|pauses|prioritized] [--csv OUT]\n";
    return 1;
}
