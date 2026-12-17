// Automatic tests. Run: ./build/Pathfinder_tests  (exit code 0 = every check passed)

#include <chrono>
#include <cstdio>
#include <random>
#include <string>

#include "Motion_planner.h"
#include "Simulation.h"
#include "datasets.h"

#ifndef PATHFINDER_DATA_DIR
#define PATHFINDER_DATA_DIR "data"
#endif

namespace {

long checks = 0, failures = 0;

void check (bool condition, const std::string& what) {
    checks++;
    if ( !condition ) {
        failures++;
        if ( failures <= 30 )
            std::printf("  FAILED: %s\n", what.c_str());
    }
}

void group (const char* name) { std::printf("%s\n", name); }

Polygon square (double x, double y, double side) {
    Polygon p;
    p.push_back(Point(x, y));
    p.push_back(Point(x + side, y));
    p.push_back(Point(x + side, y + side));
    p.push_back(Point(x, y + side));
    return p;
}

std::vector<Asterism> load (const char* name) {
    std::vector<Asterism> d;
    load_dataset(std::string(PATHFINDER_DATA_DIR) + "/" + name, d);
    return d;
}

// Every check on a planned move that the independent simulation can make
void check_trajectory (const Trajectory& t, const std::string& what) {
    Simulation sim;
    sim.run(t);
    Board_set bs;
    const Safety safety = bs.safety(t.get_waypoints().front(), t.get_waypoints().back());
    const double guarantee = std::min({ safety.pair[0], safety.pair[1], safety.pair[2] }) - safety.spacing;
    check(!sim.collision_detected, what + ": no collision");
    check(sim.speed_rule_respected, what + ": speed rule");
    check(sim.destination_reached && sim.distance_from_destination < 1e-6, what + ": exact arrival");
    check(sim.min_distance >= guarantee - 1e-6, what + ": guaranteed distance");
    check(t.is_valid(safety), what + ": valid in time");
    // the speed modulus is the cruise speed between the ramps, corners included
    const double v = BOARDS_CRUISE_VELOCITY, ramp = v / BOARDS_ACCELERATION + BOARDS_ACCELERATION / BOARDS_JERK; // S ramp
    for (int b = 0; b < 3; b++) {
        const double t0 = t.get_delays()[b], t1 = t.arrival(b);
        if ( t.length(b) < v * ramp + 1. ) continue; // too short to reach the cruise speed
        bool constant = true, never_stops = true;
        for (double s = t0 + ramp + 0.01; s < t1 - ramp - 0.01; s += 0.25) {
            const double h = 0.01;
            const double measured = distance(t.position(s + h).p[b], t.position(s - h).p[b]) / (2. * h);
            if ( std::abs(measured - v) > 0.01 ) constant = false;
            if ( t.speed(s)[b] < v - 1e-9 ) never_stops = false;
        }
        check(constant && never_stops, what + ": constant speed modulus of board " + std::to_string(b));
    }
}

} // namespace

int main () {
    const auto t_start = std::chrono::steady_clock::now();

    // --------------------------------------------------------------------------------------------------
    group("1. geometry");
    check(std::abs(polygon_distance(square(0, 0, 1), square(4, 0, 1)) - 3.) < 1e-12, "distance of two squares");
    check(std::abs(polygon_distance(square(0, 0, 1), square(4, 5, 1)) - 5.) < 1e-12, "diagonal distance of two squares");
    check(polygon_distance(square(0, 0, 2), square(1, 1, 2)) == 0., "overlapping squares");
    check(polygon_distance(square(0, 0, 10), square(4, 4, 1)) == 0., "square inside another");
    check(polygon_distance(square(0, 0, 1), square(1, 0, 1)) == 0., "touching squares");
    check(square(0, 0, 1).contains(Point(0.5, 0.5)) && square(0, 0, 1).contains(Point(1., 0.3)), "point inside / on the border");
    check(!square(0, 0, 1).contains(Point(1.1, 0.5)), "point outside");
    check(segment_distance(Point(0, 0), Point(2, 2), Point(0, 2), Point(2, 0)) == 0., "crossing segments");
    check(std::abs(segment_distance(Point(0, 0), Point(1, 0), Point(0, 1), Point(1, 1)) - 1.) < 1e-12, "parallel segments");
    {   // polygon_distance against a brute force on the real profiles at random positions
        std::mt19937 rng (7);
        std::uniform_real_distribution<double> u (-1., 1.);
        Board_set bs;
        int compared = 0, wrong = 0;
        for (int k = 0; k < 8000; k++) {
            Asterism a;
            for (int b = 0; b < 3; b++) a.p[b] = Point(200. * u(rng), 200. * u(rng));
            if ( !bs.is_destination_in_range(a) ) continue;
            bs.teleport(a);
            const double d = bs.calculate_pair_distance(0, 1);
            const bool buffered = bs.detect_collision(true, {true, true, false});
            const bool real = bs.detect_collision(false, {true, true, false});
            compared++;
            if ( buffered != (d <= 2. * BOARD_PROFILE_BUFFER_WIDTH) || real != (d <= 0.) ) wrong++;
        }
        check(compared > 1000 && wrong == 0, "detect_collision agrees with the distances (" + std::to_string(compared) + " configurations)");
    }

    // --------------------------------------------------------------------------------------------------
    group("2. instrument");
    {
        Board_set bs;
        const Asterism home = bs.get_position();
        check(bs.is_destination_in_range(home), "home in range");
        check(!bs.detect_collision(false), "no collision at home");
        for (int b = 0; b < 3; b++) {
            check(std::abs(bs.axis_up(b).length() - 1.) < 1e-12 && std::abs(bs.axis_right(b).length() - 1.) < 1e-12, "unit axes");
            check(std::abs(dot(bs.axis_up(b), bs.axis_right(b))) < 1e-12, "orthogonal axes");
            // the axes are parallel to the sides of the range: the lattice steps stay inside it
            check(bs.is_point_in_pom_range(b, home.p[b] + bs.axis_up(b) * 30.) || bs.is_point_in_pom_range(b, home.p[b] - bs.axis_up(b) * 30.), "range along the axes");
        }
    }

    // --------------------------------------------------------------------------------------------------
    group("3. motion profile and clothoids");
    {
        Board_set bs;
        const Asterism home = bs.get_position();
        Asterism goal = home;
        goal.p[0] = home.p[0] + bs.axis_up(0) * 100.;
        const Trajectory line ({home, goal});
        const double v = BOARDS_CRUISE_VELOCITY, a = BOARDS_ACCELERATION;
        const double j = BOARDS_JERK;
        check(std::abs(line.duration() - (100. / v + v / a + a / j)) < 1e-9, "duration of a straight run = L/v + v/a + a/j (S ramps)");
        // acceleration and jerk along the S ramps stay below the maximum, on a long run and on short ones
        for (double L : {100., 1.2, 0.3}) {
            Asterism end = home;
            end.p[0] = home.p[0] + bs.axis_up(0) * L;
            const Trajectory run ({home, end});
            const double dt = 1e-3;
            double max_acc = 0., max_jerk = 0., previous_acc = 0.;
            for (double s = 0.; s <= run.duration() + dt; s += dt) {
                const double acc = (run.speed(s + dt)[0] - run.speed(s)[0]) / dt;
                max_acc = std::max(max_acc, std::abs(acc));
                if ( s > 0. ) max_jerk = std::max(max_jerk, std::abs(acc - previous_acc) / dt);
                previous_acc = acc;
            }
            check(max_acc <= a * 1.01, "S ramp, run of " + std::to_string(L) + " mm: acceleration <= a (" + std::to_string(max_acc) + ")");
            check(max_jerk <= j * 1.05, "S ramp, run of " + std::to_string(L) + " mm: jerk <= j (" + std::to_string(max_jerk) + ")");
            check(distance(run.position(run.duration()).p[0], end.p[0]) < 1e-9, "S ramp, run of " + std::to_string(L) + " mm: exact arrival");
        }
        check(std::abs(line.speed(line.duration() / 2.)[0] - v) < 1e-12, "cruise speed 4 mm/s");
        check(line.speed(line.duration() / 2.)[1] == 0., "a board that does not move has speed 0");
        check(distance(line.position(line.duration()).p[0], goal.p[0]) < 1e-9, "exact arrival");
        Trajectory delayed ({home, goal}, {10., 0., 0.});
        check(std::abs(delayed.duration() - line.duration() - 10.) < 1e-9 && delayed.speed(5.)[0] == 0., "start delay");

        // a 90 degree corner: clothoid - arc - clothoid
        Asterism corner = goal;
        corner.p[0] = goal.p[0] + bs.axis_right(0) * 100.;
        const Trajectory turn ({home, goal, corner});
        const auto& track = turn.get_track(0);
        check(track.size() > 20, "the corner is sampled");
        check(turn.length(0) < 200. && turn.length(0) > 190., "the rounded corner is a bit shorter than the sharp one");
        double max_curvature = 0., max_turn = 0., max_sharpness = 0., previous_k = 0.;
        for (std::size_t k = 1; k + 1 < track.size(); k++) {
            const Vector d1 = track[k] - track[k - 1], d2 = track[k + 1] - track[k];
            if ( d1.length() < 1e-9 || d2.length() < 1e-9 ) continue;
            const double angle = std::abs(std::atan2(cross(d1, d2), dot(d1, d2)));
            const double ds = (d1.length() + d2.length()) / 2.;
            const double kappa = angle / ds;
            max_turn = std::max(max_turn, angle);
            if ( ds < 1. ) {
                max_curvature = std::max(max_curvature, kappa);
                max_sharpness = std::max(max_sharpness, std::abs(kappa - previous_k) / ds);
                previous_k = kappa;
            }
        }
        check(max_turn < 0.05, "the direction never jumps (largest turn between samples " + std::to_string(max_turn) + " rad)");
        check(max_curvature * v * v <= CORNER_ACCELERATION * 1.02, "centripetal acceleration <= CORNER_ACCELERATION (" + std::to_string(max_curvature * v * v) + ")");
        check(max_sharpness * v * v * v <= CORNER_JERK * 1.3, "jerk on the clothoids <= CORNER_JERK (" + std::to_string(max_sharpness * v * v * v) + ")");
        check(distance(turn.position(turn.duration()).p[0], corner.p[0]) < 1e-9, "exact arrival after a corner");
        check(turn.get_cut_corners() == 0, "a 90 degree corner is rounded, not cut");
        // a U-turn is too sharp for the rule: the corner is cut
        Asterism back = goal;
        back.p[0] = home.p[0] + bs.axis_right(0) * 2.;
        const Trajectory u_turn ({home, goal, back});
        check(u_turn.get_cut_corners() == 1, "a corner sharper than 170 degrees is cut");
    }

    // --------------------------------------------------------------------------------------------------
    group("4. verification in time and start delays");
    {
        // two boards that cross each other's place cannot be safe without delays... or at all
        Board_set bs;
        const Asterism home = bs.get_position();
        const Safety standard { {20., 20., 20.}, {-1., -1., -1.}, 15. };
        check(Trajectory({home, home}).is_valid(standard), "boards at home are safe");
        // board 0 down to the centre and board 1 up to the centre: they meet
        Asterism meet = home;
        meet.p[0] = Point(0., -40.);
        meet.p[1] = Point(-60., 20.);
        if ( bs.is_destination_in_range(meet) ) {
            bs.teleport(meet);
            const bool overlap = bs.detect_collision(false);
            check(!overlap || !Trajectory({home, meet}).is_valid(standard), "a motion through an overlap is rejected");
        }
        // a move that needs start delays (from the hard mode dataset): the delays make it safe
        const auto hard = load("hard_mode_r200.csv");
        Motion_planner planner;
        int needing = 0, found = 0;
        for (std::size_t i = 0; i + 1 < hard.size() && needing < 40; i++) {
            Asterism s = hard[i], d = hard[i + 1];
            if ( !bs.align(s, d) ) continue;
            const Safety safety = bs.safety(s, d);
            Trajectory direct ({s, d});
            if ( direct.is_valid(safety) ) continue;
            needing++;
            if ( direct.find_delays(safety) ) {
                found++;
                check(direct.is_valid(safety), "the delays found are safe");
                check(*std::ranges::min_element(direct.get_delays()) == 0., "one board leaves at t = 0");
            }
        }
        check(needing == 40 && found > 0, "some direct motions are saved by start delays (" + std::to_string(found) + " of 40)");
    }

    // --------------------------------------------------------------------------------------------------
    group("5. assignments");
    {
        const auto ext = load("cedric_extended.csv");
        Board_set bs;
        for (std::size_t i = 0; i < ext.size(); i += 37) {
            const auto list = bs.list_alignments(ext[i]);
            double previous = -1.;
            for (const auto& a : list) {
                Board_set t;
                check(t.is_destination_in_range(a), "assignment in range");
                t.teleport(a);
                check(!t.detect_collision(false), "assignment without overlapping profiles");
                double longest = 0.;
                for (int b = 0; b < 3; b++) longest = std::max(longest, distance(bs.get_position().p[b], a.p[b]));
                check(longest >= previous - 1e-9, "assignments sorted by the longest travel");
                previous = longest;
            }
        }
        Asterism outside (900., 900., 900., 900., 900., 900.);
        Asterism home = bs.get_position();
        Motion_planner planner;
        const Trajectory none = planner.plan(home, outside);
        check(!none.verified && none.get_waypoints().empty(), "an unreachable destination is not executed");
    }

    // --------------------------------------------------------------------------------------------------
    group("6. A* without pauses: the lattice path is the constant speed motion");
    const auto hard = load("hard_mode_r200.csv");
    {
        Board_set bs;
        A_star astar;
        int tested = 0;
        const double step = SEARCH_GRID_SIZE / BOARDS_CRUISE_VELOCITY;
        for (std::size_t i = 0; i + 1 < hard.size() && tested < 80; i += 7) {
            Asterism s = hard[i], d = hard[i + 1];
            if ( !bs.align(s, d) ) continue;
            const Safety safety = bs.safety(s, d);
            if ( Trajectory({s, d}).is_valid(safety) ) continue; // the direct motion is enough
            std::vector<Asterism> path;
            std::array<double, 3> delays {};
            if ( !astar.search(s, d, safety, path, delays) ) continue;
            tested++;
            for (int b = 0; b < 3; b++) {
                check(std::abs(delays[b] / step - std::round(delays[b] / step)) < 1e-9, "delays are multiples of 7.5 s");
                check(distance(path.back().p[b], d.p[b]) < 1e-9, "the path ends on the exact star");
                bool left = false, arrived = false, ok = true;
                Vector last;
                for (std::size_t k = 1; k < path.size(); k++) {
                    const Vector move = path[k].p[b] - path[k - 1].p[b];
                    const double L = move.length();
                    if ( L < 1e-9 ) { if ( left && !arrived ) ok = false; continue; }        // a stop after leaving
                    if ( arrived ) ok = false;                                                  // moving after arriving
                    if ( L > SEARCH_GRID_SIZE + 1e-9 ) ok = false;
                    if ( left && dot(move, last) < -1e-9 ) ok = false;                          // a reversal
                    if ( std::abs(L - SEARCH_GRID_SIZE) > 1e-6 ) arrived = true;                // the finishing step
                    if ( distance(path[k].p[b], d.p[b]) < 1e-9 ) arrived = true;
                    left = true;
                    last = move;
                }
                check(ok, "board " + std::to_string(b) + ": no stop, no reversal, one finishing step (move " + std::to_string(i) + ")");
            }
        }
        check(tested >= 40, "enough moves need A* (" + std::to_string(tested) + ")");
    }

    // --------------------------------------------------------------------------------------------------
    group("7. the A* alone (no direct motion) on the moves that need a search");
    {
        Motion_planner planner;
        planner.strategy = Motion_planner::Strategy::only_a_star;
        int tried = 0, solved = 0;
        for (std::size_t i = 3; i + 1 < hard.size() && tried < 150; i += 11) {
            Asterism s = hard[i], d = hard[i + 1];
            const Trajectory t = planner.plan(s, d);
            if ( t.get_waypoints().empty() && !t.verified && t.note == "start or destination not valid" ) continue;
            tried++;
            if ( !t.verified ) continue;
            solved++;
            check_trajectory(t, "A* alone, move " + std::to_string(i));
        }
        std::printf("   A* alone                 %d / %d solved\n", solved, tried);
        check(solved >= tried * 9 / 10, "the A* solves at least 90% alone");
    }

    // --------------------------------------------------------------------------------------------------
    group("8. full planner on random pairs, sequences and the time guard");
    {
        Motion_planner planner;
        std::mt19937 rng (2026);
        double worst_time = 0.;
        int unsolved = 0, moves = 0;
        auto run = [&](const std::vector<Asterism>& data, int count, const char* name) {
            std::uniform_int_distribution<std::size_t> pick (0, data.size() - 1);
            for (int k = 0; k < count; k++) {
                Asterism s = data[pick(rng)], d = data[pick(rng)];
                const Trajectory t = planner.plan(s, d);
                if ( t.note == "start or destination not valid" ) continue;
                moves++;
                worst_time = std::max(worst_time, planner.last_planning_time);
                if ( !t.verified ) { unsolved++; continue; }
                check_trajectory(t, std::string(name) + " random pair " + std::to_string(k));
            }
        };
        run(hard, 1000, "hard");
        run(load("cedric_extended.csv"), 1000, "extended");
        // sequence: every move starts where the previous one arrived
        const auto cedric = load("cedric.csv");
        Asterism current = cedric[0], first = cedric[1];
        Trajectory t = planner.plan(current, first);
        for (std::size_t i = 2; i < cedric.size() && t.verified; i++) {
            Asterism d = cedric[i];
            const Asterism previous_end = t.get_waypoints().back();
            t = planner.plan_from(previous_end, d);
            moves++;
            worst_time = std::max(worst_time, planner.last_planning_time);
            if ( !t.verified ) { unsolved++; break; }
            check(t.get_waypoints().front() == previous_end, "a move of the sequence starts where the previous one arrived");
            check_trajectory(t, "cedric sequence " + std::to_string(i));
        }
        std::printf("   %d moves, %d unsolved, slowest planning %.1f ms\n", moves, unsolved, worst_time);
        check(unsolved == 0, "every random pair and the whole Cedric sequence are solved");
        check(worst_time < MOVE_TIME_LIMIT + 30., "time guard: every move planned in about 300 ms at most");
    }

    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    std::printf("\n%ld checks, %ld failed (%.1f s)\n", checks, failures, seconds);
    return failures == 0 ? 0 : 1;
}
