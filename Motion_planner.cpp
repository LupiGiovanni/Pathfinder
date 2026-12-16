//
// PathfinderOO: the whole planning of one move.
//

#include <chrono>
#include "Motion_planner.h"

Trajectory Motion_planner::plan (Asterism& start, Asterism& destination) {
    Board_set temporary;
    if ( !temporary.align(start, destination) ) {
        Trajectory none;
        none.note = "start or destination not valid";
        return none;
    }
    return plan_from(start, destination);
}

Trajectory Motion_planner::plan_from (const Asterism& aligned_start, Asterism& destination) {
    move_start = std::chrono::steady_clock::now();
    last_used_a_star = false;
    last_used_backup = false;

    board_set.teleport(aligned_start);
    const std::vector<Asterism> alignments = board_set.list_alignments(destination);

    Trajectory result;
    result.note = alignments.empty() ? "destination not valid" : "unsolved: no safe timing at constant speed (start delays only)";
    for (const auto& goal : alignments) {
        bool solved = false;
        Trajectory t = plan_aligned(aligned_start, goal, solved);
        if ( solved ) {
            destination = goal;
            result = t;
            break;
        }
    }

    last_planning_time = elapsed();
    return result;
}

Trajectory Motion_planner::plan_aligned (const Asterism& start, const Asterism& goal, bool& solved) {
    const Safety safety = board_set.safety(start, goal);
    std::vector<Trajectory> candidates;

    // 2. direct motion
    if ( strategy == Strategy::normal ) {
        Trajectory direct ({start, goal});
        if ( direct.find_delays(safety, {}, time_left()) ) {
            direct.note = "direct";
            const auto& d = direct.get_delays();
            if ( d[0] == 0. && d[1] == 0. && d[2] == 0. ) { // nothing can be faster
                solved = true;
                return direct;
            }
            candidates.push_back(direct);
        }
    }

    // 3-5. lattice geometries: the A* without pauses; if nothing is safe, the backup strategies
    struct Geometry { A_star::Mode mode; Strategy forced; const char* name; };
    const Geometry geometries[] = {
        { A_star::Mode::no_pauses,   Strategy::only_no_pauses,   "A*" },
        { A_star::Mode::prioritized, Strategy::only_prioritized, "backup 1: prioritised space-time planner" },
        { A_star::Mode::pauses,      Strategy::only_pauses,      "backup 2: A* with pauses (executed without pauses)" },
    };
    for (const auto& geometry : geometries) {
        if ( strategy != Strategy::normal && strategy != geometry.forced )
            continue;
        const bool backup = geometry.mode != A_star::Mode::no_pauses;
        if ( backup && strategy == Strategy::normal && !candidates.empty() )
            break; // the backups are used only when nothing else is safe

        // time guard: the backups use what is left of the time of the move
        double time_limit = SEARCH_TIME_LIMIT;
        if ( backup && strategy == Strategy::normal ) {
            time_limit = MOVE_TIME_LIMIT - 20. - elapsed();
            if ( time_limit < 5. )
                break;
        }
        add_lattice_candidates(start, goal, safety, geometry.mode, time_limit, geometry.name, candidates);
        if ( backup && !candidates.empty() )
            last_used_backup = true;
    }

    solved = !candidates.empty();
    if ( !solved )
        return Trajectory();
    return *std::ranges::min_element(candidates, {}, [](const Trajectory& t) { return t.duration(); });
}

void Motion_planner::add_lattice_candidates (const Asterism& start, const Asterism& goal, const Safety& safety, A_star::Mode mode,
                                             double time_limit, const std::string& name, std::vector<Trajectory>& candidates) {
    std::vector<Asterism> path;
    std::array<double, 3> delays {};
    if ( !astar.search(start, goal, safety, path, delays, mode, time_limit) )
        return;
    last_used_a_star = true;

    // timing of the raw lattice path, the delays of the search first (exact for the A* without pauses)
    Trajectory raw (path);
    const bool raw_ok = raw.find_delays(safety, {delays}, time_left());
    if ( raw_ok ) {
        raw.note = name;
        candidates.push_back(raw);
    }
    // smoothing with the delays that work for the raw path, then timing of the smoothed path
    const std::array<double, 3> base = raw_ok ? raw.get_delays() : delays;
    Trajectory smoothed ( smooth(path, base, safety) );
    if ( smoothed.find_delays(safety, {base, delays}, time_left()) ) {
        smoothed.note = name + " + smoothing";
        candidates.push_back(smoothed);
    }
}

// Straight shortcuts from waypoint i to the farthest waypoint j for which the real motion (constant speed,
// same start delays) is still safe and not slower. A straight segment is never longer than the steps it
// replaces, for every board; the waypoints are not synchronised any more, so the check is done in time.
std::vector<Asterism> Motion_planner::smooth (const std::vector<Asterism>& path, const std::array<double, 3>& delays, const Safety& safety) {
    std::vector<Asterism> current = path;
    double current_duration = Trajectory(current, delays).duration();

    // time guard: the smoothing stops early, keeping what it has done (the timing still has to run)
    for (std::size_t i = 0; i + 2 < current.size() && elapsed() < MOVE_TIME_LIMIT - 40.; i++) {
        for (std::size_t j = current.size() - 1; j > i + 1; j--) {
            std::vector<Asterism> candidate (current.begin(), current.begin() + i + 1);
            candidate.insert(candidate.end(), current.begin() + j, current.end());

            const Trajectory t (candidate, delays);
            if ( t.duration() <= current_duration + 1e-9 && t.is_valid(safety) ) {
                current = candidate;
                current_duration = t.duration();
                break;
            }
        }
    }
    return current;
}

double Motion_planner::elapsed () const {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - move_start).count();
}

double Motion_planner::time_left () const {
    // the forced strategies (tests) have no time guard on the timing
    return strategy == Strategy::normal ? std::max(5., MOVE_TIME_LIMIT - 10. - elapsed()) : 1e9;
}
