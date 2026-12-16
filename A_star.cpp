//
// Created by gionimbus on 7/13/26.
//

#include <algorithm>
#include <cmath>
#include <queue>
#include "A_star.h"

namespace {

constexpr int DIRECTIONS_COUNT = 5;                           // stay, up, down, right, left
constexpr int DIRECTION_UP[DIRECTIONS_COUNT]    = {0, 1, -1, 0,  0};
constexpr int DIRECTION_RIGHT[DIRECTIONS_COUNT] = {0, 0,  0, 1, -1};
constexpr int REVERSE[DIRECTIONS_COUNT]         = {0, 2,  1, 4,  3};

constexpr long STEP_COST = 1000;        // one step of the search (all the moving boards in parallel)
constexpr long MOVING_BOARD_COST = 1;   // tiny penalty per moving board: no useless motion
constexpr long ARRIVED_KEY = 10000;     // sub-step coordinate of a board on its exact goal (outside the lattice)
constexpr int MAX_SUBSTEPS = 64;
constexpr long MAX_EXPANSIONS = 3000000;

std::uint64_t encode (long v) { return static_cast<std::uint64_t>(v + 16384) & 0x7FFF; }

} // namespace

// ---- Public search: Independence Detection (or prioritised planning) under a time guard -----------------

bool A_star::search (const Asterism& start_asterism, const Asterism& goal_asterism, const Safety& move_safety,
                     std::vector<Asterism>& path, std::array<double, 3>& delays, Mode mode, double time_limit) {
    start = start_asterism;
    goal = goal_asterism;
    safety = move_safety;
    allow_pauses = mode == Mode::pauses;
    prioritized = mode == Mode::prioritized;
    substeps = std::clamp(static_cast<int>(std::ceil(SEARCH_GRID_SIZE / safety.spacing - 1e-9)), 1, MAX_SUBSTEPS);
    pair_cache.clear();
    fov_cache.clear();
    range_cache.clear();
    for (int b = 0; b < 3; b++) {
        const Vector d = goal.p[b] - start.p[b];
        goal_up[b] = dot(d, board_set.axis_up(b)) / SEARCH_GRID_SIZE;
        goal_right[b] = dot(d, board_set.axis_right(b)) / SEARCH_GRID_SIZE;
    }
    const auto end_time = std::chrono::steady_clock::now() + std::chrono::microseconds(static_cast<long>(time_limit * 1000.));

    std::vector<State> merged;
    if ( prioritized ) {
        weight = HEURISTIC_WEIGHT;
        timed_out = false;
        deadline = end_time;
        if ( !search_prioritized(merged) )
            return false;
        make_path(merged, path, delays);
        return true;
    }

    // Heavier weights if the time runs out; the last attempt searches the three boards together
    struct Attempt { double weight; double time_share; bool joint; };
    const Attempt attempts[] = { {HEURISTIC_WEIGHT, 0.45, false}, {3., 0.6, false}, {8., 0.8, false}, {20., 1., true} };

    for (const auto& attempt : attempts) {
        const auto now = std::chrono::steady_clock::now();
        if ( now >= end_time )
            return false;
        weight = attempt.weight;
        timed_out = false;
        deadline = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>((end_time - now) * attempt.time_share);

        if ( search_independent(merged, attempt.joint) ) {
            make_path(merged, path, delays);
            return true;
        }
        if ( !timed_out )
            return false; // a real "no path": a heavier weight will not help
    }
    return false;
}

void A_star::make_path (const std::vector<State>& merged, std::vector<Asterism>& path, std::array<double, 3>& delays) const {
    const double step_time = SEARCH_GRID_SIZE / BOARDS_CRUISE_VELOCITY;
    path.clear();
    for (const auto& s : merged)
        path.push_back(Asterism(std::array<Point, 3>{ get_position(s, 0), get_position(s, 1), get_position(s, 2) }));
    for (int b = 0; b < 3; b++) {
        delays[b] = 0.;
        for (std::size_t t = 0; t + 1 < merged.size(); t++)
            if ( get_actions(merged[t], merged[t + 1])[b] != STAY ) { delays[b] = t * step_time; break; }
    }
}

bool A_star::search_independent (std::vector<State>& merged, bool joint) {
    // ---- Phase 1: every group searched alone ({0} {1} {2}, or all together) ----
    std::vector<std::vector<int>> groups = joint ? std::vector<std::vector<int>>{{0, 1, 2}}
                                                 : std::vector<std::vector<int>>{{0}, {1}, {2}};
    std::vector<std::vector<State>> plans;
    auto mask_of = [](const std::vector<int>& g) { std::array<bool, 3> m {false, false, false}; for (int b : g) m[b] = true; return m; };

    for (const auto& g : groups) {
        plans.push_back(search(mask_of(g)));
        if ( plans.back().empty() ) {
            if ( timed_out || groups.size() == 1 )
                return false;
            groups = {{0, 1, 2}};  // a board cannot make it alone: try them together
            plans = { search({true, true, true}) };
            if ( plans.front().empty() )
                return false;
            break;
        }
    }

    // ---- Phase 2: merge the groups in time, and the conflicting groups until there is no conflict ----
    while ( true ) {
        std::size_t length = 0;
        for (const auto& plan : plans) length = std::max(length, plan.size());
        merged.assign(length, State());
        std::array<int, 3> group_of {};
        for (std::size_t gi = 0; gi < groups.size(); gi++)
            for (std::size_t t = 0; t < length; t++) {
                const State& s = plans[gi][ std::min(t, plans[gi].size() - 1) ]; // a finished group stays still
                for (int b : groups[gi]) {
                    merged[t].p[b] = s.p[b];
                    merged[t].phase[b] = s.phase[b];
                    merged[t].direction[b] = s.direction[b];
                    group_of[b] = static_cast<int>(gi);
                }
            }

        int ga, gb;
        if ( !find_conflict(merged, group_of, ga, gb) )
            return true; // no conflict: this is the solution

        std::vector<int> joined = groups[ga];
        joined.insert(joined.end(), groups[gb].begin(), groups[gb].end());
        std::vector<std::vector<int>> new_groups;
        std::vector<std::vector<State>> new_plans;
        for (std::size_t gi = 0; gi < groups.size(); gi++)
            if ( static_cast<int>(gi) != ga && static_cast<int>(gi) != gb ) {
                new_groups.push_back(groups[gi]);
                new_plans.push_back(plans[gi]);
            }
        new_groups.push_back(joined);
        new_plans.push_back(search(mask_of(joined)));
        if ( new_plans.back().empty() )
            return false;
        groups = new_groups;
        plans = new_plans;
    }
}

// Prioritised planning: every order of the boards is tried; in an order, each board is planned alone, with the
// rule, against the boards planned before it (moving obstacles, in time). The first order that works wins.
bool A_star::search_prioritized (std::vector<State>& merged) {
    std::array<int, 3> order = {0, 1, 2};
    do {
        obstacles.assign(1, State());
        planned = {false, false, false};
        bool ok = true;
        for (int b : order) {
            std::array<bool, 3> active {false, false, false};
            active[b] = true;
            const std::vector<State> plan = search(active);
            if ( plan.empty() ) { ok = false; break; }
            // add the board to the obstacles, step by step (the shorter plan stays at its last state)
            const std::size_t length = std::max(plan.size(), obstacles.size());
            std::vector<State> next (length);
            for (std::size_t t = 0; t < length; t++) {
                next[t] = obstacles[ std::min(t, obstacles.size() - 1) ];
                const State& s = plan[ std::min(t, plan.size() - 1) ];
                next[t].p[b] = s.p[b];
                next[t].phase[b] = s.phase[b];
                next[t].direction[b] = s.direction[b];
                next[t].time = static_cast<long>(t);
            }
            obstacles = next;
            planned[b] = true;
        }
        if ( ok ) {
            merged = obstacles;
            return true;
        }
        if ( timed_out )
            return false;
    } while ( std::next_permutation(order.begin(), order.end()) );
    return false;
}

bool A_star::is_valid_against_obstacles (const State& from, int board, int action) {
    const std::size_t t = std::min(static_cast<std::size_t>(from.time), obstacles.size() - 1);
    State combined = obstacles[t];
    std::array<int, 3> actions = t + 1 < obstacles.size() ? get_actions(obstacles[t], obstacles[t + 1]) : std::array<int, 3>{STAY, STAY, STAY};
    combined.p[board] = from.p[board];
    combined.phase[board] = from.phase[board];
    combined.direction[board] = from.direction[board];
    actions[board] = action;
    std::array<bool, 3> pairs {false, false, false};
    for (int p = 0; p < 3; p++) {
        const int i = PAIRS[p][0], j = PAIRS[p][1];
        pairs[p] = (i == board && planned[j]) || (j == board && planned[i]);
    }
    return is_valid_edge(combined, actions, pairs, {false, false, false});
}

bool A_star::find_conflict (const std::vector<State>& merged, const std::array<int, 3>& group_of, int& a, int& b) {
    for (int p = 0; p < 3; p++) {
        const int i = PAIRS[p][0], j = PAIRS[p][1];
        if ( group_of[i] == group_of[j] )
            continue;
        std::array<bool, 3> pair {false, false, false};
        pair[p] = true;
        for (std::size_t t = 0; t + 1 < merged.size(); t++)
            if ( !is_valid_edge(merged[t], get_actions(merged[t], merged[t + 1]), pair, {false, false, false}) ) {
                a = group_of[i];
                b = group_of[j];
                return true;
            }
    }
    return false;
}

// ---- A* of one group --------------------------------------------------------------------------------------

std::vector<State> A_star::search (const std::array<bool, 3>& active_boards) {
    std::priority_queue<State, std::vector<State>, State_comparator> frontier;
    std::unordered_map<State, State, State_hasher, State_equal> came_from;
    std::unordered_map<State, long, State_hasher, State_equal> g_so_far;

    std::array<bool, 3> checked_pairs {}, checked_fov = active_boards;
    for (int p = 0; p < 3; p++)
        checked_pairs[p] = active_boards[ PAIRS[p][0] ] && active_boards[ PAIRS[p][1] ];

    State start_state;
    for (int b = 0; b < 3; b++)
        if ( active_boards[b] && distance(start.p[b], goal.p[b]) < 1e-9 )
            start_state.phase[b] = Phase::arrived;
    start_state.g = 0;
    start_state.f = estimate_distance(start_state, active_boards);
    g_so_far[start_state] = 0;
    frontier.push(start_state);

    long expansions = 0;
    while ( !frontier.empty() ) {
        State current = frontier.top();
        frontier.pop();

        if ( current.g > g_so_far[current] )
            continue;
        if ( is_goal_reached(current, active_boards) ) {
            if ( !prioritized )
                return reconstruct_path(came_from, current);
            // prioritised: the board must stay safe on its goal while the obstacles are still moving
            const int b = static_cast<int>(std::ranges::find(active_boards, true) - active_boards.begin());
            bool safe = true;
            for (State still = current; safe && static_cast<std::size_t>(still.time) + 1 < obstacles.size(); still.time++)
                safe = is_valid_against_obstacles(still, b, STAY);
            if ( safe )
                return reconstruct_path(came_from, current);
            continue;
        }
        if ( prioritized && current.time > static_cast<long>(obstacles.size()) + 4 * LATTICE_LIMIT )
            continue; // waiting forever is not a solution

        if ( ++expansions > MAX_EXPANSIONS ||
             ((expansions & 63) == 0 && std::chrono::steady_clock::now() > deadline) ) {
            timed_out = true;
            return {};
        }

        for ( auto& next : get_next_states(current, active_boards) ) {
            const std::array<int, 3> actions = get_actions(current, next);
            int moving = 0;
            for (int a : actions) moving += (a != STAY);
            const long g_candidate = current.g + STEP_COST + MOVING_BOARD_COST * moving;

            auto known = g_so_far.find(next);
            if ( known != g_so_far.end() && known->second <= g_candidate )
                continue;
            if ( !is_valid_edge(current, actions, checked_pairs, checked_fov) ) // the expensive part, done last
                continue;
            if ( prioritized ) {
                const int b = static_cast<int>(std::ranges::find(active_boards, true) - active_boards.begin());
                if ( !is_valid_against_obstacles(current, b, actions[b]) )
                    continue;
            }

            g_so_far[next] = g_candidate;
            next.g = g_candidate;
            next.f = next.g + estimate_distance(next, active_boards);
            came_from[next] = current;
            frontier.push(next);
        }
    }
    return {};
}

// Steps of the farthest board: lattice steps until the finishing step can start, plus the finishing step
long A_star::estimate_distance (const State& current, const std::array<bool, 3>& active_boards) const {
    double steps = 0.;
    for (int b = 0; b < 3; b++) {
        if ( !active_boards[b] || current.phase[b] == Phase::arrived )
            continue;
        const double cells = std::abs(current.p[b].x - goal_up[b]) + std::abs(current.p[b].y - goal_right[b]);
        steps = std::max(steps, std::max(0., std::ceil(cells - 1. - 1e-9)) + 1.);
    }
    return static_cast<long>(steps * STEP_COST * weight);
}

bool A_star::is_goal_reached (const State& current, const std::array<bool, 3>& active_boards) const {
    for (int b = 0; b < 3; b++)
        if ( active_boards[b] && current.phase[b] != Phase::arrived )
            return false;
    return true;
}

std::vector<State> A_star::get_next_states (const State& current, const std::array<bool, 3>& active_boards) {
    // legal actions of every board
    std::array<std::vector<int>, 3> actions;
    for (int b = 0; b < 3; b++) {
        const Phase phase = current.phase[b];
        if ( !active_boards[b] || phase == Phase::arrived ) { actions[b] = {STAY}; continue; }
        if ( phase == Phase::waiting || allow_pauses )
            actions[b].push_back(STAY);                 // waiting at the start = start delay (old A*: anywhere)
        for (int d = 1; d < DIRECTIONS_COUNT; d++) {
            if ( phase == Phase::moving && d == REVERSE[ current.direction[b] ] && !allow_pauses )
                continue;                               // a reversal would be a stop
            const long up = current.p[b].x + DIRECTION_UP[d], right = current.p[b].y + DIRECTION_RIGHT[d];
            if ( std::abs(up) > LATTICE_LIMIT || std::abs(right) > LATTICE_LIMIT || !is_in_range(b, up, right) )
                continue;
            actions[b].push_back(d);
        }
        if ( is_finish_allowed(current, b) )
            actions[b].push_back(FINISH);
    }

    std::vector<State> next_states;
    for (int a0 : actions[0])
        for (int a1 : actions[1])
            for (int a2 : actions[2]) {
                const int act[3] = {a0, a1, a2};
                if ( a0 == STAY && a1 == STAY && a2 == STAY )
                    continue;
                State next = current;
                next.time = prioritized ? current.time + 1 : 0;
                for (int b = 0; b < 3; b++) {
                    if ( act[b] == FINISH ) {
                        next.phase[b] = Phase::arrived;
                        next.direction[b] = 0;
                    } else if ( act[b] != STAY ) {
                        next.p[b].x += DIRECTION_UP[ act[b] ];
                        next.p[b].y += DIRECTION_RIGHT[ act[b] ];
                        next.phase[b] = Phase::moving;
                        next.direction[b] = act[b];
                    }
                }
                next_states.push_back(next);
            }
    return next_states;
}

std::array<int, 3> A_star::get_actions (const State& from, const State& to) {
    std::array<int, 3> actions {};
    for (int b = 0; b < 3; b++) {
        if ( from.phase[b] != Phase::arrived && to.phase[b] == Phase::arrived ) { actions[b] = FINISH; continue; }
        const long du = to.p[b].x - from.p[b].x, dr = to.p[b].y - from.p[b].y;
        for (int d = 0; d < DIRECTIONS_COUNT; d++)
            if ( DIRECTION_UP[d] == du && DIRECTION_RIGHT[d] == dr ) actions[b] = d;
    }
    return actions;
}

std::vector<State> A_star::reconstruct_path (const std::unordered_map<State, State, State_hasher, State_equal>& came_from, const State& current) {
    std::vector<State> path = {current};
    State s = current;

    while ( came_from.contains(s) ) {
        s = came_from.at(s);
        path.push_back(s);
    }

    std::ranges::reverse(path);

    return path;
}

// ---- Continuous check of one step -------------------------------------------------------------------------

// All the boards start the step together and move at the same speed. A lattice step lasts the whole step; a
// finishing leg (at most one cell) ends earlier and the board then stays on its goal. The step is sampled
// every SEARCH_GRID_SIZE / substeps mm of travel (<= safety.spacing): the real distance stays >= 5 mm.
bool A_star::is_valid_edge (const State& from, const std::array<int, 3>& actions, const std::array<bool, 3>& checked_pairs,
                            const std::array<bool, 3>& checked_fov) {
    const double sub = SEARCH_GRID_SIZE / substeps;
    std::array<Point, 3> p0;
    std::array<Vector, 3> unit;
    std::array<double, 3> length {};
    for (int b = 0; b < 3; b++) {
        p0[b] = get_position(from, b);
        const int a = actions[b];
        if ( a >= 1 && a <= 4 ) {
            length[b] = SEARCH_GRID_SIZE;
            unit[b] = board_set.axis_up(b) * DIRECTION_UP[a] + board_set.axis_right(b) * DIRECTION_RIGHT[a];
        } else if ( a == FINISH ) {
            const Vector leg = goal.p[b] - p0[b];
            length[b] = leg.length();
            unit[b] = length[b] > 1e-12 ? leg / length[b] : Vector();
        }
    }
    // sample t (0..substeps) of board b
    auto sample = [&] (int b, int t) {
        const int a = actions[b];
        if ( from.phase[b] == Phase::arrived || (a == FINISH && t == substeps) )
            return Sample{ goal.p[b], true, ARRIVED_KEY, ARRIVED_KEY };
        if ( a == FINISH )
            return Sample{ p0[b] + unit[b] * std::min(length[b], sub * t), false, 0, 0 };
        const int d = a == STAY ? 0 : a;
        return Sample{ p0[b] + unit[b] * (sub * t),  true,
                       from.p[b].x * substeps + DIRECTION_UP[d] * t, from.p[b].y * substeps + DIRECTION_RIGHT[d] * t };
    };

    for (int p = 0; p < 3; p++) {
        if ( !checked_pairs[p] )
            continue;
        const int i = PAIRS[p][0], j = PAIRS[p][1];
        const double d0 = get_pair_distance(p, sample(i, 0), sample(j, 0));
        if ( d0 < safety.pair[p] )
            return false;
        if ( d0 - (length[i] + length[j]) >= safety.pair[p] )
            continue; // they cannot get close enough during this step
        for (int t = 1; t <= substeps; t++)
            if ( get_pair_distance(p, sample(i, t), sample(j, t)) < safety.pair[p] )
                return false;
    }
    for (int b = 0; b < 3; b++) {
        if ( !checked_fov[b] || safety.fov[b] < 0. || length[b] <= 0. )
            continue;
        for (int t = 1; t <= substeps; t++)
            if ( get_fov_distance(b, sample(b, t)) < safety.fov[b] )
                return false;
    }
    return true;
}

double A_star::get_pair_distance (int pair, const Sample& si, const Sample& sj) {
    const int i = PAIRS[pair][0], j = PAIRS[pair][1];
    std::uint64_t key = 0;
    if ( si.cacheable && sj.cacheable ) {
        key = (static_cast<std::uint64_t>(pair) << 60) | (encode(si.up) << 45) | (encode(si.right) << 30) |
              (encode(sj.up) << 15) | encode(sj.right);
        if ( auto hit = pair_cache.find(key); hit != pair_cache.end() )
            return hit->second;
    }
    Asterism a = start;
    a.p[i] = si.p;
    a.p[j] = sj.p;
    board_set.teleport(a);
    const double d = board_set.calculate_pair_distance(i, j);
    if ( si.cacheable && sj.cacheable )
        pair_cache[key] = std::nextafter(static_cast<float>(d), 0.f); // rounded down: still a lower bound
    return d;
}

double A_star::get_fov_distance (int board, const Sample& s) {
    std::uint64_t key = (static_cast<std::uint64_t>(board) << 40) | (encode(s.up) << 20) | encode(s.right);
    if ( s.cacheable )
        if ( auto hit = fov_cache.find(key); hit != fov_cache.end() )
            return hit->second;
    Asterism a = start;
    a.p[board] = s.p;
    board_set.teleport(a);
    const double d = board_set.calculate_fov_distance(board);
    if ( s.cacheable )
        fov_cache[key] = std::nextafter(static_cast<float>(d), 0.f);
    return d;
}

// ---- Positions ----------------------------------------------------------------------------------------------

Point A_star::get_node_position (int board, long up, long right) const {
    const double sub = SEARCH_GRID_SIZE / substeps;
    return start.p[board] + board_set.axis_up(board) * (up * sub) + board_set.axis_right(board) * (right * sub);
}

Point A_star::get_position (const State& state, int board) const {
    if ( state.phase[board] == Phase::arrived )
        return goal.p[board];
    return get_node_position(board, state.p[board].x * substeps, state.p[board].y * substeps);
}

bool A_star::is_finish_allowed (const State& state, int board) const {
    const Vector leg = goal.p[board] - get_position(state, board);
    if ( leg.length() > SEARCH_GRID_SIZE + 1e-9 )
        return false;
    if ( state.phase[board] == Phase::moving && !allow_pauses ) { // turn of at most 90 degrees, otherwise it would be a stop
        const int d = state.direction[board];
        const Vector last = board_set.axis_up(board) * DIRECTION_UP[d] + board_set.axis_right(board) * DIRECTION_RIGHT[d];
        if ( dot(leg, last) < -1e-9 )
            return false;
    }
    return true;
}

bool A_star::is_in_range (int board, long up, long right) {
    const std::uint64_t key = (static_cast<std::uint64_t>(board) << 32) | (encode(up) << 16) | encode(right);
    if ( auto hit = range_cache.find(key); hit != range_cache.end() )
        return hit->second;
    const bool ok = board_set.is_point_in_pom_range(board, get_node_position(board, up * substeps, right * substeps));
    range_cache[key] = ok;
    return ok;
}
