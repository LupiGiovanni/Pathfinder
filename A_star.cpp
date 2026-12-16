//
// Created by gionimbus on 7/13/26.
//

#include <queue>
#include <algorithm>
#include <cmath>
#include <limits>
#include "A_star.h"

#include "helper.h"

namespace {

constexpr int DIRECTIONS_COUNT = 5;
constexpr long DIRECTION_UP[DIRECTIONS_COUNT]    = {0, 1, -1, 0,  0};  // {wait, up, down, right, left}
constexpr long DIRECTION_RIGHT[DIRECTIONS_COUNT] = {0, 0,  0, 1, -1};
constexpr long STEP_COST = static_cast<long>(SEARCH_GRID_SIZE * 1000.); // one step, in thousandths of mm (as before)

// Final step of a board: from a node near its star to the EXACT star, with an L along its two axes
// (each leg at most one cell: see is_finish_allowed). It counts as one step of the search.
constexpr int NOT_ARRIVED = 0;
constexpr int ARRIVED_UP_FIRST = 1;     // first along 'up', then along 'right'
constexpr int ARRIVED_RIGHT_FIRST = 2;  // first along 'right', then along 'up'
constexpr int PAIRS[3][2] = { {0, 1}, {1, 2}, {0, 2} };

} // namespace

std::vector<Asterism> A_star::search (const Asterism& start, const Asterism& destination) {
    // Aligned copies: the asterisms received are not reordered
    Asterism aligned_start = start;
    Asterism aligned_destination = destination;
    Board_set board_set;
    if (!board_set.align(aligned_start, aligned_destination))
        return {};

    lattice_origin = aligned_start;
    goal = aligned_destination;
    for (int b = 0; b < 3; b++) {
        axis_up[b] = board_set.axis_up(b);
        axis_right[b] = board_set.axis_right(b);
        const Vector d = goal.p[b] - lattice_origin.p[b];
        goal_up[b] = dot(d, axis_up[b]) / SEARCH_GRID_SIZE;
        goal_right[b] = dot(d, axis_right[b]) / SEARCH_GRID_SIZE;
    }
    State start_state; // every board on the node (0, 0) of its lattice, that is its start

    // Safety of the move. Normally two profiles must stay 2 * buffer = 20 mm apart (the buffered profiles must not
    // touch). If the start or the destination already put a pair closer than that, its threshold is lowered to the
    // distance available, otherwise that move could never start or end.
    // Samples at most 15 mm apart: between two samples the distance can drop by at most 15 mm, so it stays >= 5 mm.
    Board_set at_start, at_destination;
    at_start.teleport(aligned_start);
    at_destination.teleport(aligned_destination);
    sample_spacing = SEARCH_GRID_SIZE / 2.;
    for (int p = 0; p < 3; p++) {
        const int i = PAIRS[p][0], j = PAIRS[p][1];
        pair_threshold[p] = std::min({ 2. * BOARD_PROFILE_BUFFER_WIDTH,
                                       0.999 * at_start.calculate_pair_distance(i, j),
                                       0.999 * at_destination.calculate_pair_distance(i, j) });
        const double clearance = std::min(MIN_CLEARANCE, pair_threshold[p] / 2.); // half of a lowered threshold
        sample_spacing = std::min(sample_spacing, pair_threshold[p] - clearance);
    }

    deadline = std::chrono::steady_clock::now() + std::chrono::microseconds(static_cast<long>(SEARCH_TIME_LIMIT * 1000.));
    timed_out = false;

    static constexpr std::array<bool, 3> ALL_ACTIVE = {true, true, true};

    // ---- Phase 1: three independent searches, one per board ------------------------------
    // Each board is searched alone (no collision check with the other two, which stay
    // frozen at their start).
    std::array<std::vector<State>, 3> single_paths;

    for (int b = 0; b < 3; b++) {
        std::array<bool, 3> active = {false, false, false};
        active[b] = true;

        single_paths[b] = search(start_state, active);

        if ( single_paths[b].empty() )
            return {}; // no solution (a board cannot reach its target even alone), or time limit
    }

    size_t max_length = 0;
    for (const auto& p : single_paths)
        max_length = std::max(max_length, p.size());
    for (auto& p : single_paths)
        while ( p.size() < max_length )
            p.push_back(p.back()); // pad with 'wait' moves to align the paths in time

    // ---- Phase 2: conflict detection between pairs of independent paths -------------------
    bool conflict_01 = has_conflict(0, 1, single_paths[0], single_paths[1], start_state);
    bool conflict_12 = has_conflict(1, 2, single_paths[1], single_paths[2], start_state);
    bool conflict_02 = has_conflict(0, 2, single_paths[0], single_paths[2], start_state);

    int conflict_count = static_cast<int>(conflict_01) + static_cast<int>(conflict_12) + static_cast<int>(conflict_02);

    std::vector<State> state_path;
    bool need_full_search = false;

    // ---- Phase 3a: no conflicts -> the three independent paths are the solution -----------
    if ( conflict_count == 0 ) {
        state_path.resize(max_length);
        for (size_t t = 0; t < max_length; t++)
            for (int b = 0; b < 3; b++) {
                state_path[t].p[b] = single_paths[b][t].p[b];
                state_path[t].arrival[b] = single_paths[b][t].arrival[b];
            }
    }

    // ---- Phase 3b: a single conflicting pair -> joint search on that pair only ------------
    else if ( conflict_count == 1 ) {
        int a, b, c; // a, b = conflicting pair to merge; c = board that stays independent
        if (conflict_01)      { a = 0; b = 1; c = 2; }
        else if (conflict_12) { a = 1; b = 2; c = 0; }
        else                  { a = 0; b = 2; c = 1; }

        std::array<bool, 3> active = {false, false, false};
        active[a] = true;
        active[b] = true;

        std::vector<State> pair_path = search(start_state, active);
        if ( timed_out )
            return {};

        if ( pair_path.empty() ) {
            need_full_search = true;
        }
        else {
            // Align the two paths in time BEFORE checking conflicts with 'c', so that
            // a board waiting at its goal is still checked against the other ones
            std::vector<State> c_path = single_paths[c];
            size_t merged_length = std::max(pair_path.size(), c_path.size());
            while ( pair_path.size() < merged_length )
                pair_path.push_back(pair_path.back());
            while ( c_path.size() < merged_length )
                c_path.push_back(c_path.back());

            if ( has_conflict(a, c, pair_path, c_path, start_state) ||
                 has_conflict(b, c, pair_path, c_path, start_state) ) {
                need_full_search = true; // the pair merge is not enough -> full search
            }
            else {
                state_path.resize(merged_length);
                for (size_t t = 0; t < merged_length; t++) {
                    state_path[t] = pair_path[t];
                    state_path[t].p[c] = c_path[t].p[c];
                    state_path[t].arrival[c] = c_path[t].arrival[c];
                }
            }
        }
    }

    // ---- Phase 3c: multiple conflicts -> joint search on all three boards ----------------
    else {
        need_full_search = true;
    }

    if ( need_full_search ) {
        state_path = search(start_state, ALL_ACTIVE);
        if ( timed_out )
            return {};
    }

    // In a step where a board arrives, the corner of its L is a waypoint too
    std::vector<Asterism> asterism_path;
    for (size_t t = 0; t < state_path.size(); t++) {
        if ( t > 0 && has_arrival(state_path[t - 1], state_path[t]) )
            asterism_path.push_back(get_middle_asterism(state_path[t - 1], state_path[t]));
        asterism_path.push_back(get_asterism(state_path[t]));
    }
    return asterism_path;
}

bool A_star::has_conflict (int a, int b, const std::vector<State>& path_a, const std::vector<State>& path_b, const State& reference) {
    Board_set bs;
    std::array<bool, 3> active = {false, false, false};
    active[a] = true;
    active[b] = true;

    size_t length = std::min(path_a.size(), path_b.size());
    State previous = reference;

    for (size_t t = 0; t < length; t++) {
        State s = reference;    // board c is irrelevant: pairs (a,c) and (b,c) are not checked here
        s.p[a] = path_a[t].p[a];
        s.arrival[a] = path_a[t].arrival[a];
        s.p[b] = path_b[t].p[b];
        s.arrival[b] = path_b[t].arrival[b];

        if ( t > 0 && ! is_valid_step(previous, s, bs, active) )
            return true;
        previous = s;
    }

    return false;
}

std::vector<State> A_star::search (State& start, const std::array<bool, 3>& active_boards) {
    Board_set board_set;

    std::priority_queue<State, std::vector<State>, State_comparator> frontier;
    std::unordered_map<State, State, State_hasher, State_equal> came_from;
    std::unordered_map<State, long, State_hasher, State_equal> g_so_far;
    came_from.reserve(1 << 16);
    g_so_far.reserve(1 << 16);

    start.g = 0;
    start.f = estimate_distance(start, active_boards);
    g_so_far[start] = 0;
    frontier.push(start);

    State current;
    long g_candidate;

    // INSTRUMENTAL CODE
    long iterations = 0;

    while (! frontier.empty() ) {
        current = frontier.top();
        frontier.pop();

        // INSTRUMENTAL CODE ***********************************
        if (++iterations % 1000000 == 0) {
            std::cerr << "iter=" << iterations
                       << " frontier=" << frontier.size()
                       << " visited=" << g_so_far.size()
                       << " current.f=" << current.f
                       << " current.g=" << current.g << "\n";
        }
        // *******************************************************

        if ( std::chrono::steady_clock::now() > deadline ) {
            timed_out = true;
            return {};
        }

        if (g_so_far.contains(current) && current.g > g_so_far[current])
            continue;

        if ( is_goal_reached(current, active_boards) )
            return reconstruct_path(came_from, current);

        std::vector<State> next_states = get_next_states(current, board_set, active_boards);

        for ( auto& s : next_states ) {
            g_candidate = current.g + STEP_COST;

            if ( !g_so_far.contains(s) || g_candidate < g_so_far[s] ) {
                g_so_far[s] = g_candidate;
                s.g = g_candidate;
                s.f = s.g + estimate_distance(s, active_boards);
                came_from[s] = current;
                frontier.push(s);
            }
        }
    }

    return {};
}

// Distance along the axes of every active board that has not arrived yet, in thousandths of mm as the cost of a step
long A_star::estimate_distance (const State& current, const std::array<bool, 3>& active_boards) {
    long distance;
    long max_distance = 0;
    long sum_distance = 0;

    for (int i = 0; i < 3; i++) {
        if ( ! active_boards[i] || current.arrival[i] != NOT_ARRIVED )
            continue;
        const double cells = std::abs( current.p[i].x - goal_up[i] ) + std::abs( current.p[i].y - goal_right[i] );
        distance = std::lround( cells * STEP_COST );
        max_distance = std::max(max_distance, distance);
        sum_distance += distance;
    }

    return ( max_distance + (sum_distance / TIE_BREAK) ) * WEIGHT;
}

bool A_star::is_goal_reached (const State& current, const std::array<bool, 3>& active_boards) {
    for (int i = 0; i < 3; i++)
        if ( active_boards[i] && current.arrival[i] == NOT_ARRIVED )
            return false;

    return true;
}

// The final L starts from a node of the cell around the star: at most one cell from it along each axis of the
// board, so each leg of the L is at most 30 mm (the nearest nodes may be out of range near the border).
bool A_star::is_finish_allowed (const State& current, int board) const {
    return std::abs( current.p[board].x - goal_up[board] ) <= 1. + 1e-9 &&
           std::abs( current.p[board].y - goal_right[board] ) <= 1. + 1e-9;
}

// Every board goes straight to its next waypoint at the same speed and waits there (as in Simulation). The motion
// is sampled every sample_spacing mm of travel; at every sample the active pairs must be at least pair_threshold apart.
bool A_star::is_valid_segment (const Asterism& from, const Asterism& to, Board_set& board_set, const std::array<bool, 3>& active_boards) {
    if ( ! board_set.is_destination_in_range(to) ) // the ranges are convex: the whole segment is in range
        return false;

    std::array<double, 3> length {};
    double longest = 0.;
    for (int b = 0; b < 3; b++) {
        length[b] = distance(from.p[b], to.p[b]);
        longest = std::max(longest, length[b]);
    }
    const int samples = std::max(1, static_cast<int>(std::ceil(longest / sample_spacing - 1e-9)));

    for (int k = 1; k <= samples; k++) {
        const double travelled = longest * k / samples;
        Asterism a;
        for (int b = 0; b < 3; b++)
            a.p[b] = length[b] > 0. ? from.p[b] + (to.p[b] - from.p[b]) * (std::min(travelled, length[b]) / length[b]) : from.p[b];
        board_set.teleport(a);

        for (int p = 0; p < 3; p++) {
            const int i = PAIRS[p][0], j = PAIRS[p][1];
            if ( active_boards[i] && active_boards[j] && board_set.calculate_pair_distance(i, j) < pair_threshold[p] )
                return false;
        }
        if constexpr ( FOV_OPTIONS == Fov_options::fov_small_excluded )
            if ( board_set.detect_vignette_fov_small(true) )
                return false;
        if constexpr ( FOV_OPTIONS == Fov_options::fov_large_excluded )
            if ( board_set.detect_vignette_fov_large(true) )
                return false;
    }
    return true;
}

// One step of the search: one segment, or two if a board arrives (the corner of its L is a waypoint)
bool A_star::is_valid_step (const State& from, const State& to, Board_set& board_set, const std::array<bool, 3>& active_boards) {
    if ( ! has_arrival(from, to) )
        return is_valid_segment(get_asterism(from), get_asterism(to), board_set, active_boards);
    const Asterism middle = get_middle_asterism(from, to);
    return is_valid_segment(get_asterism(from), middle, board_set, active_boards) &&
           is_valid_segment(middle, get_asterism(to), board_set, active_boards);
}

std::vector<State> A_star::get_next_states (const State& current, Board_set& board_set, const std::array<bool, 3>& active_boards) {
    // Actions of every board: 0 wait, 1..4 one cell along a direction, then the two L to the star.
    // A board that is not active, or that has arrived, can only wait.
    std::array<std::vector<int>, 3> actions;
    for (int b = 0; b < 3; b++) {
        actions[b] = {0};
        if ( ! active_boards[b] || current.arrival[b] != NOT_ARRIVED )
            continue;
        for (int d = 1; d < DIRECTIONS_COUNT; d++)
            actions[b].push_back(d);
        if ( is_finish_allowed(current, b) ) {
            actions[b].push_back(DIRECTIONS_COUNT);       // L, 'up' first
            actions[b].push_back(DIRECTIONS_COUNT + 1);   // L, 'right' first
        }
    }

    std::vector<State> next_vector;
    State next;

    for (int i : actions[0]) {
        for (int j : actions[1]) {
            for (int k : actions[2]) {
                if (i == 0 && j == 0 && k == 0)
                    continue;

                next = current;
                const int act[3] = {i, j, k};
                for (int b = 0; b < 3; b++) {
                    if ( act[b] < DIRECTIONS_COUNT ) {
                        next.p[b].x += DIRECTION_UP[ act[b] ];
                        next.p[b].y += DIRECTION_RIGHT[ act[b] ];
                    } else {
                        next.arrival[b] = act[b] == DIRECTIONS_COUNT ? ARRIVED_UP_FIRST : ARRIVED_RIGHT_FIRST;
                    }
                }

                if (is_valid_step(current, next, board_set, active_boards)) {
                    next_vector.push_back(next);
                }
            }
        }
    }

    return next_vector;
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

Point A_star::get_position (const State& state, int board) const {
    if ( state.arrival[board] != NOT_ARRIVED )
        return goal.p[board];
    return lattice_origin.p[board] + axis_up[board] * (state.p[board].x * SEARCH_GRID_SIZE)
                                   + axis_right[board] * (state.p[board].y * SEARCH_GRID_SIZE);
}

Asterism A_star::get_asterism (const State& state) const {
    return Asterism( std::array<Point, 3>{ get_position(state, 0), get_position(state, 1), get_position(state, 2) } );
}

bool A_star::has_arrival (const State& from, const State& to) const {
    for (int b = 0; b < 3; b++)
        if ( from.arrival[b] == NOT_ARRIVED && to.arrival[b] != NOT_ARRIVED )
            return true;
    return false;
}

Asterism A_star::get_middle_asterism (const State& from, const State& to) const {
    Asterism middle;
    for (int b = 0; b < 3; b++) {
        const Point p0 = get_position(from, b);
        if ( from.arrival[b] == NOT_ARRIVED && to.arrival[b] == ARRIVED_UP_FIRST )
            middle.p[b] = p0 + axis_up[b] * ((goal_up[b] - from.p[b].x) * SEARCH_GRID_SIZE);
        else if ( from.arrival[b] == NOT_ARRIVED && to.arrival[b] == ARRIVED_RIGHT_FIRST )
            middle.p[b] = p0 + axis_right[b] * ((goal_right[b] - from.p[b].y) * SEARCH_GRID_SIZE);
        else
            middle.p[b] = (p0 + get_position(to, b)) / 2.;   // the middle of a straight step (or the same point)
    }
    return middle;
}
