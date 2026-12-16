//
// Created by gionimbus on 7/13/26.
//

#include <queue>
#include <limits>
#include "A_star.h"

#include "helper.h"

std::vector<Asterism> A_star::search (const Asterism& start, const Asterism& destination) {
    // Aligned copies: the asterisms received are not reordered
    Asterism aligned_start = start;
    Asterism aligned_destination = destination;
    Board_set board_set;
    if (!board_set.align(aligned_start, aligned_destination))
        return {};

    State start_state = convert(aligned_start);
    State goal_state = convert(aligned_destination);

    deadline = std::chrono::steady_clock::now() + std::chrono::microseconds(static_cast<long>(SEARCH_TIME_LIMIT * 1000.));
    timed_out = false;

    static constexpr std::array<bool, 3> ALL_ACTIVE = {true, true, true};

    // ---- Phase 1: three independent searches, one per board ------------------------------
    // Each board is searched alone (no collision check with the other two, which stay
    // frozen because their goal is set equal to their start position).
    std::array<std::vector<State>, 3> single_paths;

    for (int b = 0; b < 3; b++) {
        State single_goal = goal_state;
        for (int o = 0; o < 3; o++)
            if (o != b) single_goal.p[o] = start_state.p[o];

        std::array<bool, 3> active = {false, false, false};
        active[b] = true;

        single_paths[b] = search(start_state, single_goal, active, false);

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
            for (int b = 0; b < 3; b++)
                state_path[t].p[b] = single_paths[b][t].p[b];
    }

    // ---- Phase 3b: a single conflicting pair -> joint search on that pair only ------------
    else if ( conflict_count == 1 ) {
        int a, b, c; // a, b = conflicting pair to merge; c = board that stays independent
        if (conflict_01)      { a = 0; b = 1; c = 2; }
        else if (conflict_12) { a = 1; b = 2; c = 0; }
        else                  { a = 0; b = 2; c = 1; }

        State pair_goal = goal_state;
        pair_goal.p[c] = start_state.p[c];

        std::array<bool, 3> active = {false, false, false};
        active[a] = true;
        active[b] = true;

        std::vector<State> pair_path = search(start_state, pair_goal, active, true);
        if ( pair_path.empty() && !timed_out )
            pair_path = search(start_state, pair_goal, active, false);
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
                    state_path[t].p[a] = pair_path[t].p[a];
                    state_path[t].p[b] = pair_path[t].p[b];
                    state_path[t].p[c] = c_path[t].p[c];
                }
            }
        }
    }

    // ---- Phase 3c: multiple conflicts -> joint search on all three boards ----------------
    else {
        need_full_search = true;
    }

    if ( need_full_search ) {
        state_path = search(start_state, goal_state, ALL_ACTIVE, true);
        if ( state_path.empty() && !timed_out )
            state_path = search(start_state, goal_state, ALL_ACTIVE, false);
        if ( timed_out )
            return {};
    }

    std::vector<Asterism> asterism_path;
    for (const auto& state : state_path)
        asterism_path.push_back(convert(state));
    return asterism_path;
}

bool A_star::has_conflict (int a, int b, const std::vector<State>& path_a, const std::vector<State>& path_b, const State& reference) {
    Board_set bs;
    std::array<bool, 3> active = {false, false, false};
    active[a] = true;
    active[b] = true;

    int c = 3 - a - b; // index of the third board (0 + 1 + 2 = 3)

    size_t length = std::min(path_a.size(), path_b.size());
    State s = reference;

    for (size_t t = 0; t < length; t++) {
        s.p[a] = path_a[t].p[a];
        s.p[b] = path_b[t].p[b];
        s.p[c] = reference.p[c]; // irrelevant: pairs (a,c) and (b,c) are not checked here

        Asterism asterism = convert(s);
        bs.teleport(asterism);

        if ( bs.detect_collision(true, active) )
            return true;
    }

    return false;
}

std::vector<State> A_star::search (State& start, const State& goal, const std::array<bool, 3>& active_boards, bool goal_locked_boards) {
    Board_set board_set;

    std::priority_queue<State, std::vector<State>, State_comparator> frontier;
    std::unordered_map<State, State, State_hasher, State_equal> came_from;
    std::unordered_map<State, long, State_hasher, State_equal> g_so_far;
    came_from.reserve(1 << 16);
    g_so_far.reserve(1 << 16);

    for (int i = 0; i < 3; i++) {
        goal_x_local[i] = transform_to_x_local(goal.p[i].x, goal.p[i].y, i);
        goal_y_local[i] = transform_to_y_local(goal.p[i].x, goal.p[i].y, i);
    }

    start.g = 0;
    start.f = estimate_distance(start, goal);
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

        if ( iterations % 64 == 0 && std::chrono::steady_clock::now() > deadline ) {
            timed_out = true;
            return {};
        }

        if (g_so_far.contains(current) && current.g > g_so_far[current])
            continue;

        if ( is_goal_reached(current, goal) )
            return reconstruct_path(came_from, current);

        std::vector<State> next_states = get_next_states(current, goal, board_set, goal_locked_boards, active_boards);

        for ( auto& s : next_states ) {
            g_candidate = current.g + ( CONVERSION_FACTOR_LONG * SEARCH_GRID_SIZE );

            if ( !g_so_far.contains(s) || g_candidate < g_so_far[s] ) {
                g_so_far[s] = g_candidate;
                s.g = g_candidate;
                s.f = s.g + estimate_distance(s, goal);
                came_from[s] = current;
                frontier.push(s);
            }
        }
    }

    return {};
}

long A_star::estimate_distance (const State& current, const State& goal) {
    long x_local_current;
    long y_local_current;
    long distance;
    long max_distance = 0;
    long sum_distance = 0;

    for (int i = 0; i < 3; i++) {
        x_local_current = transform_to_x_local(current.p[i].x, current.p[i].y, i);
        y_local_current = transform_to_y_local(current.p[i].x, current.p[i].y, i);

        distance = std::abs( x_local_current - goal_x_local[i] ) + std::abs( y_local_current - goal_y_local[i] );
        max_distance = std::max(max_distance, distance);
        sum_distance += distance;
    }

    return ( max_distance + (sum_distance / TIE_BREAK) ) * WEIGHT;
}

bool A_star::is_goal_reached (const State& current, const State& goal) {
    long dx;
    long dy;

    for (int i = 0; i < 3; i++) {
        dx = std::abs( current.p[i].x - goal.p[i].x );
        dy = std::abs( current.p[i].y - goal.p[i].y );

        if (dx > GOAL_REACHED_TOLERANCE || dy > GOAL_REACHED_TOLERANCE)
            return false;
    }

    return true;
}

//TODO: check if conversion from long to double causes problems
bool A_star::is_valid_state (const State& state, Board_set& board_set, const std::array<bool, 3>& active_boards) {
    Asterism a = convert (state);

    if ( ! board_set.is_destination_in_range(a) )
        return false;

    board_set.teleport(a);

    if constexpr ( FOV_OPTIONS == Fov_options::none )
        return ! board_set.detect_collision(true, active_boards);
    if constexpr ( FOV_OPTIONS == Fov_options::fov_small_excluded )
        return ! board_set.detect_collision(true, active_boards) && ! board_set.detect_vignette_fov_small(true);
    if constexpr ( FOV_OPTIONS == Fov_options::fov_large_excluded )
        return ! board_set.detect_collision(true, active_boards) && ! board_set.detect_vignette_fov_large(true);
}

std::vector<State> A_star::get_next_states (const State& current, const State& goal, Board_set& board_set, bool restrict_finished_boards, const std::array<bool, 3>& active_boards) {
    std::vector<State> next_vector;
    State next;

    // Boards that are not active in the current group stay still (only 'wait', index 0)
    int i_max = active_boards[0] ? DIRECTIONS_COUNT : 1;
    int j_max = active_boards[1] ? DIRECTIONS_COUNT : 1;
    int k_max = active_boards[2] ? DIRECTIONS_COUNT : 1;

    if ( restrict_finished_boards ) {
        long dx, dy;

        if ( active_boards[0] ) {
            dx = std::abs(current.p[0].x - goal.p[0].x);
            dy = std::abs(current.p[0].y - goal.p[0].y);
            if (dx <= GOAL_REACHED_TOLERANCE && dy <= GOAL_REACHED_TOLERANCE)
                i_max = 1;
        }

        if ( active_boards[1] ) {
            dx = std::abs(current.p[1].x - goal.p[1].x);
            dy = std::abs(current.p[1].y - goal.p[1].y);
            if (dx <= GOAL_REACHED_TOLERANCE && dy <= GOAL_REACHED_TOLERANCE)
                j_max = 1;
        }

        if ( active_boards[2] ) {
            dx = std::abs(current.p[2].x - goal.p[2].x);
            dy = std::abs(current.p[2].y - goal.p[2].y);
            if (dx <= GOAL_REACHED_TOLERANCE && dy <= GOAL_REACHED_TOLERANCE)
                k_max = 1;
        }
    }

    for (int i = 0; i < i_max; i++) {
        for (int j = 0; j < j_max; j++) {
            for (int k = 0; k < k_max; k++) {
                if (i == 0 && j == 0 && k == 0)
                    continue;

                next = current;
                next.p[0].x += DX[0][i] * SEARCH_GRID_SIZE;
                next.p[0].y += DY[0][i] * SEARCH_GRID_SIZE;
                next.p[1].x += DX[1][j] * SEARCH_GRID_SIZE;
                next.p[1].y += DY[1][j] * SEARCH_GRID_SIZE;
                next.p[2].x += DX[2][k] * SEARCH_GRID_SIZE;
                next.p[2].y += DY[2][k] * SEARCH_GRID_SIZE;

                if (is_valid_state(next, board_set, active_boards)) {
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