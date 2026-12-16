//
// Created by gionimbus on 7/13/26.
//

#ifndef PATHFINDER_A_STAR_H
#define PATHFINDER_A_STAR_H


#include <array>
#include <chrono>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include "State.h"
#include "Board_set.h"

// Lattice A* WITHOUT PAUSES, with Independence Detection.
//
// Every board has its own square lattice of SEARCH_GRID_SIZE mm, aligned with its two motion axes, with
// the origin in its start position. A board may wait only at the start (that is its start delay); once it
// has left it takes one step at every step of the search, never stops and never reverses, and its last step
// goes straight to the EXACT goal (at most one cell, a turn of at most 90 degrees). Every step lasts the
// same time (one cell at 4 mm/s = 7.5 s), so the lattice path IS the constant speed motion with delayed
// starts, and the check of every edge looks at the positions the boards really have at the same instant.
//
// Two more modes are the backup strategies of Motion_planner:
//  - prioritized: the boards are planned one after the other (all the orders are tried), each one with the
//    rule (it waits only at the start, then never stops) and the boards already planned as moving obstacles,
//    in time. It finds solutions in which a board waits for another one to pass, that the joint search may
//    miss under the time limit.
//  - pauses: the old A*, where a moving board may also stop and reverse at a node. Only its GEOMETRY is used:
//    it is executed without pauses (constant speed, delays searched again) and verified in time.
class A_star {
public:
    enum class Mode { no_pauses, pauses, prioritized };

    A_star () = default;

    // 'path' receives one Asterism per step (from the start to the exact goal), 'delays' the start delay of
    // every board. Both asterisms must be aligned. False if no path is found within 'time_limit' ms.
    bool search (const Asterism& start, const Asterism& goal, const Safety& safety,
                 std::vector<Asterism>& path, std::array<double, 3>& delays,
                 Mode mode = Mode::no_pauses, double time_limit = SEARCH_TIME_LIMIT);

private:
    struct State_hasher {
        std::size_t operator () (const State& state) const {
            std::size_t h = 0;
            for (size_t i = 0; i < state.p.size(); i++) {
                const std::size_t values[4] = { std::hash<long>{}(state.p[i].x), std::hash<long>{}(state.p[i].y),
                                                static_cast<std::size_t>(state.phase[i]), static_cast<std::size_t>(state.direction[i]) };
                for (std::size_t v : values)
                    h ^= v + 0x9e3779b9 + (h << 6) + (h >> 2);
            }
            h ^= std::hash<long>{}(state.time) + 0x9e3779b9 + (h << 6) + (h >> 2);
            return h;
        }
    };

    struct State_equal {
        bool operator () (const State& first, const State& second) const {
            return first.p == second.p && first.phase == second.phase && first.direction == second.direction && first.time == second.time;
        }
    };

    struct State_comparator {
        bool operator () (const State& first, const State& second) const {
            if (first.f != second.f) return first.f > second.f;
            return first.g < second.g; // ties: deeper states first
        }
    };

    // Actions of one board in one step
    static constexpr int STAY = 0;    // 1..4: one lattice step along DIRECTION_UP / DIRECTION_RIGHT
    static constexpr int FINISH = 5;  // straight to the exact goal

    std::vector<State> search (const std::array<bool, 3>& active_boards);
    long estimate_distance (const State& current, const std::array<bool, 3>& active_boards) const;
    bool is_goal_reached (const State& current, const std::array<bool, 3>& active_boards) const;
    bool is_valid_edge (const State& from, const std::array<int, 3>& actions, const std::array<bool, 3>& checked_pairs,
                        const std::array<bool, 3>& checked_fov);
    std::vector<State> get_next_states (const State& current, const std::array<bool, 3>& active_boards);
    std::vector<State> reconstruct_path (const std::unordered_map<State, State, State_hasher, State_equal>& came_from, const State& current);
    static std::array<int, 3> get_actions (const State& from, const State& to);

    // Independence Detection: first pair of boards of different groups whose time-aligned paths conflict
    bool find_conflict (const std::vector<State>& merged, const std::array<int, 3>& group_of, int& a, int& b);
    bool search_independent (std::vector<State>& merged, bool joint);   // ID (or one joint search)
    bool search_prioritized (std::vector<State>& merged);              // one board after the other

    // Prioritised search: the step 'from' -> 'actions' of 'board' against the boards already planned
    bool is_valid_against_obstacles (const State& from, int board, int action);
    void make_path (const std::vector<State>& merged, std::vector<Asterism>& path, std::array<double, 3>& delays) const;

    // Positions
    Point get_position (const State& state, int board) const;            // node, or exact goal once arrived
    Point get_node_position (int board, long up, long right) const;      // up/right in sub-steps
    bool is_finish_allowed (const State& state, int board) const;
    bool is_in_range (int board, long up, long right);

    // Cached distances (keys in sub-step units; ARRIVED_KEY marks a board on its exact goal)
    struct Sample { Point p; bool cacheable; long up; long right; };
    double get_pair_distance (int pair, const Sample& si, const Sample& sj);
    double get_fov_distance (int board, const Sample& s);

    Board_set board_set;
    Asterism start;
    Asterism goal;
    Safety safety {};
    int substeps = 2;             // samples per lattice step
    double weight = HEURISTIC_WEIGHT;
    std::array<double, 3> goal_up {};     // goal of every board in cells
    std::array<double, 3> goal_right {};

    std::chrono::steady_clock::time_point deadline;
    bool timed_out = false;

    bool allow_pauses = false;            // Mode::pauses
    bool prioritized = false;             // Mode::prioritized
    std::vector<State> obstacles;         // prioritised: merged plan of the boards already planned, per step
    std::array<bool, 3> planned {};       // prioritised: boards in 'obstacles'

    std::unordered_map<std::uint64_t, float> pair_cache;
    std::unordered_map<std::uint64_t, float> fov_cache;
    std::unordered_map<std::uint64_t, bool> range_cache;
};


#endif //PATHFINDER_A_STAR_H
