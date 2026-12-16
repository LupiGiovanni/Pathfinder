//
// Created by gionimbus on 7/13/26.
//

#ifndef LITTLE_PROGRAM_A_STAR_H
#define LITTLE_PROGRAM_A_STAR_H


#include <array>
#include <chrono>
#include <unordered_map>
#include <vector>
#include <iostream>
#include "State.h"
#include "Board_set.h"

class A_star {
public:
    A_star () = default;
    std::vector<Asterism> search (const Asterism& start, const Asterism& destination);  // the arguments are not changed

private:
    struct State_hasher {
        std::size_t operator () (const State& state) const {
            std::size_t h = 0;
            for (size_t i = 0; i < state.p.size(); i++) {
                std::size_t h1 = std::hash<long>{}(state.p[i].x);
                std::size_t h2 = std::hash<long>{}(state.p[i].y);
                h ^= h1 + 0x9e3779b9 + (h << 6) + (h >> 2);
                h ^= h2 + 0x9e3779b9 + (h << 6) + (h >> 2);
                h ^= std::hash<int>{}(state.arrival[i]) + 0x9e3779b9 + (h << 6) + (h >> 2);
            }
            return h;
        }
    };

    struct State_equal {
        bool operator () (const State& first, const State& second) const {
            if (first.p.size() != second.p.size()) return false;
            for (size_t i = 0; i < first.p.size(); i++)
                if (first.p[i] != second.p[i] || first.arrival[i] != second.arrival[i]) return false;
            return true;
        }
    };

    struct State_comparator {
        bool operator () (const State& first, const State& second) const {
            return first.f > second.f;
        }
    };

    // Search of the active boards only: the other ones wait at their start
    std::vector<State> search (State& start, const std::array<bool, 3>& active_boards);
    long estimate_distance (const State& current, const std::array<bool, 3>& active_boards);
    bool is_goal_reached (const State& current, const std::array<bool, 3>& active_boards);
    bool is_finish_allowed (const State& current, int board) const;
    // Motion from one waypoint to the next one, checked at samples (see search)
    bool is_valid_segment (const Asterism& from, const Asterism& to, Board_set& board_set, const std::array<bool, 3>& active_boards);
    bool is_valid_step (const State& from, const State& to, Board_set& board_set, const std::array<bool, 3>& active_boards);
    std::vector<State> get_next_states (const State& current, Board_set& board_set, const std::array<bool, 3>& active_boards);
    std::vector<State> reconstruct_path (const std::unordered_map<State, State, State_hasher, State_equal>& came_from, const State& current);

    // Independence Detection: checks whether the time-aligned paths of boards 'a' and 'b' collide at some step.
    // 'reference' provides the position of the third (inactive) board, needed only to build a full State.
    bool has_conflict (int a, int b, const std::vector<State>& path_a, const std::vector<State>& path_b, const State& reference);

    // Positions: of a board in a state (its node, or its star once arrived), of a whole state, and in the
    // middle of a step (the corner of the final L for a board that arrives, the middle of the step otherwise)
    Point get_position (const State& state, int board) const;
    Asterism get_asterism (const State& state) const;
    Asterism get_middle_asterism (const State& from, const State& to) const;
    bool has_arrival (const State& from, const State& to) const;

    Asterism lattice_origin;                  // start of the move: node (0, 0) of the lattice of every board
    std::array<Vector, 3> axis_up {};         // motion axes of every board
    std::array<Vector, 3> axis_right {};
    Asterism goal;                            // aligned destination of the move
    std::array<double, 3> goal_up {};         // goal of every board in cells (not a node in general)
    std::array<double, 3> goal_right {};

    // Time guard: every search of one move stops at 'deadline' (see SEARCH_TIME_LIMIT)
    std::chrono::steady_clock::time_point deadline;
    bool timed_out = false;

    // Safety of the move: the profiles of a pair must stay at least pair_threshold apart at every sample, and the
    // samples are at most sample_spacing mm of travel apart, so the real distance never goes below MIN_CLEARANCE
    std::array<double, 3> pair_threshold {};  // pairs (0, 1), (1, 2), (0, 2)
    double sample_spacing = 0.;
};


#endif //LITTLE_PROGRAM_A_STAR_H