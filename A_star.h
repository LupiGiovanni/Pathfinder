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
            }
            return h;
        }
    };

    struct State_equal {
        bool operator () (const State& first, const State& second) const {
            if (first.p.size() != second.p.size()) return false;
            for (size_t i = 0; i < first.p.size(); i++)
                if (first.p[i] != second.p[i]) return false;
            return true;
        }
    };

    struct State_comparator {
        bool operator () (const State& first, const State& second) const {
            return first.f > second.f;
        }
    };

    std::vector<State> search (State& start, const Asterism& goal, const std::array<bool, 3>& active_boards = {true, true, true}, bool goal_locked_boards = true);
    long estimate_distance (const State& current);
    bool is_goal_reached (const State& current);
    bool is_board_at_goal (const State& current, int board) const;
    bool is_valid_state (const State& state, Board_set& board_set, const std::array<bool, 3>& active_boards);
    std::vector<State> get_next_states (const State& current, Board_set& board_set, bool goal_locked_boards, const std::array<bool, 3>& active_boards);
    std::vector<State> reconstruct_path (const std::unordered_map<State, State, State_hasher, State_equal>& came_from, const State& current);

    // Independence Detection: checks whether the time-aligned paths of boards 'a' and 'b' collide at some step.
    // 'reference' provides the position of the third (inactive) board, needed only to build a full State.
    bool has_conflict (int a, int b, const std::vector<State>& path_a, const std::vector<State>& path_b, const State& reference);

    // Position of a lattice node, and of a whole state
    Point get_position (const State& state, int board) const;
    Asterism get_asterism (const State& state) const;

    Asterism lattice_origin;                  // start of the move: node (0, 0) of the lattice of every board
    std::array<Vector, 3> axis_up {};         // motion axes of every board
    std::array<Vector, 3> axis_right {};
    Asterism goal;                            // goal of the current search
    std::array<double, 3> goal_up {};         // goal of every board in cells (not a node in general)
    std::array<double, 3> goal_right {};

    // Time guard: every search of one move stops at 'deadline' (see SEARCH_TIME_LIMIT)
    std::chrono::steady_clock::time_point deadline;
    bool timed_out = false;
};


#endif //LITTLE_PROGRAM_A_STAR_H