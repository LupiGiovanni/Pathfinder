//
// PathfinderOO: the whole planning of one move.
//

#ifndef PATHFINDER_MOTION_PLANNER_H
#define PATHFINDER_MOTION_PLANNER_H


#include <chrono>
#include <string>
#include <vector>
#include "A_star.h"
#include "Trajectory.h"

// Pipeline of one move (start -> destination):
//   1. alignment: which star to which board (the best assignment first, the others if it fails)
//   2. direct motion: one straight line per board. Safe without delays -> done (nothing is faster)
//   3. A* without pauses + Independence Detection on the lattice (waypoints passed at the same time)
//   4. smoothing: straight shortcuts, kept only if the motion IN TIME stays safe and is not slower
//   5. timing: the fastest safe candidate (smoothed, raw A*, direct) with the search of the start delays
//   6. backups, only if nothing is safe: the prioritised space-time planner (one board after the other, with the
//      rule), then the geometry of the A* with pauses (executed without pauses); smoothing and timing as above
//   7. the next assignment
// If nothing is safe with the motion rule the move is UNSOLVED and is never executed in another way.
class Motion_planner {
public:
    // 'normal' is the pipeline above; the others use only one geometry (no direct motion, no backups): tests
    enum class Strategy { normal, only_no_pauses, only_pauses, only_prioritized };

    Motion_planner () = default;

    // 'start' and 'destination' are aligned in place, as in the original A_star::search
    Trajectory plan (Asterism& start, Asterism& destination);

    // Same, with the boards already in 'start' (aligned): the move of a sequence
    Trajectory plan_from (const Asterism& aligned_start, Asterism& destination);

    double last_planning_time = 0.; // ms
    bool last_used_a_star = false;
    bool last_used_backup = false;
    Strategy strategy = Strategy::normal;

private:
    Trajectory plan_aligned (const Asterism& start, const Asterism& goal, bool& solved);
    void add_lattice_candidates (const Asterism& start, const Asterism& goal, const Safety& safety, A_star::Mode mode,
                                 double time_limit, const std::string& name, std::vector<Trajectory>& candidates);
    std::vector<Asterism> smooth (const std::vector<Asterism>& path, const std::array<double, 3>& delays, const Safety& safety);
    double elapsed () const;   // ms since the start of the move
    double time_left () const; // ms left for the timing of a candidate

    std::chrono::steady_clock::time_point move_start;

    A_star astar;
    Board_set board_set;
};


#endif //PATHFINDER_MOTION_PLANNER_H
