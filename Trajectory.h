//
// PathfinderOO: the motion of the three boards in time.
//

#ifndef PATHFINDER_TRAJECTORY_H
#define PATHFINDER_TRAJECTORY_H


#include <array>
#include <map>
#include <string>
#include <vector>
#include "Board_set.h"

// THE MOTION RULE. Every board follows its own polyline (its positions in the waypoints, repeated points
// removed) with the SAME constant speed modulus, BOARDS_CRUISE_VELOCITY: it accelerates once when it leaves,
// cruises at 4 mm/s along the whole path and decelerates once at the arrival. The only freedom is a delayed
// start. No slower boards, no stops on the way. The corners are rounded with clothoid - arc - clothoid curves
// (centripetal acceleration <= BOARDS_ACCELERATION, jerk <= BOARDS_JERK): the velocity turns, its modulus
// stays 4 mm/s.
//
// The waypoints are passed "synchronised" only by the lattice A* (equal steps); after the smoothing they are
// not any more, so the safety is checked IN TIME on the real motion (is_valid = trajectory_valid of
// ClaudePathfinder), and conflicts are solved with start delays (find_delays).
class Trajectory {
public:
    Trajectory () = default;
    explicit Trajectory (const std::vector<Asterism>& aligned_path, const std::array<double, 3>& start_delays = {0., 0., 0.});

    Asterism position (double t) const;                 // where the three boards are at time t
    std::array<double, 3> speed (double t) const;       // speed modulus of every board at time t
    double duration () const;                           // arrival of the last board
    double arrival (int board) const;
    double length (int board) const { return tracks[board].length; }
    const std::vector<Point>& get_track (int board) const { return tracks[board].points; } // with the corner curves
    int get_cut_corners () const { return tracks[0].cut_corners + tracks[1].cut_corners + tracks[2].cut_corners; }

    // Continuous check in time against the safety thresholds (see Safety in Board_set.h)
    bool is_valid (const Safety& safety) const;

    // Search the start delays that make the motion safe, the fastest first: the hints (e.g. the delays of
    // the A* without pauses), no delay, then every combination on a 0.5 s grid up to 40 s.
    // Returns false if none works (or if 'time_limit' ms run out): the move must not be executed.
    bool find_delays (const Safety& safety, const std::vector<std::array<double, 3>>& hints = {}, double time_limit = 1e9);

    const std::vector<Asterism>& get_waypoints () const { return waypoints; }
    const std::array<double, 3>& get_delays () const { return delays; }

    bool verified = false;   // checked in time (is_valid or find_delays succeeded)
    std::string note;        // which geometry was chosen

private:
    struct Track {
        std::vector<Point> points;       // polyline of the board
        std::vector<double> cumulative;  // arc length at every point
        double length = 0.;
        double run_time = 0.;            // time in motion (ramps included)
        int corners = 0;                 // corners of the geometric path
        int cut_corners = 0;             // corners too sharp or too close to be rounded: cut
    };

    std::vector<Asterism> waypoints;
    std::array<Track, 3> tracks;
    std::array<double, 3> delays {0., 0., 0.};

    void set_delays (const std::array<double, 3>& start_delays);
    double travelled (int board, double t) const;       // arc length covered at time t
    Point point_at (int board, double s) const;          // point of the polyline at arc length s

    // Safety of one pair with the given delays, and of one board against the FoV (independent of the delays)
    bool is_pair_valid (int pair, double delay_i, double delay_j, const Safety& safety) const;
    bool is_fov_valid (int board, const Safety& safety) const;
};


#endif //PATHFINDER_TRAJECTORY_H
