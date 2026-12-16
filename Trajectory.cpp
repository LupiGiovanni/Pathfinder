//
// PathfinderOO: the motion of the three boards in time.
//

#include <algorithm>
#include <chrono>
#include <cmath>
#include "Trajectory.h"

namespace {

// Rest-to-rest run of length L with cruise speed v and acceleration a (trapezoid; a triangle if L is too
// short to reach v: the only case in which a board peaks below the cruise speed, and it cannot be avoided).
double run_time (double L, double v, double a) {
    if (L <= 0.) return 0.;
    if (a <= 0.) return L / v;
    if (L >= v * v / a) return L / v + v / a;
    return 2. * std::sqrt(L / a);
}

double run_distance (double L, double v, double a, double t) {
    if (t <= 0. || L <= 0.) return 0.;
    const double T = run_time(L, v, a);
    if (t >= T) return L;
    if (a <= 0.) return v * t;
    const double peak = std::min(v, std::sqrt(L * a));
    const double ramp = peak / a;
    if (t < ramp) return a * t * t / 2.;
    if (t > T - ramp) return L - a * (T - t) * (T - t) / 2.;
    return peak * peak / (2. * a) + peak * (t - ramp);
}

double run_speed (double L, double v, double a, double t) {
    if (t <= 0. || L <= 0.) return 0.;
    const double T = run_time(L, v, a);
    if (t >= T) return 0.;
    if (a <= 0.) return v;
    const double peak = std::min(v, std::sqrt(L * a));
    return std::min({ peak, a * t, a * (T - t) });
}

// Corner curve turning by phi > 0 to the left, in a local frame (start at the origin, heading +x):
// clothoid (curvature 0 -> k at rate sigma), arc of curvature k, clothoid back to 0; just the two clothoids
// if the turn is small. 'tangent' = distance from the corner vertex to the start (and to the end) of the curve.
struct Corner_curve {
    std::vector<Point> points;
    double tangent = 0.;
};

bool make_corner (double phi, Corner_curve& out) {
    const double v = BOARDS_CRUISE_VELOCITY;
    const double k_max = BOARDS_ACCELERATION / (v * v);   // centripetal acceleration <= a
    const double sigma = BOARDS_JERK / (v * v * v);        // jerk <= j along the clothoids
    double Lc = k_max / sigma, La = 0., k_peak = k_max;
    if ( k_max * Lc >= phi ) {   // two clothoids are enough (each one turns by k * Lc / 2)
        Lc = std::sqrt(phi / sigma);
        k_peak = sigma * Lc;
    } else {
        La = (phi - k_max * Lc) / k_max;
    }
    const double L = 2. * Lc + La;
    auto heading = [&](double s) {
        if ( s <= Lc ) return 0.5 * sigma * s * s;
        if ( s <= Lc + La ) return 0.5 * k_peak * Lc + k_peak * (s - Lc);
        return phi - 0.5 * sigma * (L - s) * (L - s);
    };
    // clothoids have no closed form: integrate the heading (midpoint rule, 10 sub-steps per sample)
    const int n = std::max(2, static_cast<int>(std::ceil(L / CORNER_SAMPLE_STEP)));
    const double h = L / n;
    Point p (0., 0.);
    out.points.assign(1, p);
    for (int k = 0; k < n; k++) {
        for (int j = 0; j < 10; j++) {
            const double a = heading((k + (j + 0.5) / 10.) * h);
            p += Point(std::cos(a), std::sin(a)) * (h / 10.);
        }
        out.points.push_back(p);
    }
    out.tangent = p.y() / std::sin(phi); // the curve is symmetric: it starts and ends 'tangent' mm from the vertex
    return out.tangent > 0.;
}

// Replaces every corner of the polyline with its curve. A corner that does not fit (turn > CORNER_MAX_TURN, or
// legs too short: a leg shared by two corners is split in half) is cut, i.e. its vertex is removed: the new
// geometry is verified in time like everything else.
std::vector<Point> round_corners (std::vector<Point> pts, int& cut) {
    std::vector<Corner_curve> curves;
    bool restart = true;
    while ( restart ) {
        restart = false;
        curves.assign(pts.size(), Corner_curve());
        for (std::size_t k = 1; k + 1 < pts.size() && !restart; k++) {
            const Vector u1 = (pts[k] - pts[k - 1]) / distance(pts[k], pts[k - 1]);
            const Vector u2 = (pts[k + 1] - pts[k]) / distance(pts[k + 1], pts[k]);
            const double phi = std::abs(std::atan2(cross(u1, u2), dot(u1, u2)));
            const double room_in = distance(pts[k], pts[k - 1]) * (k == 1 ? 1. : 0.5);
            const double room_out = distance(pts[k + 1], pts[k]) * (k + 2 == pts.size() ? 1. : 0.5);
            if ( phi > CORNER_MAX_TURN * M_PI / 180. || !make_corner(phi, curves[k]) || curves[k].tangent > std::min(room_in, room_out) ) {
                pts.erase(pts.begin() + static_cast<long>(k));
                cut++;
                restart = true;
            }
        }
    }

    std::vector<Point> out = { pts.front() };
    for (std::size_t k = 1; k + 1 < pts.size(); k++) {
        const Vector u1 = (pts[k] - pts[k - 1]) / distance(pts[k], pts[k - 1]);
        const Vector u2 = (pts[k + 1] - pts[k]) / distance(pts[k + 1], pts[k]);
        const double side = cross(u1, u2) >= 0. ? 1. : -1.;   // left or right turn
        const double c = u1.x(), s = u1.y();                   // rotation of the local frame
        const Point start = pts[k] - u1 * curves[k].tangent;
        for (const auto& q : curves[k].points) {
            const double y = side * q.y();
            out.push_back(start + Point(c * q.x() - s * y, s * q.x() + c * y));
        }
    }
    out.push_back(pts.back());
    return out;
}

} // namespace

Trajectory::Trajectory (const std::vector<Asterism>& aligned_path, const std::array<double, 3>& start_delays) :
    waypoints(aligned_path) {
    for (int b = 0; b < 3; b++) {
        Track& track = tracks[b];
        for (const auto& asterism : aligned_path) {
            const Point& p = asterism.p[b];
            if ( !track.points.empty() && distance(track.points.back(), p) < 1e-9 )
                continue; // the board does not move in this step (waiting, or already arrived)
            // a point in the middle of a straight line is not a corner
            if ( track.points.size() >= 2 ) {
                const Point& a = track.points[track.points.size() - 2];
                const Point& m = track.points.back();
                if ( std::abs(cross(m - a, p - m)) < 1e-9 && dot(m - a, p - m) > 0. )
                    track.points.pop_back();
            }
            track.points.push_back(p);
        }
        track.corners = static_cast<int>(track.points.size()) - 2;
        track.points = round_corners(track.points, track.cut_corners);
        track.cumulative.assign(1, 0.);
        for (std::size_t k = 1; k < track.points.size(); k++)
            track.cumulative.push_back( track.cumulative.back() + distance(track.points[k - 1], track.points[k]) );
        track.length = track.cumulative.back();
        track.run_time = run_time(track.length, BOARDS_CRUISE_VELOCITY, BOARDS_ACCELERATION);
    }
    set_delays(start_delays);
}

void Trajectory::set_delays (const std::array<double, 3>& start_delays) {
    for (int b = 0; b < 3; b++)
        delays[b] = tracks[b].length > 0. ? start_delays[b] : 0.; // a board that does not move has no delay
}

double Trajectory::travelled (int board, double t) const {
    return run_distance(tracks[board].length, BOARDS_CRUISE_VELOCITY, BOARDS_ACCELERATION, t - delays[board]);
}

Point Trajectory::point_at (int board, double s) const {
    const Track& track = tracks[board];
    if ( track.points.size() == 1 || s <= 0. ) return track.points.front();
    if ( s >= track.length ) return track.points.back();
    const auto it = std::ranges::upper_bound(track.cumulative, s);
    const std::size_t k = static_cast<std::size_t>(it - track.cumulative.begin()); // segment [k-1, k]
    const double segment = track.cumulative[k] - track.cumulative[k - 1];
    const double u = (s - track.cumulative[k - 1]) / segment;
    return track.points[k - 1] + (track.points[k] - track.points[k - 1]) * u;
}

Asterism Trajectory::position (double t) const {
    Asterism a;
    for (int b = 0; b < 3; b++)
        a.p[b] = point_at(b, travelled(b, t));
    return a;
}

std::array<double, 3> Trajectory::speed (double t) const {
    std::array<double, 3> v {};
    for (int b = 0; b < 3; b++)
        v[b] = run_speed(tracks[b].length, BOARDS_CRUISE_VELOCITY, BOARDS_ACCELERATION, t - delays[b]);
    return v;
}

double Trajectory::arrival (int board) const {
    return delays[board] + tracks[board].run_time;
}

double Trajectory::duration () const {
    return std::max({ arrival(0), arrival(1), arrival(2) });
}

// Conservative advancement: at every sample the distance must be >= the threshold. The next sample is taken
// after one board has travelled at most 'spacing' mm, or later if the distance is so large that the two
// boards (relative speed <= 2v) cannot get below the threshold before. Between two samples the real distance
// stays >= threshold - spacing.
bool Trajectory::is_pair_valid (int pair, double delay_i, double delay_j, const Safety& safety) const {
    const int i = PAIRS[pair][0], j = PAIRS[pair][1];
    if ( tracks[i].length <= 0. && tracks[j].length <= 0. )
        return true; // both still: the start position is valid

    Trajectory shifted = *this;  // only the delays of i and j matter for this pair
    shifted.delays[i] = tracks[i].length > 0. ? delay_i : 0.;
    shifted.delays[j] = tracks[j].length > 0. ? delay_j : 0.;
    const double end = std::max(shifted.arrival(i), shifted.arrival(j));
    const double v = BOARDS_CRUISE_VELOCITY;

    Board_set board_set;
    double t = std::min(shifted.delays[i], shifted.delays[j]);
    while ( true ) {
        board_set.teleport(shifted.position(t));
        const double d = board_set.calculate_pair_distance(i, j);
        if ( d < safety.pair[pair] )
            return false;
        if ( t >= end )
            return true;
        t = std::min(end, t + std::max(safety.spacing / v, (d - safety.pair[pair]) / (2. * v)));
    }
}

bool Trajectory::is_fov_valid (int board, const Safety& safety) const {
    if ( safety.fov[board] < 0. || tracks[board].length <= 0. )
        return true;
    const double v = BOARDS_CRUISE_VELOCITY;
    Board_set board_set;
    double t = delays[board];
    while ( true ) {
        board_set.teleport(position(t));
        const double d = board_set.calculate_fov_distance(board);
        if ( d < safety.fov[board] )
            return false;
        if ( t >= arrival(board) )
            return true;
        t = std::min(arrival(board), t + std::max(safety.spacing / v, (d - safety.fov[board]) / v));
    }
}

bool Trajectory::is_valid (const Safety& safety) const {
    for (int b = 0; b < 3; b++)
        if ( ! is_fov_valid(b, safety) )
            return false;
    for (int p = 0; p < 3; p++)
        if ( ! is_pair_valid(p, delays[PAIRS[p][0]], delays[PAIRS[p][1]], safety) )
            return false;
    return true;
}

bool Trajectory::find_delays (const Safety& safety, const std::vector<std::array<double, 3>>& hints, double time_limit) {
    verified = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::microseconds(static_cast<long>(std::min(time_limit, 1e9) * 1000.));
    for (int b = 0; b < 3; b++)
        if ( ! is_fov_valid(b, safety) )
            return false; // the delays cannot help against the FoV

    // The safety of a pair depends only on the DIFFERENCE of the two delays: every difference is checked once
    std::map<std::pair<int, long>, bool> memo;
    auto pair_ok = [&] (int p, const std::array<double, 3>& d) {
        const int i = PAIRS[p][0], j = PAIRS[p][1];
        const double di = tracks[i].length > 0. ? d[i] : 0., dj = tracks[j].length > 0. ? d[j] : 0.;
        const auto key = std::make_pair(p, std::lround((di - dj) * 1000.));
        if ( auto it = memo.find(key); it != memo.end() )
            return it->second;
        const bool ok = is_pair_valid(p, std::max(0., di - dj), std::max(0., dj - di), safety);
        memo[key] = ok;
        return ok;
    };
    auto try_delays = [&] (const std::array<double, 3>& d) {
        for (int p = 0; p < 3; p++)
            if ( ! pair_ok(p, d) )
                return false;
        set_delays(d);
        verified = true;
        return true;
    };

    // 1. the hints, as they are; 2. no delay
    std::vector<std::array<double, 3>> first = hints;
    first.push_back({0., 0., 0.});
    std::ranges::sort(first, {}, [&](const std::array<double, 3>& d) {
        double end = 0.;
        for (int b = 0; b < 3; b++) end = std::max(end, (tracks[b].length > 0. ? d[b] : 0.) + tracks[b].run_time);
        return end;
    });
    for (const auto& d : first)
        if ( try_delays(d) )
            return true;

    // 3. a grid of delays, the fastest combinations first (one moving board always leaves at t = 0)
    const int steps = static_cast<int>(std::lround(DELAY_MAX / DELAY_STEP));
    std::array<int, 3> count {};
    for (int b = 0; b < 3; b++) count[b] = tracks[b].length > 0. ? steps + 1 : 1;
    std::vector<std::pair<double, std::array<double, 3>>> grid;
    for (int a = 0; a < count[0]; a++)
        for (int b = 0; b < count[1]; b++)
            for (int c = 0; c < count[2]; c++) {
                const std::array<double, 3> d = { a * DELAY_STEP, b * DELAY_STEP, c * DELAY_STEP };
                bool someone_at_zero = false;
                double end = 0.;
                for (int k = 0; k < 3; k++) {
                    if ( tracks[k].length > 0. && d[k] == 0. ) someone_at_zero = true;
                    end = std::max(end, d[k] + tracks[k].run_time);
                }
                if ( someone_at_zero )
                    grid.push_back({ end, d });
            }
    std::ranges::stable_sort(grid, {}, [](const auto& e) { return e.first; });
    for (std::size_t k = 0; k < grid.size(); k++) {
        if ( try_delays(grid[k].second) )
            return true;
        if ( (k & 255) == 0 && std::chrono::steady_clock::now() > deadline )
            return false; // time guard
    }

    return false;
}
