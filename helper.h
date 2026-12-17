//
// Created by gionimbus on 7/13/26.
// Geometry (no CGAL) and the constants of the planner.
//

#ifndef PATHFINDER_HELPER_H
#define PATHFINDER_HELPER_H


#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

// ---- Geometry (replaces CGAL) -----------------------------------------------------------------
// Same names and accessors as the CGAL types used by the original code (p.x(), p.y(), polygon.push_back...)

class Point {
public:
    Point () : x_(0.), y_(0.) {}
    Point (double x, double y) : x_(x), y_(y) {}

    double x () const { return x_; }
    double y () const { return y_; }

    Point operator+ (const Point& o) const { return {x_ + o.x_, y_ + o.y_}; }
    Point operator- (const Point& o) const { return {x_ - o.x_, y_ - o.y_}; }
    Point operator* (double s) const { return {x_ * s, y_ * s}; }
    Point operator/ (double s) const { return {x_ / s, y_ / s}; }
    Point& operator+= (const Point& o) { x_ += o.x_; y_ += o.y_; return *this; }
    bool operator== (const Point& o) const { return x_ == o.x_ && y_ == o.y_; }
    bool operator!= (const Point& o) const { return !(*this == o); }

    double squared_length () const { return x_ * x_ + y_ * y_; }
    double length () const { return std::sqrt( squared_length() ); }

private:
    double x_;
    double y_;
};

typedef Point Vector; // a displacement is stored as a Point

inline double dot (const Vector& a, const Vector& b) { return a.x() * b.x() + a.y() * b.y(); }
inline double cross (const Vector& a, const Vector& b) { return a.x() * b.y() - a.y() * b.x(); }
inline double distance (const Point& a, const Point& b) { return (a - b).length(); }

class Polygon {
public:
    void push_back (const Point& p) { vertices.push_back(p); }
    std::size_t size () const { return vertices.size(); }
    const Point& operator[] (std::size_t i) const { return vertices[i]; }
    Point& operator[] (std::size_t i) { return vertices[i]; }
    const Point& next (std::size_t i) const { return vertices[(i + 1) % vertices.size()]; }
    auto begin () { return vertices.begin(); }
    auto end () { return vertices.end(); }
    auto begin () const { return vertices.begin(); }
    auto end () const { return vertices.end(); }

    // Point inside the polygon or on its border (crossing number, with a 1e-6 mm tolerance on the border)
    bool contains (const Point& p) const;

private:
    std::vector<Point> vertices;
};

struct Circle {
    Point center;
    double radius = 0.;
};

// Distance between point p and segment [a, b]
inline double point_segment_distance (const Point& p, const Point& a, const Point& b) {
    const Vector ab = b - a;
    const double len2 = ab.squared_length();
    double t = len2 > 0. ? dot(p - a, ab) / len2 : 0.;
    t = std::clamp(t, 0., 1.);
    return distance(p, a + ab * t);
}

// Distance between segments [a, b] and [c, d] (0 if they cross)
inline double segment_distance (const Point& a, const Point& b, const Point& c, const Point& d) {
    const double d1 = cross(b - a, c - a), d2 = cross(b - a, d - a);
    const double d3 = cross(d - c, a - c), d4 = cross(d - c, b - c);
    if ( ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)) )
        return 0.;
    return std::min({ point_segment_distance(a, c, d), point_segment_distance(b, c, d),
                      point_segment_distance(c, a, b), point_segment_distance(d, a, b) });
}

inline bool Polygon::contains (const Point& p) const {
    bool inside = false;
    const std::size_t n = vertices.size();
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        const Point& a = vertices[i];
        const Point& b = vertices[j];
        if ( point_segment_distance(p, a, b) < 1e-6 )
            return true;
        if ( (a.y() > p.y()) != (b.y() > p.y()) ) {
            const double x = (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x();
            if (p.x() < x)
                inside = !inside;
        }
    }
    return inside;
}

// Real distance between two polygons (0 if they touch, overlap or one contains the other).
// This replaces the buffered polygons of the original: two profiles enlarged by a buffer b intersect
// exactly when their distance is < 2b, so the buffer becomes a distance threshold (exact, no offset).
inline double polygon_distance (const Polygon& a, const Polygon& b) {
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < a.size(); i++)
        for (std::size_t j = 0; j < b.size(); j++) {
            best = std::min(best, segment_distance(a[i], a.next(i), b[j], b.next(j)));
            if (best <= 0.)
                return 0.;
        }
    if ( b.contains(a[0]) || a.contains(b[0]) )
        return 0.;
    return best;
}

// Rotation counter-clockwise around the origin
inline void rotate (Point& point, double angle_radians) {
    const double c = std::cos(angle_radians), s = std::sin(angle_radians);
    point = Point(c * point.x() - s * point.y(), s * point.x() + c * point.y());
}

inline void rotate (Polygon& polygon, double angle_radians) {
    for (auto& vertex : polygon)
        rotate(vertex, angle_radians);
}

// ---- Options and constants --------------------------------------------------------------------

enum class Fov_options {none, fov_small_excluded, fov_large_excluded};
constexpr auto FOV_OPTIONS = Fov_options::none;

constexpr double SIMULATION_TIME_STEP = 0.1; // s
constexpr double TECHNICAL_FIELD_RADIUS = 265.2; // mm

// Safety: the buffer of 10 mm around every profile becomes a distance of 2 * 10 mm between two profiles,
// checked at samples at most SAMPLE_SPACING mm apart: the real distance never goes below
// 2 * buffer - spacing = 5 mm (MIN_CLEARANCE) along the whole motion.
constexpr double BOARD_PROFILE_BUFFER_WIDTH = 10.; // mm
constexpr double MIN_CLEARANCE = 5.; // mm, guaranteed real distance between two profiles

// THE MOTION RULE: every board moves with the same constant speed modulus; it accelerates once at the
// start and decelerates once at the arrival. The only freedom is a delayed start.
constexpr double BOARDS_CRUISE_VELOCITY = 4.; // mm/s
constexpr double BOARDS_ACCELERATION = 20.; // mm/s^2, from PLC_retta.st: maximum along the S ramps at start and arrival
constexpr double BOARDS_JERK = 100.; // mm/s^3, from PLC_retta.st: maximum along the S ramps

// Corners: kept relaxed (radius 8 mm), below the maximum acceleration and jerk of the PLC
constexpr double CORNER_ACCELERATION = 2.; // mm/s^2, centripetal (radius 8 mm)
constexpr double CORNER_JERK = 2.; // mm/s^3, how fast the curvature grows along the clothoids

// Corners: clothoid - arc - clothoid, so that the velocity turns while its modulus stays 4 mm/s.
// Curvature <= a / v^2 (radius 8 mm), sharpness dk/ds = j / v^3. Sharper corners than this are cut.
constexpr double CORNER_SAMPLE_STEP = 0.01; // mm between the samples of a corner curve
constexpr double CORNER_MAX_TURN = 170.; // degrees

// Lattice A*
constexpr double SEARCH_GRID_SIZE = 30.; // mm, one lattice step = 7.5 s at 4 mm/s
constexpr double HEURISTIC_WEIGHT = 1.5;
constexpr double MOVE_TIME_LIMIT = 300.; // ms for the whole planning of one move
constexpr double SEARCH_TIME_LIMIT = 170.; // ms for the A* without pauses (the rest: smoothing and timing)
constexpr int LATTICE_LIMIT = 100; // cells from the start, per axis

// Start delays searched by the timing (Trajectory::find_delays)
constexpr double DELAY_STEP = 0.5; // s
constexpr double DELAY_MAX = 40.; // s


#endif //PATHFINDER_HELPER_H
