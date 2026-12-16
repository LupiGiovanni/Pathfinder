//
// Created by gionimbus on 7/13/26.
//

#ifndef LITTLE_PROGRAM_HELPER_H
#define LITTLE_PROGRAM_HELPER_H


#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

// Geometry (replaces CGAL). Same names and accessors used by the rest of the code: p.x(), p.y(), polygon.push_back(...)

class Point {
public:
    Point () : x_(0.), y_(0.) {}
    Point (double x, double y) : x_(x), y_(y) {}

    double x () const { return x_; }
    double y () const { return y_; }

    Point operator+ (const Point& other) const { return {x_ + other.x_, y_ + other.y_}; }
    Point operator- (const Point& other) const { return {x_ - other.x_, y_ - other.y_}; }
    Point operator* (double s) const { return {x_ * s, y_ * s}; }
    Point operator/ (double s) const { return {x_ / s, y_ / s}; }
    Point& operator+= (const Point& other) { x_ += other.x_; y_ += other.y_; return *this; }
    bool operator== (const Point& other) const { return x_ == other.x_ && y_ == other.y_; }

    double squared_length () const { return x_ * x_ + y_ * y_; }

private:
    double x_;
    double y_;
};

typedef Point Vector; // a displacement is stored as a Point

class Polygon {
public:
    void push_back (const Point& p) { vertices.push_back(p); }
    std::size_t size () const { return vertices.size(); }
    const Point& operator[] (std::size_t i) const { return vertices[i]; }
    const Point& next (std::size_t i) const { return vertices[(i + 1) % vertices.size()]; }
    auto begin () { return vertices.begin(); }
    auto end () { return vertices.end(); }
    auto begin () const { return vertices.begin(); }
    auto end () const { return vertices.end(); }

    bool contains (const Point& p) const;

private:
    std::vector<Point> vertices;
};

struct Circle {
    Point center;
    double radius = 0.;
};

inline double dot (const Vector& a, const Vector& b) { return a.x() * b.x() + a.y() * b.y(); }
inline double cross (const Vector& a, const Vector& b) { return a.x() * b.y() - a.y() * b.x(); }
inline double distance (const Point& a, const Point& b) { return std::sqrt( (a - b).squared_length() ); }

// Distance between point p and segment [a, b]
inline double point_segment_distance (const Point& p, const Point& a, const Point& b) {
    const Vector ab = b - a;
    const double length_squared = ab.squared_length();
    double t = length_squared > 0. ? dot(p - a, ab) / length_squared : 0.;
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

// Point inside the polygon or on its border (crossing number, 1e-6 mm tolerance on the border)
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
// It replaces the buffered polygons: two profiles enlarged by a buffer b touch exactly when
// their distance is <= 2b, so the buffer becomes a distance threshold (exact also at the corners).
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

enum class Fov_options {none, fov_small_excluded, fov_large_excluded};
constexpr auto FOV_OPTIONS = Fov_options::none;

constexpr double SIMULATION_TIME_STEP = 0.1; // s
constexpr int MAX_ITERATIONS = 10000;
constexpr double TECHNICAL_FIELD_RADIUS = 265.2; // mm
constexpr double BOARD_PROFILE_BUFFER_WIDTH = 10.; // mm
constexpr double MIN_CLEARANCE = 5.; // mm, real distance always kept between two profiles during the motion (see A_star)
constexpr double BOARDS_CRUISE_VELOCITY = 4.; // mm/s
constexpr double DESTINATION_REACHED_TOLERANCE = BOARDS_CRUISE_VELOCITY * SIMULATION_TIME_STEP; // mm

constexpr double SEARCH_GRID_SIZE = 30.; // mm, one cell of the lattice of every board
constexpr long TIE_BREAK = 100;
constexpr long WEIGHT = 2;
constexpr double SEARCH_TIME_LIMIT = 300.; // ms, the A* of one move gives up after this time (empty path)

// Helper functions
// Rotation counter-clockwise around the origin
inline void rotate (Point& point, double angle_radians) {
    const double c = std::cos(angle_radians), s = std::sin(angle_radians);
    point = Point(c * point.x() - s * point.y(), s * point.x() + c * point.y());
}

inline void rotate (Polygon& polygon, double angle_radians) {
    for (auto& vertex : polygon)
        rotate(vertex, angle_radians);
}


#endif //LITTLE_PROGRAM_HELPER_H
