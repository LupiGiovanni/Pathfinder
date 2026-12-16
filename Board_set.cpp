//
// Created by gionimbus on 7/13/26.
//

#include <algorithm>
#include "Board_set.h"
#include "CAD_coordinates.h"

Board_set::Board_set () : boards{ Board(Board_type::board_0), Board(Board_type::board_1), Board(Board_type::board_2) }{
    fov_large.push_back(CAD_coordinates::R0);
    fov_large.push_back(CAD_coordinates::S0);
    fov_large.push_back(CAD_coordinates::T0);
    fov_large.push_back(CAD_coordinates::U0);

    fov_small.push_back(CAD_coordinates::R1);
    fov_small.push_back(CAD_coordinates::S1);
    fov_small.push_back(CAD_coordinates::T1);
    fov_small.push_back(CAD_coordinates::U1);

    technical_field.center = Point(0., 0.);
    technical_field.radius = TECHNICAL_FIELD_RADIUS;

    // Note that we do not need to rotate fov_small, fov_large and technical field because they are already aligned
    // with our reference system
}

// buffer_active: the profiles must stay at least 2 * buffer apart (= the original buffered polygons must not
// touch, but measured exactly); otherwise the real profiles must not touch.
bool Board_set::detect_collision (bool buffer_active) const {
    return detect_collision(buffer_active, {true, true, true});
}

bool Board_set::detect_collision (bool buffer_active, const std::array<bool, 3>& active_boards) const {
    const double threshold = buffer_active ? 2. * BOARD_PROFILE_BUFFER_WIDTH : 0.;
    for (const auto& pair : PAIRS) {
        const int i = pair[0], j = pair[1];
        if ( active_boards[i] && active_boards[j] && calculate_pair_distance(i, j) <= threshold )
            return true;
    }
    return false;
}

bool Board_set::detect_vignette_fov_small (bool buffer_active) const {
    const double threshold = buffer_active ? BOARD_PROFILE_BUFFER_WIDTH : 0.;
    for (const auto& board : boards)
        if ( board.calculate_distance(fov_small) <= threshold )
            return true;
    return false;
}

bool Board_set::detect_vignette_fov_large (bool buffer_active) const {
    const double threshold = buffer_active ? BOARD_PROFILE_BUFFER_WIDTH : 0.;
    for (const auto& board : boards)
        if ( board.calculate_distance(fov_large) <= threshold )
            return true;
    return false;
}

double Board_set::calculate_pair_distance (int i, int j) const {
    return boards[i].calculate_distance(boards[j]);
}

double Board_set::calculate_fov_distance (int i) const {
    if constexpr ( FOV_OPTIONS == Fov_options::fov_small_excluded )
        return boards[i].calculate_distance(fov_small);
    if constexpr ( FOV_OPTIONS == Fov_options::fov_large_excluded )
        return boards[i].calculate_distance(fov_large);
    return std::numeric_limits<double>::infinity();
}

Safety Board_set::safety (const Asterism& aligned_start, const Asterism& aligned_destination) {
    Safety s {};
    s.spacing = SEARCH_GRID_SIZE / 2.;

    std::array<double, 3> start_pair {}, start_fov {};
    teleport(aligned_start);
    for (int p = 0; p < 3; p++) start_pair[p] = calculate_pair_distance(PAIRS[p][0], PAIRS[p][1]);
    for (int i = 0; i < 3; i++) start_fov[i] = calculate_fov_distance(i);

    teleport(aligned_destination);
    for (int p = 0; p < 3; p++) {
        const double end = calculate_pair_distance(PAIRS[p][0], PAIRS[p][1]);
        s.pair[p] = std::min({ 2. * BOARD_PROFILE_BUFFER_WIDTH, 0.999 * start_pair[p], 0.999 * end });
        // guarantee = threshold - spacing: 5 mm, or half of a lowered threshold
        const double clearance = std::min(MIN_CLEARANCE, s.pair[p] / 2.);
        s.spacing = std::min(s.spacing, s.pair[p] - clearance);
    }
    for (int i = 0; i < 3; i++) {
        const double end = calculate_fov_distance(i);
        s.fov[i] = -1.;
        if ( FOV_OPTIONS != Fov_options::none && start_fov[i] > 0. && end > 0. ) // a FoV covered at start or goal cannot be avoided
            s.fov[i] = std::min({ BOARD_PROFILE_BUFFER_WIDTH, 0.999 * start_fov[i], 0.999 * end });
    }
    return s;
}

std::vector<Asterism> Board_set::list_alignments (const Asterism& destination) const {
    const std::vector<std::array<int, 3>> permutations = { {0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0} };

    struct Option { Asterism aligned; double longest; double total; };
    std::vector<Option> options;
    Board_set temporary;

    for (const auto& permutation : permutations) {
        Asterism aligned;
        for (int i = 0; i < 3; i++)
            aligned.p[i] = destination.p[ permutation[i] ];

        if ( ! temporary.is_destination_in_range(aligned) )
            continue;
        temporary.teleport(aligned);
        if ( temporary.detect_collision(false) )
            continue;
        if ( FOV_OPTIONS == Fov_options::fov_small_excluded && temporary.detect_vignette_fov_small(false) )
            continue;
        if ( FOV_OPTIONS == Fov_options::fov_large_excluded && temporary.detect_vignette_fov_large(false) )
            continue;

        Option o { aligned, 0., 0. };
        for (int i = 0; i < 3; i++) {
            const double d = boards[i].calculate_distance( aligned.p[i] );
            o.longest = std::max(o.longest, d);
            o.total += d;
        }
        options.push_back(o);
    }

    std::ranges::sort(options, [](const Option& a, const Option& b) {
        if ( std::abs(a.longest - b.longest) > 1e-9 ) return a.longest < b.longest;
        return a.total < b.total;
    });

    std::vector<Asterism> result;
    for (const auto& o : options)
        result.push_back(o.aligned);
    return result;
}

bool Board_set::align (Asterism& destination) {
    const std::vector<Asterism> alignments = list_alignments(destination);
    if ( alignments.empty() )
        return false;
    destination = alignments.front();
    return true;
}

bool Board_set::align (Asterism& start, Asterism& destination) {
    // The start is aligned from home, as in the original (minimum total travel from home)
    Board_set temporary;
    temporary.teleport_home();
    std::vector<Asterism> start_alignments = temporary.list_alignments(start);
    if ( start_alignments.empty() )
        return false;
    start = *std::ranges::min_element(start_alignments, [&](const Asterism& a, const Asterism& b) {
        return temporary.calculate_distance(a) < temporary.calculate_distance(b);
    });

    temporary.teleport(start);
    return temporary.align(destination);
}

double Board_set::calculate_distance (const Asterism& aligned_destination) const {
    double distance = 0;

    for (int i = 0; i < 3; i++)
        distance += boards[i].calculate_distance( aligned_destination.p[i] );

    return distance;
}

void Board_set::teleport (const Asterism& aligned_destination) {
    for (int j = 0; j < 3; j++)
        boards[j].teleport( aligned_destination.p[j] );
}

void Board_set::teleport_home () {
    for (int j = 0; j < 3; j++)
        boards[j].teleport_home();
}

Asterism Board_set::get_position () const {
    return Asterism( std::array<Point, 3>{ boards[0].pom_position, boards[1].pom_position, boards[2].pom_position } );
}

bool Board_set::is_destination_in_range (const Asterism& aligned_destination) const {
    for (int j = 0; j < 3; j++)
        if ( ! boards[j].is_point_in_pom_range( aligned_destination.p[j] ) )
            return false;

    return true;
}

bool Board_set::is_destination_reached (const Asterism& aligned_destination, double tolerance) const {
    for (int j = 0; j < 3; j++)
        if ( ! boards[j].is_destination_reached( aligned_destination.p[j], tolerance) )
            return false;

    return true;
}
