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

// buffer_active: the profiles must stay more than 2 * buffer apart (the buffered profiles must not touch);
// otherwise the real profiles must not touch.
bool Board_set::detect_collision (bool buffer_active) const {
    return detect_collision(buffer_active, {true, true, true});
}

bool Board_set::detect_collision (bool buffer_active, const std::array<bool, 3>& active_boards) const {
    const double threshold = buffer_active ? 2. * BOARD_PROFILE_BUFFER_WIDTH : 0.;

    auto pair_collides = [&] (int i, int j) {
        if ( ! active_boards[i] || ! active_boards[j] )
            return false;
        return boards[i].calculate_distance(boards[j]) <= threshold;
    };

    return pair_collides(0, 1) || pair_collides(1, 2) || pair_collides(0, 2);
}

double Board_set::calculate_pair_distance (int i, int j) const {
    return boards[i].calculate_distance(boards[j]);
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

        Option option { aligned, 0., 0. };
        for (int i = 0; i < 3; i++) {
            const double d = boards[i].calculate_distance( aligned.p[i] );
            option.longest = std::max(option.longest, d);
            option.total += d;
        }
        options.push_back(option);
    }

    std::ranges::sort(options, [](const Option& a, const Option& b) {
        if ( std::abs(a.longest - b.longest) > 1e-9 )
            return a.longest < b.longest;
        return a.total < b.total;
    });

    std::vector<Asterism> result;
    for (const auto& option : options)
        result.push_back(option.aligned);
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
    // The start is aligned from home with the minimum total travel, as before (see TODO, question 2)
    Board_set temporary;
    temporary.teleport_home();
    const std::vector<Asterism> start_alignments = temporary.list_alignments(start);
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

void Board_set::step_move (const Asterism& aligned_destination) {
        for (int j = 0; j < 3; j++)
            boards[j].step_move( aligned_destination.p[j] );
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