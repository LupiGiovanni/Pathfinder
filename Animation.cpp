//
// Created by gionimbus on 7/18/26.
//

#include <cmath>
#include <cstdio>
#include "Animation.h"
#include "CAD_coordinates.h"
#include "helper.h"

#ifndef PATHFINDER_ASSETS_DIR
#define PATHFINDER_ASSETS_DIR "assets"
#endif

constexpr int BOARD_VERTICES_COUNT = 12;
constexpr int POM_RANGE_VERTICES_COUNT = 4;
constexpr int WINDOW_HEIGHT = 1000;        // the instrument
constexpr int WINDOW_WIDTH = 1000;
constexpr int PANEL_HEIGHT = 300;          // timeline and speed graph below the instrument
constexpr double ASTERISM_CIRCLE_RADIUS = 8.;
constexpr int CONVEX_SHAPES_TRANSPARENCY = 60;
constexpr double PLAYBACK_SPEED = 6.;      // seconds of motion per second of animation
constexpr double END_PAUSE = 1.5;          // seconds of motion shown still at the end, before looping

const sf::Color BOARD_COLORS[3] = { sf::Color(255, 90, 90), sf::Color(90, 230, 90), sf::Color(110, 140, 255) };

Animation::Animation () {
    for (int j = 0; j < 3; j++) {
        boards.push_back( sf::VertexArray(sf::LineStrip, BOARD_VERTICES_COUNT+1) );
        trajectories.push_back( sf::VertexArray(sf::LineStrip) );
        pom_ranges.push_back( sf::ConvexShape(POM_RANGE_VERTICES_COUNT) );
        start_asterism.push_back( sf::CircleShape(ASTERISM_CIRCLE_RADIUS) );
        destination_asterism.push_back( sf::CircleShape(ASTERISM_CIRCLE_RADIUS) );
    }

    setup_pom_ranges();
    setup_fov_large();
    setup_fov_small();
    setup_technical_field();

    font_loaded = font.loadFromFile(std::string(PATHFINDER_ASSETS_DIR) + "/DejaVuSans.ttf");
}

float Animation::convert_to_window_x (double x_coordinate) const {
    return x_coordinate + WINDOW_WIDTH / 2.;
}

float Animation::convert_to_window_y (double y_coordinate) const {
    return -y_coordinate + WINDOW_HEIGHT / 2.;
}

void Animation::setup_pom_ranges () {
    pom_ranges[0].setPoint(0, sf::Vector2f(convert_to_window_x(CAD_coordinates::N0.x()), convert_to_window_y(CAD_coordinates::N0.y())));
    pom_ranges[0].setPoint(1, sf::Vector2f(convert_to_window_x(CAD_coordinates::O0.x()), convert_to_window_y(CAD_coordinates::O0.y())));
    pom_ranges[0].setPoint(2, sf::Vector2f(convert_to_window_x(CAD_coordinates::P0.x()), convert_to_window_y(CAD_coordinates::P0.y())));
    pom_ranges[0].setPoint(3, sf::Vector2f(convert_to_window_x(CAD_coordinates::Q0.x()), convert_to_window_y(CAD_coordinates::Q0.y())));
    pom_ranges[0].setOutlineThickness(0.);
    pom_ranges[0].setFillColor(sf::Color(255, 0, 0, CONVEX_SHAPES_TRANSPARENCY));

    pom_ranges[1].setPoint(0, sf::Vector2f(convert_to_window_x(CAD_coordinates::N1.x()), convert_to_window_y(CAD_coordinates::N1.y())));
    pom_ranges[1].setPoint(1, sf::Vector2f(convert_to_window_x(CAD_coordinates::O1.x()), convert_to_window_y(CAD_coordinates::O1.y())));
    pom_ranges[1].setPoint(2, sf::Vector2f(convert_to_window_x(CAD_coordinates::P1.x()), convert_to_window_y(CAD_coordinates::P1.y())));
    pom_ranges[1].setPoint(3, sf::Vector2f(convert_to_window_x(CAD_coordinates::Q1.x()), convert_to_window_y(CAD_coordinates::Q1.y())));
    pom_ranges[1].setOutlineThickness(0.);
    pom_ranges[1].setFillColor(sf::Color(0, 255, 0, CONVEX_SHAPES_TRANSPARENCY));

    pom_ranges[2].setPoint(0, sf::Vector2f(convert_to_window_x(CAD_coordinates::N2.x()), convert_to_window_y(CAD_coordinates::N2.y())));
    pom_ranges[2].setPoint(1, sf::Vector2f(convert_to_window_x(CAD_coordinates::O2.x()), convert_to_window_y(CAD_coordinates::O2.y())));
    pom_ranges[2].setPoint(2, sf::Vector2f(convert_to_window_x(CAD_coordinates::P2.x()), convert_to_window_y(CAD_coordinates::P2.y())));
    pom_ranges[2].setPoint(3, sf::Vector2f(convert_to_window_x(CAD_coordinates::Q2.x()), convert_to_window_y(CAD_coordinates::Q2.y())));
    pom_ranges[2].setOutlineThickness(0.);
    pom_ranges[2].setFillColor(sf::Color(0, 0, 255, CONVEX_SHAPES_TRANSPARENCY));

    for (auto& it : pom_ranges)
        rotate_clockwise_around_center(it, -90.f);
}

void Animation::setup_fov_large () {
    fov_large.setPointCount(4);
    fov_large.setPoint(0, sf::Vector2f(convert_to_window_x(CAD_coordinates::R0.x()), convert_to_window_y(CAD_coordinates::R0.y())));
    fov_large.setPoint(1, sf::Vector2f(convert_to_window_x(CAD_coordinates::S0.x()), convert_to_window_y(CAD_coordinates::S0.y())));
    fov_large.setPoint(2, sf::Vector2f(convert_to_window_x(CAD_coordinates::T0.x()), convert_to_window_y(CAD_coordinates::T0.y())));
    fov_large.setPoint(3, sf::Vector2f(convert_to_window_x(CAD_coordinates::U0.x()), convert_to_window_y(CAD_coordinates::U0.y())));
    fov_large.setOutlineThickness(0.);
    fov_large.setFillColor(sf::Color(255, 255, 255, CONVEX_SHAPES_TRANSPARENCY));
}

void Animation::setup_fov_small () {
    fov_small.setPointCount(4);
    fov_small.setPoint(0, sf::Vector2f(convert_to_window_x(CAD_coordinates::R1.x()), convert_to_window_y(CAD_coordinates::R1.y())));
    fov_small.setPoint(1, sf::Vector2f(convert_to_window_x(CAD_coordinates::S1.x()), convert_to_window_y(CAD_coordinates::S1.y())));
    fov_small.setPoint(2, sf::Vector2f(convert_to_window_x(CAD_coordinates::T1.x()), convert_to_window_y(CAD_coordinates::T1.y())));
    fov_small.setPoint(3, sf::Vector2f(convert_to_window_x(CAD_coordinates::U1.x()), convert_to_window_y(CAD_coordinates::U1.y())));
    fov_small.setOutlineThickness(0.);
    fov_small.setFillColor(sf::Color(255, 255, 255, CONVEX_SHAPES_TRANSPARENCY));
}

void Animation::setup_technical_field () {
    technical_field.setPointCount(100);
    technical_field.setRadius(TECHNICAL_FIELD_RADIUS);
    technical_field.setOrigin(TECHNICAL_FIELD_RADIUS, TECHNICAL_FIELD_RADIUS);
    technical_field.setPosition(convert_to_window_x(0.), convert_to_window_y(0.));
    technical_field.setOutlineThickness(0.);
    technical_field.setFillColor(sf::Color(255, 255, 255, CONVEX_SHAPES_TRANSPARENCY));
}

void Animation::setup_boards (const Board_set& board_set) {
    std::array<Board, 3> boards_vector = board_set.boards;

    for (int j = 0; j < 3; j++) {
        const Polygon& board_profile = boards_vector[j].profile;

        for (int i = 0; i < BOARD_VERTICES_COUNT; i++)
            boards[j][i].position = sf::Vector2f(convert_to_window_x(board_profile[i].x()), convert_to_window_y(board_profile[i].y()));

        boards[j][BOARD_VERTICES_COUNT].position = boards[j][0].position;
        for (int i = 0; i <= BOARD_VERTICES_COUNT; i++)
            boards[j][i].color = BOARD_COLORS[j];
    }
}

void Animation::setup_start_asterism (const Asterism& asterism) {
    for (int j = 0; j < 3; j++) {
        start_asterism[j].setPointCount(100);
        start_asterism[j].setOrigin(ASTERISM_CIRCLE_RADIUS, ASTERISM_CIRCLE_RADIUS);
        start_asterism[j].setPosition(convert_to_window_x(asterism.p[j].x()), convert_to_window_y(asterism.p[j].y()));
        start_asterism[j].setOutlineThickness(2);
        start_asterism[j].setOutlineColor(sf::Color::Black);
        start_asterism[j].setFillColor(sf::Color::Green);
    }
}

void Animation::setup_destination_asterism (const Asterism& asterism) {
    for (int j = 0; j < 3; j++) {
        destination_asterism[j].setPointCount(100);
        destination_asterism[j].setOrigin(ASTERISM_CIRCLE_RADIUS, ASTERISM_CIRCLE_RADIUS);
        destination_asterism[j].setPosition(convert_to_window_x(asterism.p[j].x()), convert_to_window_y(asterism.p[j].y()));
        destination_asterism[j].setOutlineThickness(2);
        destination_asterism[j].setOutlineColor(sf::Color::Black);
        destination_asterism[j].setFillColor(sf::Color::Red);
    }
}

void Animation::setup_trajectories (const Trajectory& trajectory) {
    // the path every board really follows, corner curves included
    for (int j = 0; j < 3; j++) {
        trajectories[j].clear();
        for (const auto& point : trajectory.get_track(j)) {
            sf::Color c = BOARD_COLORS[j];
            c.a = 170;
            trajectories[j].append(sf::Vertex(sf::Vector2f(convert_to_window_x(point.x()), convert_to_window_y(point.y())), c));
        }
    }
}

void Animation::draw_text (sf::RenderWindow& window, const std::string& text, float x, float y, unsigned size, sf::Color color) {
    if ( !font_loaded )
        return;
    sf::Text t (text, font, size);
    t.setFillColor(color);
    t.setPosition(x, y);
    window.draw(t);
}

void Animation::draw_timeline (sf::RenderWindow& window, const Trajectory& trajectory, double time) {
    const float left = 70.f, right = WINDOW_WIDTH - 30.f;
    const float top = WINDOW_HEIGHT + 10.f;
    const double duration = std::max(trajectory.duration(), 1e-6);
    auto to_x = [&](double t) { return left + static_cast<float>(t / duration) * (right - left); };

    sf::RectangleShape background (sf::Vector2f(WINDOW_WIDTH, PANEL_HEIGHT));
    background.setPosition(0.f, WINDOW_HEIGHT);
    background.setFillColor(sf::Color(25, 25, 30));
    window.draw(background);

    // timeline: grey = waiting at the start (delay), colour = moving, dark = arrived
    for (int j = 0; j < 3; j++) {
        const float y = top + 6.f + j * 22.f;
        const double delay = trajectory.get_delays()[j], arrival = trajectory.arrival(j);
        auto bar = [&](double t0, double t1, sf::Color c) {
            if ( t1 <= t0 ) return;
            sf::RectangleShape r (sf::Vector2f(to_x(t1) - to_x(t0), 14.f));
            r.setPosition(to_x(t0), y);
            r.setFillColor(c);
            window.draw(r);
        };
        bar(0., delay, sf::Color(90, 90, 90));
        bar(delay, arrival, BOARD_COLORS[j]);
        bar(arrival, duration, sf::Color(45, 45, 55));
        char label[64];
        std::snprintf(label, sizeof(label), "Board %d", j);
        draw_text(window, label, 8.f, y - 2.f, 13, BOARD_COLORS[j]);
        std::snprintf(label, sizeof(label), "delay %.1f s  arrival %.1f s", delay, arrival);
        draw_text(window, label, to_x(arrival) > right - 200.f ? left + 4.f : to_x(arrival) + 6.f, y - 2.f, 12, sf::Color(230, 230, 230));
    }

    // speed graph
    const float graph_top = top + 80.f, graph_bottom = WINDOW_HEIGHT + PANEL_HEIGHT - 30.f;
    const double v_max = BOARDS_CRUISE_VELOCITY * 1.25;
    auto to_y = [&](double v) { return graph_bottom - static_cast<float>(v / v_max) * (graph_bottom - graph_top); };

    sf::VertexArray axes (sf::Lines);
    axes.append(sf::Vertex(sf::Vector2f(left, graph_top), sf::Color(150, 150, 150)));
    axes.append(sf::Vertex(sf::Vector2f(left, graph_bottom), sf::Color(150, 150, 150)));
    axes.append(sf::Vertex(sf::Vector2f(left, graph_bottom), sf::Color(150, 150, 150)));
    axes.append(sf::Vertex(sf::Vector2f(right, graph_bottom), sf::Color(150, 150, 150)));
    for (float x = left; x < right; x += 12.f) { // cruise speed, dashed
        axes.append(sf::Vertex(sf::Vector2f(x, to_y(BOARDS_CRUISE_VELOCITY)), sf::Color(200, 200, 120)));
        axes.append(sf::Vertex(sf::Vector2f(std::min(x + 6.f, right), to_y(BOARDS_CRUISE_VELOCITY)), sf::Color(200, 200, 120)));
    }
    window.draw(axes);
    draw_text(window, "|v| [mm/s]", 4.f, graph_top - 4.f, 12, sf::Color(200, 200, 200));
    draw_text(window, "4", left - 16.f, to_y(BOARDS_CRUISE_VELOCITY) - 8.f, 12, sf::Color(200, 200, 120));
    draw_text(window, "0", left - 16.f, graph_bottom - 8.f, 12, sf::Color(200, 200, 200));

    constexpr int SAMPLES = 600;
    for (int j = 0; j < 3; j++) {
        sf::VertexArray line (sf::LineStrip);
        for (int k = 0; k <= SAMPLES; k++) {
            const double t = duration * k / SAMPLES;
            // small vertical offset per board, so that equal speeds stay visible
            line.append(sf::Vertex(sf::Vector2f(to_x(t), to_y(trajectory.speed(t)[j]) - 2.f * j), BOARD_COLORS[j]));
        }
        window.draw(line);
    }

    // cursor of the current time
    sf::VertexArray cursor (sf::Lines);
    cursor.append(sf::Vertex(sf::Vector2f(to_x(time), top), sf::Color::White));
    cursor.append(sf::Vertex(sf::Vector2f(to_x(time), graph_bottom), sf::Color::White));
    window.draw(cursor);

    char label[96];
    std::snprintf(label, sizeof(label), "t = %.1f s / %.1f s", time, trajectory.duration());
    draw_text(window, label, left, graph_bottom + 6.f, 14, sf::Color::White);
}

void Animation::rotate_clockwise_around_center (sf::ConvexShape& shape, float angle_degrees) {
    sf::Vector2f rotation_center(convert_to_window_x(0.), convert_to_window_y(0.));

    sf::Transform t;
    t.rotate(angle_degrees, rotation_center);

    sf::Vector2f new_position = t.transformPoint(shape.getPosition());

    shape.setPosition(new_position);
    shape.rotate(angle_degrees);
}

// The whole drawing in the window, as large as possible and without stretching (black bands on the sides)
static void fit_view (sf::RenderWindow& window, float drawing_width, float drawing_height) {
    const float window_ratio = static_cast<float>(window.getSize().x) / window.getSize().y;
    const float drawing_ratio = drawing_width / drawing_height;
    sf::View view (sf::FloatRect(0.f, 0.f, drawing_width, drawing_height));
    if ( window_ratio > drawing_ratio )
        view.setViewport(sf::FloatRect((1.f - drawing_ratio / window_ratio) / 2.f, 0.f, drawing_ratio / window_ratio, 1.f));
    else
        view.setViewport(sf::FloatRect(0.f, (1.f - window_ratio / drawing_ratio) / 2.f, 1.f, window_ratio / drawing_ratio));
    window.setView(view);
}

void Animation::animate (const Trajectory& trajectory, const std::string& title) {
    if ( trajectory.get_waypoints().empty() ) {
        std::cout << "Warning: attempted to run Animation::animate but the trajectory is empty (" << trajectory.note << ")" << std::endl;
        return;
    }

    // The drawing is always WINDOW_WIDTH x (WINDOW_HEIGHT + PANEL_HEIGHT); the window starts at 90% of the screen
    // height at most and can be resized: the drawing is scaled to fit, without stretching (fit_view)
    const float drawing_width = WINDOW_WIDTH, drawing_height = WINDOW_HEIGHT + PANEL_HEIGHT;
    const float scale = std::min(1.f, 0.9f * sf::VideoMode::getDesktopMode().height / drawing_height);
    sf::RenderWindow window;
    window.create(sf::VideoMode(static_cast<unsigned>(drawing_width * scale), static_cast<unsigned>(drawing_height * scale)),
                  title, sf::Style::Default);
    window.setFramerateLimit(60);
    fit_view(window, drawing_width, drawing_height);

    Board_set temporary;
    setup_start_asterism(trajectory.get_waypoints().front());
    setup_destination_asterism(trajectory.get_waypoints().back());
    setup_trajectories(trajectory);

    double time = 0.;
    double speed = PLAYBACK_SPEED;
    bool paused = false;
    sf::Clock frame_clock;

    while ( window.isOpen() ) {
        sf::Event event;
        while ( window.pollEvent(event) ) {
            if ( event.type == sf::Event::Closed ) {
                window.close();
                return;
            }
            if ( event.type == sf::Event::Resized )
                fit_view(window, drawing_width, drawing_height);
            if ( event.type == sf::Event::KeyPressed ) {
                if ( event.key.code == sf::Keyboard::Right || event.key.code == sf::Keyboard::Escape ) { window.close(); return; }
                if ( event.key.code == sf::Keyboard::Space ) paused = !paused;
                if ( event.key.code == sf::Keyboard::R ) time = 0.;
                if ( event.key.code == sf::Keyboard::Up ) speed *= 1.5;
                if ( event.key.code == sf::Keyboard::Down ) speed /= 1.5;
            }
        }

        const double elapsed = frame_clock.restart().asSeconds();
        if ( !paused && trajectory.verified ) {
            time += elapsed * speed;
            if ( time > trajectory.duration() + END_PAUSE * speed )
                time = 0.;
        }
        const double shown_time = std::min(time, trajectory.duration());

        temporary.teleport(trajectory.position(shown_time));
        setup_boards(temporary);

        window.clear(sf::Color::Black);
        window.draw(technical_field);
        window.draw(fov_large);
        window.draw(fov_small);
        for (int j = 0; j < 3; j++) {
            window.draw(pom_ranges[j]);
            window.draw(trajectories[j]);
            window.draw(boards[j]);
            window.draw(start_asterism[j]);
            window.draw(destination_asterism[j]);
        }
        draw_text(window, title, 10.f, 8.f, 16, sf::Color::White);
        draw_text(window, trajectory.verified ? trajectory.note : "UNSOLVED: " + trajectory.note, 10.f, 30.f, 14,
                  trajectory.verified ? sf::Color(200, 200, 200) : sf::Color(255, 80, 80));
        draw_text(window, "Space pause   Up/Down speed   R restart   Right next move", 10.f, WINDOW_HEIGHT - 24.f, 13, sf::Color(160, 160, 160));
        draw_timeline(window, trajectory, shown_time);
        window.display();
    }
}
