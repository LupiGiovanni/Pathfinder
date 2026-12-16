//
// Created by gionimbus on 7/18/26.
//

#ifndef PATHFINDER_ANIMATION_H
#define PATHFINDER_ANIMATION_H

#include <string>
#include <SFML/Graphics.hpp>
#include "Board_set.h"
#include "Trajectory.h"


// Plays a trajectory in time. Below the instrument: the timeline of every board (waiting / moving / arrived)
// and the graph of the speed modulus of the three boards, with the cursor of the current time.
// Keys: Space pause, Up/Down playback speed, R restart, Right arrow or closing the window: next move.
class Animation {
public:
    Animation ();
    void animate (const Trajectory& trajectory, const std::string& title = "");

private:
    std::vector< sf::VertexArray > boards;
    std::vector< sf::VertexArray > trajectories;
    std::vector< sf::ConvexShape > pom_ranges;
    sf::ConvexShape fov_small;
    sf::ConvexShape fov_large;
    sf::CircleShape technical_field;
    std::vector<sf::CircleShape> start_asterism;
    std::vector<sf::CircleShape> destination_asterism;

    sf::Font font;
    bool font_loaded = false;

    float convert_to_window_x (double x_coordinate) const;
    float convert_to_window_y (double y_coordinate) const;

    void setup_pom_ranges ();
    void setup_fov_large ();
    void setup_fov_small ();
    void setup_technical_field ();
    void setup_boards (const Board_set& board_set);
    void setup_start_asterism (const Asterism& asterism);
    void setup_destination_asterism (const Asterism& asterism);
    void setup_trajectories (const Trajectory& trajectory);

    void draw_timeline (sf::RenderWindow& window, const Trajectory& trajectory, double time);
    void draw_text (sf::RenderWindow& window, const std::string& text, float x, float y, unsigned size, sf::Color color);

    void rotate_clockwise_around_center (sf::ConvexShape& shape, float angle_degrees);
};


#endif //PATHFINDER_ANIMATION_H
