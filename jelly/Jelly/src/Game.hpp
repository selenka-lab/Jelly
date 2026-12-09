#pragma once

#include "Scene.hpp"

#include <SFML/Graphics.hpp>

class Game {
public:
    Game();

    void run();

private:
    sf::RenderWindow window;
    Scene scene;
};
