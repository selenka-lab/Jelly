#pragma once

#include "Scene.hpp"

#include <SFML/Graphics.hpp>

// Окно и главный цикл: события, обновление сцены и отрисовка.
class Game {
public:
    Game();

    void run();

private:
    sf::RenderWindow window;
    Scene scene;
};
