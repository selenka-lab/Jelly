#pragma once

#include "Camera.hpp"

struct Floor {
    sf::Vector3f corners[4];
    sf::Color color;
};

class Scene {
public:
    explicit Scene(sf::Vector2f screenSize);

    void draw(sf::RenderWindow& window);

private:
    Camera camera;
    Floor floor;
};
