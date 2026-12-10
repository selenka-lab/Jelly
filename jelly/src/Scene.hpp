#pragma once

#include "Camera.hpp"

#include <vector>

struct Floor {
    sf::Vector3f corners[4];
    sf::Color color;
};

struct Point {
    sf::Vector3f position;
    sf::Vector3f velocity;
    sf::Color color;
};

class Scene {
public:
    explicit Scene(sf::Vector2f screenSize);

    void update(float dt, sf::Vector2f mouse, bool mousePressed);
    void draw(sf::RenderWindow& window);

private:
    Camera camera;
    Floor floor;
    struct DragSample {
        sf::Vector3f position;
        float age;
    };

    Point point;
    std::vector<DragSample> dragSamples;
    bool grabbed = false;
    bool mouseWasPressed = false;
};
