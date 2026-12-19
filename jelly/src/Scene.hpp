#pragma once

#include "Camera.hpp"
#include "JellyCube.hpp"

struct Floor {
    sf::Color color;
};

class Scene {
public:
    explicit Scene(sf::Vector2f screenSize);

    void update(float dt, sf::Vector2f mouse, bool mousePressed);
    void draw(sf::RenderWindow& window);
    void onKeyPressed(sf::Keyboard::Key key);

private:
    Camera camera;
    Floor floor;
    JellyCube cube;
    JellyCube cube2;
    bool cubesGlued = true;
    bool titleDirty = true;
    float springHeight = 0.f;
    float springVelocity = 0.f;
    bool mouseWasPressed = false;
};
