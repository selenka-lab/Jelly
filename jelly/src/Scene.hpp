#pragma once

#include "Camera.hpp"
#include "JellyCube.hpp"

#include <vector>

struct Floor {
    sf::Color color;
};

// Шар: положение, скорость и цвет.
struct Point {
    sf::Vector3f position;
    sf::Vector3f velocity;
    sf::Color color;
};

// Сцена: камера, пол, два куба, шар и пружинящая площадка.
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
    // Запоминает недавние положения шара, чтобы после броска дать ему скорость.
    struct DragSample {
        sf::Vector3f position;
        float age;
    };

    Point point;
    std::vector<DragSample> dragSamples;
    float springHeight = 0.f;
    float springVelocity = 0.f;
    bool springContact = false;
    bool grabbed = false;
    bool mouseWasPressed = false;
};
