#pragma once

#include "Camera.hpp"
#include "JellyCube.hpp"  

#include <vector>

struct Floor {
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
    // Обработка нажатия клавиши: управление параметрами желейного куба
    void onKeyPressed(sf::Keyboard::Key key);

private:
    Camera camera;
    Floor floor;
    JellyCube cube;          // желейный куб
    JellyCube cube2;         // второй желейный куб (слипается с первым)
    bool cubesGlued = true;  // включено ли слипание кубов (клавиша G)
    bool titleDirty = true;  // нужно ли обновить заголовок окна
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
