#pragma once

#include <SFML/Graphics.hpp>

// Неподвижная камера: переводит 3D-точку на экран и обратно следует за мышью.
class Camera {
public:
    Camera(sf::Vector3f position, sf::Vector3f target, sf::Vector2f screenSize);

    sf::Vector2f project(sf::Vector3f point) const;
    sf::Vector3f followMouse(sf::Vector3f point, sf::Vector2f mouse) const;

private:
    sf::Vector3f position;
    sf::Vector3f right;
    sf::Vector3f up;
    sf::Vector3f forward;
    float focalLength = 1.f;
    sf::Vector2f screenCenter;
};
