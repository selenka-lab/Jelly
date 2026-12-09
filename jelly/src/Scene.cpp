#include "Scene.hpp"

Scene::Scene(sf::Vector2f screenSize)
    : camera({4.f, 5.f, 8.f}, {0.f, 0.f, 0.f}, screenSize) {
    floor.corners[0] = {-5.f, 0.f, -5.f};
    floor.corners[1] = {5.f, 0.f, -5.f};
    floor.corners[2] = {5.f, 0.f, 5.f};
    floor.corners[3] = {-5.f, 0.f, 5.f};
    floor.color = sf::Color(70, 120, 70);
}

void Scene::draw(sf::RenderWindow& window) {
    sf::ConvexShape shape(4);
    for (int i = 0; i < 4; ++i) {
        shape.setPoint(i, camera.project(floor.corners[i]));
    }
    shape.setFillColor(floor.color);
    window.draw(shape);

    const sf::Color lineColor(40, 80, 40);
    const int cells = 10;
    const float minBound = -5.f;
    const float maxBound = 5.f;
    const float step = (maxBound - minBound) / static_cast<float>(cells);

    for (int i = 0; i <= cells; ++i) {
        float coord = minBound + step * static_cast<float>(i);

        sf::Vertex alongZ[2] = {
            {camera.project({coord, 0.f, minBound}), lineColor},
            {camera.project({coord, 0.f, maxBound}), lineColor}
        };
        window.draw(alongZ, 2, sf::PrimitiveType::Lines);

        sf::Vertex alongX[2] = {
            {camera.project({minBound, 0.f, coord}), lineColor},
            {camera.project({maxBound, 0.f, coord}), lineColor}
        };
        window.draw(alongX, 2, sf::PrimitiveType::Lines);
    }
}
