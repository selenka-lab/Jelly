#include "Game.hpp"

#include <optional>

Game::Game()
    : window(sf::VideoMode({1280u, 720u}), "Scene"),
      scene(sf::Vector2f(window.getSize())) {}

void Game::run() {
    sf::Clock clock;

    while (window.isOpen()) {
        while (const std::optional event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) {
                window.close();
            }
            if (const auto* key = event->getIf<sf::Event::KeyPressed>()) {
                if (key->code == sf::Keyboard::Key::Escape) {
                    window.close();
                }
                scene.onKeyPressed(key->code);
            }
        }

        float dt = clock.restart().asSeconds();
        if (dt > 0.05f) {
            dt = 0.05f;
        }

        sf::Vector2f mouse(sf::Mouse::getPosition(window));
        bool mousePressed = sf::Mouse::isButtonPressed(sf::Mouse::Button::Left);

        scene.update(dt, mouse, mousePressed);

        window.clear(sf::Color(150, 180, 200));
        scene.draw(window);
        window.display();
    }
}
