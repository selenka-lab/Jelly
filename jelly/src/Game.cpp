#include "Game.hpp"

#include <optional>

Game::Game()
    : window(sf::VideoMode({1280u, 720u}), "Scene"),
      scene(sf::Vector2f(window.getSize())) {}

void Game::run() {
    while (window.isOpen()) {
        while (const std::optional event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) {
                window.close();
            }
            if (const auto* key = event->getIf<sf::Event::KeyPressed>()) {
                if (key->code == sf::Keyboard::Key::Escape) {
                    window.close();
                }
            }
        }

        window.clear(sf::Color(150, 180, 200));
        scene.draw(window);
        window.display();
    }
}
