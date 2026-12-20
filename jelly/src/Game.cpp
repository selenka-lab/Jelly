#include "Game.hpp"

#include <optional>

namespace {

constexpr unsigned windowWidth = 1280u;
constexpr unsigned windowHeight = 720u;
constexpr float maxFrameTime = 0.05f;
const sf::Color backgroundColor(150, 180, 200);

}

// Создаёт окно и сцену того же размера.
Game::Game()
    : window(sf::VideoMode({windowWidth, windowHeight}), "Scene"),
      scene(sf::Vector2f(window.getSize())) {}

void Game::run() {
    sf::Clock clock;

    while (window.isOpen()) {
        // Обработка закрытия окна, Esc и клавиш сцены.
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

        // dt — время кадра в секундах, сверху ограничено, чтобы шаг не был слишком большим.
        float dt = clock.restart().asSeconds();
        if (dt > maxFrameTime) {
            dt = maxFrameTime;
        }

        sf::Vector2f mouse(sf::Mouse::getPosition(window));
        bool mousePressed = sf::Mouse::isButtonPressed(sf::Mouse::Button::Left);

        scene.update(dt, mouse, mousePressed);

        window.clear(backgroundColor);
        scene.draw(window);
        window.display();
    }
}
