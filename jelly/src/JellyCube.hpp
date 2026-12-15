#pragma once

#include <SFML/Graphics.hpp>

#include <vector>

class Camera;

// Желейный куб: решётка 4x4x4 частиц, соединённых пружинами (модель масс и пружин).
class JellyCube {
public:
    explicit JellyCube(sf::Vector3f center = {-2.5f, 4.f, 2.5f}, float cubeSize = 1.2f);

    void update(float dt);
    void draw(sf::RenderWindow& window, const Camera& camera) const;

    void reset();

    void setStiffness(float value);
    void setDamping(float value);
    float getStiffness() const;
    float getDamping() const;

    void setTopPinned(bool pinned);
    bool isTopPinned() const;

    int pick(sf::Vector2f mouse, const Camera& camera) const;
    void beginDrag(int index);
    void dragTo(sf::Vector2f mouse, const Camera& camera);
    void endDrag();
    bool dragging() const;

private:
    struct Particle {
        sf::Vector3f position;
        sf::Vector3f velocity;
        sf::Vector3f force;
        bool pinned = false;
    };

    struct Spring {
        int a;
        int b;
        float restLength;
        float factor;
    };

    static constexpr int cells = 4;
    static constexpr int count = cells * cells * cells;

    sf::Vector3f startCenter;
    float size;
    float stiffness = 60.f;
    float damping = 1.5f;
    bool topPinned = false;

    std::vector<Particle> particles;
    std::vector<Spring> springs;

    int dragged = -1;
    sf::Vector3f dragTarget{};

    int index(int x, int y, int z) const;
    void build();
    void computeForces();
    void integrate(float step);
    void collideWithFloor(float step);
};
