#pragma once

#include <SFML/Graphics.hpp>
#include <vector>

class Camera;

struct SphereCollider {
  sf::Vector3f center;
  sf::Vector3f velocity;
  float radius = 0.f;
};

class JellyCube {
 public:
  explicit JellyCube(sf::Vector3f center = {-2.5f, 4.f, 2.5f},
                     float cubeSize = 1.2f);

  void update(float dt, float& springHeight, float& springVelocity,
              const SphereCollider& sphere = SphereCollider{},
              const JellyCube* other = nullptr);
  void draw(sf::RenderWindow& window, const Camera& camera) const;

  void reset();

  void setStiffness(float value);
  void setDamping(float value);
  void setTimeStep(float value);
  float getStiffness() const;
  float getDamping() const;
  float getTimeStep() const;

  void setVolumeConstraint(bool enabled);
  bool isVolumeConstraint() const;
  float getVolume() const;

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
  float timeStep = 1.f / 480.f;
  float restVolume = 0.f;
  bool volumeConstraint = true;
  bool topPinned = false;
  bool springContact = false;

  std::vector<Particle> particles;
  std::vector<Spring> springs;

  int dragged = -1;
  sf::Vector3f dragTarget{};

  const JellyCube* otherCube = nullptr;

  bool glued = false;

  int index(int x, int y, int z) const;
  void build();
  void computeForces();
  void applyVolumeForce();
  void applyOtherCubeForces();
  void integrate(float step, float& springHeight, float& springVelocity,
                 const SphereCollider& sphere);
  void collideWithSurfaces(Particle& p, float step, float& springHeight,
                           float& springVelocity, const SphereCollider& sphere);
  void collideEdgesWithSphere(const SphereCollider& sphere);
};
