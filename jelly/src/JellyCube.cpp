#include "JellyCube.hpp"

#include <algorithm>
#include <cmath>

#include "Camera.hpp"

namespace {

constexpr float particleMass = 0.05f;
constexpr float gravity = -9.8f;
constexpr float floorY = 0.f;
constexpr float friction = 0.45f;
constexpr float diagonalFactor = 0.5f;
constexpr float bodyFactor = 0.35f;
constexpr float dragStiffness = 180.f;
constexpr float dragDamping = 6.f;
constexpr float pickRadius = 24.f;

constexpr float roomMin = -5.f;
constexpr float roomMax = 5.f;
constexpr float roomCeiling = 8.f;
constexpr float rampTop = 0.8f;

constexpr float rampSlow = 3.f;

constexpr float contactStiffness = 2500.f;
constexpr float contactDamping = 60.f;
constexpr float contactRadius = 0.08f;

constexpr float crushLimit = 0.5f;
constexpr float crushStiffness = 20.f;

constexpr float selfCollisionDistance = 0.5f;
constexpr float selfCollisionStiffness = 600.f;

constexpr float volumeStiffness = 600.f;

constexpr float sphereFriction = 10.f;

constexpr float glueLength = 0.4f;
constexpr float glueRange = 0.55f;
constexpr float glueStiffness = 25.f;
constexpr float glueDamping = 4.f;
constexpr float glueTrigger = 0.04f;
constexpr float glueBreak = 0.12f;

constexpr float splitCoord = 0.f;
constexpr float halfFactor = 0.5f;
constexpr float springFrictionScale = 0.5f;
constexpr float minLength = 1e-6f;
constexpr float minDistanceEps = 1e-4f;
constexpr float minEdgeLengthSq = 1e-12f;
constexpr float leftoverTime = 1e-6f;
constexpr int neighborStep = 1;
constexpr int faceDiagonalRank = 2;
constexpr int bodyDiagonalRank = 3;
constexpr int spherePasses = 2;
constexpr float particleDrawRadius = 5.f;
const sf::Vector3f fallbackNormal{0.f, 1.f, 0.f};
const sf::Color edgeSpringColor(25, 110, 140);
const sf::Color diagonalSpringColor(90, 160, 180, 70);
const sf::Color pinnedParticleColor(250, 220, 90);
const sf::Color particleColor(235, 110, 70);

sf::Vector3f cross(sf::Vector3f a, sf::Vector3f b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

float dot(sf::Vector3f a, sf::Vector3f b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

float rampHeight(float z) { return (splitCoord - z) / (splitCoord - roomMin) * rampTop; }

bool overSpring(sf::Vector3f p) { return p.x <= splitCoord && p.z <= splitCoord; }

bool overRamp(sf::Vector3f p) { return p.x > splitCoord && p.z <= splitCoord; }

}

JellyCube::JellyCube(sf::Vector3f center, float cubeSize)
    : startCenter(center), size(cubeSize) {
  build();
}

int JellyCube::index(int x, int y, int z) const {
  return x + y * cells + z * cells * cells;
}

// Собирает точки сетки и пружины между соседними точками.
void JellyCube::build() {
  particles.assign(count, Particle{});
  springs.clear();
  restVolume = size * size * size;

  const float step = size / static_cast<float>(cells - 1);
  const float half = size * halfFactor;

  for (int z = 0; z < cells; ++z) {
    for (int y = 0; y < cells; ++y) {
      for (int x = 0; x < cells; ++x) {
        Particle& p = particles[index(x, y, z)];
        p.position = {startCenter.x - half + step * static_cast<float>(x),
                      startCenter.y - half + step * static_cast<float>(y),
                      startCenter.z - half + step * static_cast<float>(z)};
        p.velocity = {0.f, 0.f, 0.f};
        p.force = {0.f, 0.f, 0.f};
        p.pinned = false;
      }
    }
  }

  for (int a = 0; a < count; ++a) {
    for (int b = a + 1; b < count; ++b) {
      const int ax = a % cells;
      const int ay = (a / cells) % cells;
      const int az = a / (cells * cells);
      const int bx = b % cells;
      const int by = (b / cells) % cells;
      const int bz = b / (cells * cells);

      const int dx = std::abs(ax - bx);
      const int dy = std::abs(ay - by);
      const int dz = std::abs(az - bz);
      if (dx > neighborStep || dy > neighborStep || dz > neighborStep) {
        continue;
      }

      // Ребро жёстче, диагонали слабее, чтобы куб не складывался.
      const int rank = dx + dy + dz;
      float factor = 1.f;
      if (rank == faceDiagonalRank) {
        factor = diagonalFactor;
      } else if (rank == bodyDiagonalRank) {
        factor = bodyFactor;
      }

      const sf::Vector3f delta = particles[b].position - particles[a].position;
      const float rest =
          std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
      springs.push_back({a, b, rest, factor});
    }
  }

  dragged = -1;
  topPinned = false;
  springContact = false;
}

void JellyCube::reset() {
  build();
  glued = false;
}

void JellyCube::setStiffness(float value) {
  stiffness = std::max(minStiffness, value);
}

void JellyCube::setDamping(float value) { damping = std::max(0.f, value); }

void JellyCube::setTimeStep(float value) {
  timeStep = std::max(minTimeStep, std::min(maxTimeStep, value));
}

float JellyCube::getStiffness() const { return stiffness; }

float JellyCube::getDamping() const { return damping; }

float JellyCube::getTimeStep() const { return timeStep; }

// Закрепляет верхний слой точек, чтобы куб можно было растянуть.
void JellyCube::setTopPinned(bool pinned) {
  topPinned = pinned;
  for (int i = 0; i < count; ++i) {
    const int y = (i / cells) % cells;
    if (y == cells - 1) {
      particles[i].pinned = pinned;
      if (pinned) {
        particles[i].velocity = {0.f, 0.f, 0.f};
      }
    }
  }
}

bool JellyCube::isTopPinned() const { return topPinned; }

void JellyCube::update(float dt, float& springHeight, float& springVelocity,
                       const SphereCollider& sphere, const JellyCube* other) {
  otherCube = other;
  if (otherCube == nullptr) {
    glued = false;
  }

  // Кадр делится на маленькие шаги timeStep.
  float remaining = dt;
  while (remaining > leftoverTime) {
    const float h = std::min(timeStep, remaining);
    computeForces();
    integrate(h, springHeight, springVelocity, sphere);
    remaining -= h;
  }

  if (springContact) {
    bool touching = false;
    for (const Particle& p : particles) {
      if (!p.pinned && overSpring(p.position) &&
          p.position.y <= springHeight + contactRadius) {
        touching = true;
        break;
      }
    }
    if (!touching) {
      springContact = false;
    }
  }
}

void JellyCube::computeForces() {
  for (Particle& p : particles) {
    p.force = {0.f, 0.f, 0.f};
    if (p.pinned) {
      p.velocity = {0.f, 0.f, 0.f};
      continue;
    }
    p.force.y += particleMass * gravity;                 // F = m g
    p.force -= p.velocity * (damping * particleMass);    // F = -c m v
  }

  // Пружина: F = k s (L - L0) вдоль направления между точками.
  for (const Spring& spring : springs) {
    const Particle& a = particles[spring.a];
    const Particle& b = particles[spring.b];

    const sf::Vector3f delta = b.position - a.position;
    const float length =
        std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
    if (length < minLength) {
      continue;
    }
    const sf::Vector3f direction = delta / length;

    float forceMagnitude =
        stiffness * spring.factor * (length - spring.restLength);
    const float crushLength = spring.restLength * crushLimit;
    if (length < crushLength) {
      forceMagnitude +=
          stiffness * spring.factor * (length - crushLength) * crushStiffness;
    }
    const sf::Vector3f force = direction * forceMagnitude;
    particles[spring.a].force += force;
    particles[spring.b].force -= force;
  }

  // Если точки слишком близко, они расталкиваются.
  const float minDistance =
      size / static_cast<float>(cells - 1) * selfCollisionDistance;
  for (int i = 0; i < count; ++i) {
    for (int j = i + 1; j < count; ++j) {
      const sf::Vector3f delta = particles[j].position - particles[i].position;
      const float distanceSq = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
      if (distanceSq >= minDistance * minDistance) {
        continue;
      }
      const float distance = std::sqrt(distanceSq);
      const sf::Vector3f direction =
          (distance > minDistanceEps) ? delta / distance : fallbackNormal;
      const float push = selfCollisionStiffness * (minDistance - distance);
      particles[i].force -= direction * push;
      particles[j].force += direction * push;
    }
  }

  if (volumeConstraint) {
    applyVolumeForce();
  }

  if (otherCube != nullptr) {
    applyOtherCubeForces();
  }

  // Мышь тянет выбранную точку пружиной к курсору.
  if (dragged >= 0) {
    Particle& p = particles[dragged];
    if (!p.pinned) {
      const sf::Vector3f delta = dragTarget - p.position;
      p.force += delta * dragStiffness - p.velocity * dragDamping;
    }
  }
}

// Объём куба — сумма объёмов маленьких ячеек.
float JellyCube::getVolume() const {
  float volume = 0.f;
  for (int z = 0; z < cells - 1; ++z) {
    for (int y = 0; y < cells - 1; ++y) {
      for (int x = 0; x < cells - 1; ++x) {
        const sf::Vector3f& p000 = particles[index(x, y, z)].position;
        const sf::Vector3f e1 =
            particles[index(x + 1, y, z)].position - p000;
        const sf::Vector3f e2 =
            particles[index(x, y + 1, z)].position - p000;
        const sf::Vector3f e3 =
            particles[index(x, y, z + 1)].position - p000;
        volume += dot(e1, cross(e2, e3));
      }
    }
  }
  return volume;
}

// Если объём уменьшился, давление выталкивает точки наружу.
void JellyCube::applyVolumeForce() {
  const float volume = getVolume();
  const float pressure = volumeStiffness * (restVolume - volume) / restVolume;

  for (int z = 0; z < cells - 1; ++z) {
    for (int y = 0; y < cells - 1; ++y) {
      for (int x = 0; x < cells - 1; ++x) {
        const int i000 = index(x, y, z);
        const sf::Vector3f& p000 = particles[i000].position;
        const sf::Vector3f e1 =
            particles[index(x + 1, y, z)].position - p000;
        const sf::Vector3f e2 =
            particles[index(x, y + 1, z)].position - p000;
        const sf::Vector3f e3 =
            particles[index(x, y, z + 1)].position - p000;

        const sf::Vector3f g1 = cross(e2, e3);
        const sf::Vector3f g2 = cross(e3, e1);
        const sf::Vector3f g3 = cross(e1, e2);

        particles[index(x + 1, y, z)].force += g1 * pressure;
        particles[index(x, y + 1, z)].force += g2 * pressure;
        particles[index(x, y, z + 1)].force += g3 * pressure;
        particles[i000].force -= (g1 + g2 + g3) * pressure;
      }
    }
  }
}

void JellyCube::setVolumeConstraint(bool enabled) {
  volumeConstraint = enabled;
}

bool JellyCube::isVolumeConstraint() const { return volumeConstraint; }

// Столкновение и слипание со вторым кубом.
void JellyCube::applyOtherCubeForces() {
  const float rangeSq = glueRange * glueRange;

  bool touching = false;
  for (const Particle& p : particles) {
    for (const Particle& q : otherCube->particles) {
      const sf::Vector3f delta = q.position - p.position;
      const float distanceSq = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
      if (distanceSq < (glueLength + glueTrigger) * (glueLength + glueTrigger)) {
        touching = true;
        break;
      }
    }
    if (touching) {
      break;
    }
  }
  if (touching) {
    glued = true;
  }
  if (glued) {
    bool apart = true;
    for (const Particle& p : particles) {
      for (const Particle& q : otherCube->particles) {
        const sf::Vector3f delta = q.position - p.position;
        const float distanceSq = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
        if (distanceSq < (glueLength + glueBreak) * (glueLength + glueBreak)) {
          apart = false;
          break;
        }
      }
      if (!apart) {
        break;
      }
    }
    if (apart) {
      glued = false;
    }
  }

  for (Particle& p : particles) {
    if (p.pinned) {
      continue;
    }
    for (const Particle& q : otherCube->particles) {
      const sf::Vector3f delta = q.position - p.position;
      const float distanceSq = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
      if (distanceSq >= rangeSq) {
        continue;
      }
      const float distance = std::sqrt(distanceSq);
      const sf::Vector3f direction =
          (distance > minDistanceEps) ? delta / distance : fallbackNormal;

      const sf::Vector3f relVel = q.velocity - p.velocity;
      const float relSpeed = dot(relVel, direction);

      if (!glued) {
        if (distance < glueLength && relSpeed < 0.f) {
          const float magnitude = -glueStiffness * (glueLength - distance);
          p.force += direction * magnitude;
        }
      } else {
        float magnitude = 0.f;
        if (distance > glueLength) {
          magnitude = glueStiffness * (distance - glueLength);
          magnitude += glueDamping * relSpeed;
        } else if (relSpeed < 0.f) {
          magnitude = -glueStiffness * (glueLength - distance);
        }
        p.force += direction * magnitude;
      }
    }
  }
}

// Полунеявный Эйлер: сначала скорость, потом положение.
void JellyCube::integrate(float h, float& springHeight,
                          float& springVelocity, const SphereCollider& sphere) {
  for (Particle& p : particles) {
    if (p.pinned) {
      continue;
    }
    const sf::Vector3f acceleration = p.force / particleMass;
    p.velocity += acceleration * h;
    p.position += p.velocity * h;
    collideWithSurfaces(p, h, springHeight, springVelocity, sphere);
  }
  collideEdgesWithSphere(sphere);
}

// Если ребро куба вошло в шар, оба конца отодвигаются наружу.
void JellyCube::collideEdgesWithSphere(const SphereCollider& sphere) {
  const float radius = sphere.radius;
  if (radius <= 0.f) {
    return;
  }
  for (int pass = 0; pass < spherePasses; ++pass) {
    for (const Spring& spring : springs) {
      Particle& a = particles[spring.a];
      Particle& b = particles[spring.b];

      const sf::Vector3f ab = b.position - a.position;
      const float lengthSq = dot(ab, ab);
      if (lengthSq < minEdgeLengthSq) {
        continue;
      }
      float t = dot(sphere.center - a.position, ab) / lengthSq;
      t = std::max(0.f, std::min(1.f, t));
      const sf::Vector3f closest = a.position + ab * t;

      const sf::Vector3f delta = closest - sphere.center;
      const float distance = std::sqrt(dot(delta, delta));
      if (distance >= radius) {
        continue;
      }
      const sf::Vector3f normal =
          (distance > minLength) ? delta / distance : fallbackNormal;
      const float depth = radius - distance;

      if (!a.pinned) {
        a.position += normal * depth;
        const float normalSpeed = dot(a.velocity - sphere.velocity, normal);
        if (normalSpeed < 0.f) {
          a.velocity -= normal * normalSpeed;
        }
      }
      if (!b.pinned) {
        b.position += normal * depth;
        const float normalSpeed = dot(b.velocity - sphere.velocity, normal);
        if (normalSpeed < 0.f) {
          b.velocity -= normal * normalSpeed;
        }
      }
    }
  }
}

void JellyCube::collideWithSurfaces(Particle& p, float h,
                                    float& springHeight,
                                    float& springVelocity,
                                    const SphereCollider& sphere) {
  // Горка: точку ставят на склон, скорость в горку убирают, вдоль склона тормозят.
  if (overRamp(p.position)) {
    const float surface = rampHeight(p.position.z);
    if (p.position.y <= surface) {
      p.position.y = surface;
      const float slope = rampTop / (splitCoord - roomMin);
      sf::Vector3f normal{0.f, 1.f, slope};
      const float normalLength =
          std::sqrt(normal.y * normal.y + normal.z * normal.z);
      normal /= normalLength;
      const float normalSpeed = dot(p.velocity, normal);
      if (normalSpeed < 0.f) {
        p.velocity -= normal * normalSpeed;
      }
      const float slow = std::min(1.f, rampSlow * h);
      const sf::Vector3f tangent = p.velocity - normal * dot(p.velocity, normal);
      p.velocity -= tangent * slow;
    }
  } else if (overSpring(p.position)) {
    // Площадка толкает точку вверх, если та оказалась ниже неё.
    if (p.position.y < springHeight) {
      if (!springContact) {
        springContact = true;
        springVelocity = std::min(springVelocity, p.velocity.y);
      }
      const float depth = springHeight - p.position.y;
      const float relVel = p.velocity.y - springVelocity;
      p.velocity.y += (contactStiffness * depth - contactDamping * relVel) * h;
      const float tx = p.velocity.x;
      const float tz = p.velocity.z;
      const float tangentSpeed = std::sqrt(tx * tx + tz * tz);
      if (tangentSpeed > minLength) {
        const float deltaV =
            std::min(tangentSpeed, friction * springFrictionScale * contactDamping * depth * h);
        p.velocity.x -= tx / tangentSpeed * deltaV;
        p.velocity.z -= tz / tangentSpeed * deltaV;
      }
    }
  } else {
    // Обычный пол: точку ставят на y = 0, скорость вниз обнуляют, скольжение тормозит трение.
    if (p.position.y <= floorY) {
      p.position.y = floorY;

      const float impactSpeed = -p.velocity.y;
      if (p.velocity.y < 0.f) {
        p.velocity.y = 0.f;
      }

      const float normalSpeed = std::max(impactSpeed, -gravity * h);

      const float tx = p.velocity.x;
      const float tz = p.velocity.z;
      const float tangentSpeed = std::sqrt(tx * tx + tz * tz);
      if (tangentSpeed > minLength) {
        const float deltaV = std::min(tangentSpeed, friction * normalSpeed);
        p.velocity.x -= tx / tangentSpeed * deltaV;
        p.velocity.z -= tz / tangentSpeed * deltaV;
      }
    }
  }

  if (p.position.x < roomMin) {
    p.position.x = roomMin;
    if (p.velocity.x < 0.f) {
      p.velocity.x = 0.f;
    }
  } else if (p.position.x > roomMax) {
    p.position.x = roomMax;
    if (p.velocity.x > 0.f) {
      p.velocity.x = 0.f;
    }
  }
  if (p.position.z < roomMin) {
    p.position.z = roomMin;
    if (p.velocity.z < 0.f) {
      p.velocity.z = 0.f;
    }
  } else if (p.position.z > roomMax) {
    p.position.z = roomMax;
    if (p.velocity.z > 0.f) {
      p.velocity.z = 0.f;
    }
  }
  if (p.position.y > roomCeiling) {
    p.position.y = roomCeiling;
    if (p.velocity.y > 0.f) {
      p.velocity.y = 0.f;
    }
  }

  // Если точка внутри шара, её выталкивают на поверхность.
  if (sphere.radius > 0.f) {
    const sf::Vector3f delta = p.position - sphere.center;
    const float distanceSq = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
    const float radius = sphere.radius;
    if (distanceSq < radius * radius) {
      const float distance = std::sqrt(distanceSq);
      const sf::Vector3f normal =
          (distance > minLength) ? delta / distance : fallbackNormal;
      p.position = sphere.center + normal * radius;

      const sf::Vector3f relVel = p.velocity - sphere.velocity;
      const float normalSpeed = dot(relVel, normal);
      if (normalSpeed < 0.f) {
        p.velocity -= normal * normalSpeed;
      }
      const sf::Vector3f relAfter = p.velocity - sphere.velocity;
      const sf::Vector3f tangent =
          relAfter - normal * dot(relAfter, normal);
      const float slow = std::min(1.f, sphereFriction * h);
      p.velocity -= tangent * slow;
    }
  }
}

// Ищет ближайшую к мыши незакреплённую точку куба.
int JellyCube::pick(sf::Vector2f mouse, const Camera& camera) const {
  int best = -1;
  float bestDistanceSq = pickRadius * pickRadius;
  for (int i = 0; i < count; ++i) {
    if (particles[i].pinned) {
      continue;
    }
    const sf::Vector2f screen = camera.project(particles[i].position);
    const float dx = mouse.x - screen.x;
    const float dy = mouse.y - screen.y;
    const float distanceSq = dx * dx + dy * dy;
    if (distanceSq < bestDistanceSq) {
      bestDistanceSq = distanceSq;
      best = i;
    }
  }
  return best;
}

void JellyCube::beginDrag(int index) {
  if (index < 0 || index >= count) {
    return;
  }
  dragged = index;
  dragTarget = particles[index].position;
}

void JellyCube::dragTo(sf::Vector2f mouse, const Camera& camera) {
  if (dragged < 0) {
    return;
  }
  dragTarget = camera.followMouse(particles[dragged].position, mouse);
}

void JellyCube::endDrag() { dragged = -1; }

bool JellyCube::dragging() const { return dragged >= 0; }

void JellyCube::draw(sf::RenderWindow& window, const Camera& camera) const {
  sf::VertexArray lines(sf::PrimitiveType::Lines);
  for (const Spring& spring : springs) {
    const sf::Vector3f& a = particles[spring.a].position;
    const sf::Vector3f& b = particles[spring.b].position;
    const sf::Color color = (spring.factor >= 1.f)
                                ? edgeSpringColor
                                : diagonalSpringColor;
    lines.append({camera.project(a), color});
    lines.append({camera.project(b), color});
  }
  window.draw(lines);

  sf::CircleShape dot(particleDrawRadius);
  dot.setOrigin({particleDrawRadius, particleDrawRadius});
  for (const Particle& p : particles) {
    dot.setPosition(camera.project(p.position));
    dot.setFillColor(p.pinned ? pinnedParticleColor : particleColor);
    window.draw(dot);
  }
}
