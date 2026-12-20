#include "Camera.hpp"

#include <cmath>

namespace {

constexpr float minDepth = 0.1f;
constexpr float half = 0.5f;
const sf::Vector3f worldUp{0.f, 1.f, 0.f};

float dot(sf::Vector3f a, sf::Vector3f b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

sf::Vector3f cross(sf::Vector3f a, sf::Vector3f b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

sf::Vector3f normalize(sf::Vector3f value) {
  float length = std::sqrt(dot(value, value));
  return value / length;
}

}  // namespace

// Строит оси камеры: взгляд на target, right и up.
Camera::Camera(sf::Vector3f eye, sf::Vector3f target, sf::Vector2f screenSize) {
  position = eye;
  focalLength = screenSize.y;
  screenCenter = screenSize * half;

  forward = normalize(target - position);
  right = normalize(cross(forward, worldUp));
  up = cross(right, forward);
}

// Перспективная проекция: чем дальше точка, тем ближе она к центру экрана.
sf::Vector2f Camera::project(sf::Vector3f point) const {
  sf::Vector3f relative = point - position;
  float x = dot(relative, right);
  float y = dot(relative, up);
  float z = dot(relative, forward);
  if (z < minDepth) {
    z = minDepth;
  }

  float scale = focalLength / z;
  return {screenCenter.x + x * scale, screenCenter.y - y * scale};
}

// Точка остаётся на той же глубине, но переезжает под курсор мыши.
sf::Vector3f Camera::followMouse(sf::Vector3f point, sf::Vector2f mouse) const {
  float z = dot(point - position, forward);
  if (z < minDepth) {
    z = minDepth;
  }

  float x = (mouse.x - screenCenter.x) * z / focalLength;
  float y = (screenCenter.y - mouse.y) * z / focalLength;
  return position + right * x + up * y + forward * z;
}
