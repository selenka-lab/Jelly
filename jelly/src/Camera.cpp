#include "Camera.hpp"

#include <cmath>

namespace {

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

Camera::Camera(sf::Vector3f eye, sf::Vector3f target, sf::Vector2f screenSize) {
  position = eye;
  focalLength = screenSize.y;
  screenCenter = screenSize / 2.f;

  forward = normalize(target - position);
  right = normalize(cross(forward, {0.f, 1.f, 0.f}));
  up = cross(right, forward);
}

sf::Vector2f Camera::project(sf::Vector3f point) const {
  sf::Vector3f relative = point - position;
  float x = dot(relative, right);
  float y = dot(relative, up);
  float z = dot(relative, forward);
  if (z < 0.1f) {
    z = 0.1f;
  }

  float scale = focalLength / z;
  return {screenCenter.x + x * scale, screenCenter.y - y * scale};
}

sf::Vector3f Camera::followMouse(sf::Vector3f point, sf::Vector2f mouse) const {
  float z = dot(point - position, forward);
  if (z < 0.1f) {
    z = 0.1f;
  }

  float x = (mouse.x - screenCenter.x) * z / focalLength;
  float y = (screenCenter.y - mouse.y) * z / focalLength;
  return position + right * x + up * y + forward * z;
}
