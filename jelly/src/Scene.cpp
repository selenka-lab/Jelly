#include "Scene.hpp"

#include <sstream>
#include <string>

namespace {

constexpr float roomMin = -5.f;
constexpr float roomMax = 5.f;
constexpr float roomCeiling = 8.f;
constexpr float rampTop = 0.8f;
constexpr float springK = 60.f;
constexpr float springDamp = 5.f;
constexpr float maxSag = 0.7f;
// Радиус мяча в мировых координатах (для столкновения с кубом)
constexpr float ballRadius = 0.15f;

float rampHeight(float z) { return (0.f - z) / (0.f - roomMin) * rampTop; }

}  // namespace

Scene::Scene(sf::Vector2f screenSize)
    : camera({4.f, 5.f, 8.f}, {0.f, 0.f, 0.f}, screenSize),
      cube({-2.5f, 4.f, 2.5f}, 1.2f),
      cube2({1.0f, 4.f, 2.5f}, 1.2f) {
  floor.color = sf::Color(70, 120, 70);
}

void Scene::update(float dt, sf::Vector2f mouse, bool mousePressed) {
  if (mousePressed && !mouseWasPressed) {
    int picked = cube.pick(mouse, camera);
    if (picked >= 0) {
      cube.beginDrag(picked);
    } else {
      cube2.beginDrag(cube2.pick(mouse, camera));
    }
  }
  if (!mousePressed) {
    cube.endDrag();
    cube2.endDrag();
  }
  if (cube.dragging()) {
    cube.dragTo(mouse, camera);
  }
  if (cube2.dragging()) {
    cube2.dragTo(mouse, camera);
  }
  mouseWasPressed = mousePressed;

  JellyCube* cube2Neighbor = cubesGlued ? &cube2 : nullptr;
  JellyCube* cube1Neighbor = cubesGlued ? &cube : nullptr;
  cube.update(dt, springHeight, springVelocity, {}, cube2Neighbor);
  cube2.update(dt, springHeight, springVelocity, {}, cube1Neighbor);

  springVelocity +=
      (-springK * springHeight - springDamp * springVelocity) * dt;
  springHeight += springVelocity * dt;
  if (springHeight < -maxSag) {
    springHeight = -maxSag;
    if (springVelocity < 0.f) {
      springVelocity = 0.f;
    }
  }
  if (springHeight > 0.f) {
    springHeight = 0.f;
    if (springVelocity > 0.f) {
      springVelocity = 0.f;
    }
  }
}

void Scene::draw(sf::RenderWindow& window) {
  auto drawQuad = [&](sf::Vector3f a, sf::Vector3f b, sf::Vector3f c,
                      sf::Vector3f d, sf::Color color) {
    sf::ConvexShape shape(4);
    shape.setPoint(0, camera.project(a));
    shape.setPoint(1, camera.project(b));
    shape.setPoint(2, camera.project(c));
    shape.setPoint(3, camera.project(d));
    shape.setFillColor(color);
    window.draw(shape);
  };

  drawQuad({roomMin, 0.f, roomMin}, {roomMax, 0.f, roomMin},
           {roomMax, roomCeiling, roomMin}, {roomMin, roomCeiling, roomMin},
           sf::Color(80, 100, 120));
  drawQuad({roomMin, 0.f, roomMax}, {roomMin, 0.f, roomMin},
           {roomMin, roomCeiling, roomMin}, {roomMin, roomCeiling, roomMax},
           sf::Color(100, 120, 140, 190));

  drawQuad({roomMin, 0.f, 0.f}, {0.f, 0.f, 0.f}, {0.f, 0.f, roomMax},
           {roomMin, 0.f, roomMax}, floor.color);
  drawQuad({0.f, 0.f, 0.f}, {roomMax, 0.f, 0.f}, {roomMax, 0.f, roomMax},
           {0.f, 0.f, roomMax}, floor.color);
  drawQuad({roomMin, springHeight, roomMin}, {0.f, springHeight, roomMin},
           {0.f, springHeight, 0.f}, {roomMin, springHeight, 0.f},
           sf::Color(55, 150, 175));
  drawQuad({0.f, 0.f, 0.f}, {roomMax, 0.f, 0.f}, {roomMax, rampTop, roomMin},
           {0.f, rampTop, roomMin}, sf::Color(145, 110, 65));

  const sf::Color lineColor(40, 80, 40);
  const int cells = 10;
  const float step = (roomMax - roomMin) / static_cast<float>(cells);

  for (int i = 0; i <= cells; ++i) {
    float coord = roomMin + step * static_cast<float>(i);
    if (coord >= 0.f) {
      sf::Vertex across[2] = {
          {camera.project({roomMin, 0.f, coord}), lineColor},
          {camera.project({roomMax, 0.f, coord}), lineColor}};
      window.draw(across, 2, sf::PrimitiveType::Lines);
    }

    sf::Vertex forward[2] = {
        {camera.project({coord, 0.f, 0.f}), lineColor},
        {camera.project({coord, 0.f, roomMax}), lineColor}};
    window.draw(forward, 2, sf::PrimitiveType::Lines);
  }

  const sf::Color springLine(30, 90, 110);
  for (int i = 0; i <= 4; ++i) {
    float coord = roomMin + (0.f - roomMin) * static_cast<float>(i) / 4.f;
    sf::Vertex alongZ[2] = {
        {camera.project({coord, springHeight, roomMin}), springLine},
        {camera.project({coord, springHeight, 0.f}), springLine}};
    sf::Vertex alongX[2] = {
        {camera.project({roomMin, springHeight, coord}), springLine},
        {camera.project({0.f, springHeight, coord}), springLine}};
    window.draw(alongZ, 2, sf::PrimitiveType::Lines);
    window.draw(alongX, 2, sf::PrimitiveType::Lines);
  }

  const sf::Color roughLine(95, 70, 40);
  for (int i = 0; i <= 5; ++i) {
    float z = roomMin + (0.f - roomMin) * static_cast<float>(i) / 5.f;
    float y = rampHeight(z) + 0.02f;
    sf::Vertex stripe[2] = {{camera.project({0.f, y, z}), roughLine},
                            {camera.project({roomMax, y, z}), roughLine}};
    window.draw(stripe, 2, sf::PrimitiveType::Lines);
  }

  drawQuad({roomMax, 0.f, roomMin}, {roomMax, 0.f, roomMax},
           {roomMax, roomCeiling, roomMax}, {roomMax, roomCeiling, roomMin},
           sf::Color(100, 120, 140, 120));
  drawQuad({roomMin, roomCeiling, roomMin}, {roomMax, roomCeiling, roomMin},
           {roomMax, roomCeiling, roomMax}, {roomMin, roomCeiling, roomMax},
           sf::Color(190, 200, 210, 90));

  const sf::Color edgeColor(230, 235, 240);
  sf::Vector3f corners[8] = {
      {roomMin, 0.f, roomMin},         {roomMax, 0.f, roomMin},
      {roomMax, 0.f, roomMax},         {roomMin, 0.f, roomMax},
      {roomMin, roomCeiling, roomMin}, {roomMax, roomCeiling, roomMin},
      {roomMax, roomCeiling, roomMax}, {roomMin, roomCeiling, roomMax},
  };
  const int edges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
      {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7},
  };
  for (const auto& edge : edges) {
    sf::Vertex line[2] = {{camera.project(corners[edge[0]]), edgeColor},
                          {camera.project(corners[edge[1]]), edgeColor}};
    window.draw(line, 2, sf::PrimitiveType::Lines);
  }

  cube.draw(window, camera);
  cube2.draw(window, camera);

  if (titleDirty) {
    std::ostringstream title;
    title << "Z/X жёсткость  C/V демпфирование  -/= шаг времени"
          << "  T закрепить верх  R сброс  G слипание"
          << " | жёсткость=" << cube.getStiffness()
          << " демпф.=" << cube.getDamping()
          << " шаг=" << cube.getTimeStep()
          << (cube.isTopPinned() ? " | верх закреплён" : "")
          << (cubesGlued ? " | слипание вкл" : " | слипание выкл");
    const std::string text = title.str();
    window.setTitle(sf::String::fromUtf8(text.begin(), text.end()));
    titleDirty = false;
  }
}

void Scene::onKeyPressed(sf::Keyboard::Key key) {
  switch (key) {
    case sf::Keyboard::Key::X:
      cube.setStiffness(cube.getStiffness() * 1.25f);
      cube2.setStiffness(cube.getStiffness());
      break;
    case sf::Keyboard::Key::Z:
      cube.setStiffness(cube.getStiffness() / 1.25f);
      cube2.setStiffness(cube.getStiffness());
      break;
    case sf::Keyboard::Key::V:
      cube.setDamping(cube.getDamping() * 1.25f);
      cube2.setDamping(cube.getDamping());
      break;
    case sf::Keyboard::Key::C:
      cube.setDamping(cube.getDamping() / 1.25f);
      cube2.setDamping(cube.getDamping());
      break;
    case sf::Keyboard::Key::Equal:
    case sf::Keyboard::Key::Add:
      cube.setTimeStep(cube.getTimeStep() * 2.f);
      cube2.setTimeStep(cube.getTimeStep());
      break;
    case sf::Keyboard::Key::Hyphen:
    case sf::Keyboard::Key::Subtract:
      cube.setTimeStep(cube.getTimeStep() / 2.f);
      cube2.setTimeStep(cube.getTimeStep());
      break;
    case sf::Keyboard::Key::T:
      cube.setTopPinned(!cube.isTopPinned());
      cube2.setTopPinned(cube.isTopPinned());
      break;
    case sf::Keyboard::Key::R: {
      const bool pinned = cube.isTopPinned();
      cube.reset();
      cube2.reset();
      cube2.setStiffness(cube.getStiffness());
      cube2.setDamping(cube.getDamping());
      cube2.setTimeStep(cube.getTimeStep());
      if (pinned) {
        cube.setTopPinned(true);
        cube2.setTopPinned(true);
      }
      break;
    }
    case sf::Keyboard::Key::G:
      cubesGlued = !cubesGlued;
      break;
    default:
      break;
  }
  titleDirty = true;
}
