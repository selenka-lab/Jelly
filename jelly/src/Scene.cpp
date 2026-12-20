#include "Scene.hpp"

#include <sstream>
#include <string>

namespace {

constexpr float roomMin = -5.f;
constexpr float roomMax = 5.f;
constexpr float roomCeiling = 8.f;
constexpr float floorY = 0.f;
constexpr float splitCoord = 0.f;
constexpr float rampTop = 0.8f;
constexpr float springK = 60.f;
constexpr float springDamp = 5.f;
constexpr float maxSag = 0.7f;
constexpr float ballRadius = 0.15f;
constexpr float ballDrawRadius = 14.f;
constexpr float ballPickRadius = 24.f;
constexpr float gravity = -9.8f;
constexpr float rampSlide = 4.2f;
constexpr float rampFriction = 8.f;
constexpr float dragMemory = 0.12f;
constexpr float paramStep = 1.25f;
constexpr float timeStepFactor = 2.f;
constexpr int floorCells = 10;
constexpr int springCells = 4;
constexpr int rampStripes = 5;
constexpr float rampStripeLift = 0.02f;

const sf::Vector3f cameraEye{4.f, 5.f, 8.f};
const sf::Vector3f cameraTarget{0.f, 0.f, 0.f};
const sf::Vector3f cubeStart{-2.5f, 4.f, 2.5f};
const sf::Vector3f cube2Start{1.0f, 4.f, 2.5f};
const sf::Vector3f ballStart{2.f, 4.f, 2.f};

const sf::Color floorColor(70, 120, 70);
const sf::Color ballColor(220, 90, 60);
const sf::Color ballGrabbedColor(255, 190, 70);
const sf::Color backWallColor(80, 100, 120);
const sf::Color leftWallColor(100, 120, 140, 190);
const sf::Color rightWallColor(100, 120, 140, 120);
const sf::Color ceilingColor(190, 200, 210, 90);
const sf::Color springPadColor(55, 150, 175);
const sf::Color rampColor(145, 110, 65);
const sf::Color floorLineColor(40, 80, 40);
const sf::Color springLineColor(30, 90, 110);
const sf::Color rampLineColor(95, 70, 40);
const sf::Color roomEdgeColor(230, 235, 240);

// Высота горки: 0 у края z = 0 и 0.8 у стены z = -5.
float rampHeight(float z) { return (splitCoord - z) / (splitCoord - roomMin) * rampTop; }

bool overSpring(sf::Vector3f position) {
  return position.x <= splitCoord && position.z <= splitCoord;
}

bool overRamp(sf::Vector3f position) {
  return position.x > splitCoord && position.z <= splitCoord;
}

}

// Камера смотрит на центр комнаты, кубы и шар стартуют сверху.
Scene::Scene(sf::Vector2f screenSize)
    : camera(cameraEye, cameraTarget, screenSize),
      cube(cubeStart, JellyCube::defaultSize),
      cube2(cube2Start, JellyCube::defaultSize) {
  floor.color = floorColor;

  point.position = ballStart;
  point.velocity = {0.f, 0.f, 0.f};
  point.color = ballColor;
}

void Scene::update(float dt, sf::Vector2f mouse, bool mousePressed) {
  // Захват точки куба мышью.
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

  SphereCollider ball{point.position, point.velocity, ballRadius};
  JellyCube* cube2Neighbor = cubesGlued ? &cube2 : nullptr;
  JellyCube* cube1Neighbor = cubesGlued ? &cube : nullptr;
  cube.update(dt, springHeight, springVelocity, ball, cube2Neighbor);
  cube2.update(dt, springHeight, springVelocity, ball, cube1Neighbor);

  // Шар можно взять, только если мышь рядом с ним на экране.
  sf::Vector2f screenPoint = camera.project(point.position);
  float dx = mouse.x - screenPoint.x;
  float dy = mouse.y - screenPoint.y;
  bool nearPoint =
      !cube.dragging() && !cube2.dragging() &&
      dx * dx + dy * dy < ballPickRadius * ballPickRadius;

  bool wasGrabbed = grabbed;
  if (mousePressed && !mouseWasPressed && nearPoint) {
    grabbed = true;
    dragSamples.clear();
    point.velocity = {0.f, 0.f, 0.f};
  }
  if (!mousePressed) {
    grabbed = false;
  }
  mouseWasPressed = mousePressed;

  if (grabbed) {
    point.position = camera.followMouse(point.position, mouse);
  } else {
    // После броска скорость берётся по последним положениям шара.
    if (wasGrabbed && dragSamples.size() >= 2) {
      const DragSample& oldest = dragSamples.front();
      const DragSample& newest = dragSamples.back();
      float time = oldest.age - newest.age;
      if (time > 0.f) {
        point.velocity = (newest.position - oldest.position) / time;
      }
    }
    dragSamples.clear();

    point.velocity.y += gravity * dt;
    point.position += point.velocity * dt;
  }

  // Площадка сама пружинит: a = -k y - c v.
  springVelocity +=
      (-springK * springHeight - springDamp * springVelocity) * dt;
  springHeight += springVelocity * dt;
  if (springHeight < -maxSag) {
    springHeight = -maxSag;
    if (springVelocity < 0.f) {
      springVelocity = 0.f;
    }
  }
  if (springHeight > floorY) {
    springHeight = floorY;
  }

  // Пока шар на площадке, он едет вместе с ней.
  if (springContact) {
    if (grabbed || !overSpring(point.position)) {
      springContact = false;
    } else {
      point.position.y = springHeight;
      point.velocity.y = springVelocity;
      if (springHeight >= floorY && springVelocity > 0.f) {
        springContact = false;
      }
    }
  } else if (!grabbed && overSpring(point.position) &&
             point.position.y <= springHeight && point.velocity.y <= 0.f) {
    springContact = true;
    springVelocity = point.velocity.y;
    point.position.y = springHeight;
    point.velocity.y = springVelocity;
  }

  if (!springContact && springHeight >= floorY && springVelocity > 0.f) {
    springVelocity = 0.f;
  }

  // Горка: шар ставят на склон, тянут вниз и замедляют трением.
  if (overRamp(point.position)) {
    float surface = rampHeight(point.position.z);
    if (point.position.y <= surface) {
      point.position.y = surface;
      if (point.velocity.y < 0.f) {
        point.velocity.y = 0.f;
      }

      point.velocity.z += rampSlide * dt;

      float slow = rampFriction * dt;
      if (slow > 1.f) {
        slow = 1.f;
      }
      point.velocity.x -= point.velocity.x * slow;
      point.velocity.z -= point.velocity.z * slow;
    }
  } else if (!overSpring(point.position) && point.position.y < floorY) {
    point.position.y = floorY;
    if (point.velocity.y < 0.f) {
      point.velocity.y = 0.f;
    }
  }
  // Стены и потолок не дают шару вылететь из комнаты.
  if (point.position.y > roomCeiling) {
    point.position.y = roomCeiling;
    if (point.velocity.y > 0.f) {
      point.velocity.y = 0.f;
    }
  }
  if (point.position.x < roomMin) {
    point.position.x = roomMin;
    if (point.velocity.x < 0.f) {
      point.velocity.x = 0.f;
    }
  }
  if (point.position.x > roomMax) {
    point.position.x = roomMax;
    if (point.velocity.x > 0.f) {
      point.velocity.x = 0.f;
    }
  }
  if (point.position.z < roomMin) {
    point.position.z = roomMin;
    if (point.velocity.z < 0.f) {
      point.velocity.z = 0.f;
    }
  }
  if (point.position.z > roomMax) {
    point.position.z = roomMax;
    if (point.velocity.z > 0.f) {
      point.velocity.z = 0.f;
    }
  }

  if (grabbed) {
    for (DragSample& sample : dragSamples) {
      sample.age += dt;
    }
    while (!dragSamples.empty() && dragSamples.front().age > dragMemory) {
      dragSamples.erase(dragSamples.begin());
    }
    dragSamples.push_back({point.position, 0.f});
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

  // Стены комнаты.
  drawQuad({roomMin, floorY, roomMin}, {roomMax, floorY, roomMin},
           {roomMax, roomCeiling, roomMin}, {roomMin, roomCeiling, roomMin},
           backWallColor);
  drawQuad({roomMin, floorY, roomMax}, {roomMin, floorY, roomMin},
           {roomMin, roomCeiling, roomMin}, {roomMin, roomCeiling, roomMax},
           leftWallColor);

  // Обычный пол, пружинящая площадка и горка.
  drawQuad({roomMin, floorY, splitCoord}, {splitCoord, floorY, splitCoord},
           {splitCoord, floorY, roomMax}, {roomMin, floorY, roomMax}, floor.color);
  drawQuad({splitCoord, floorY, splitCoord}, {roomMax, floorY, splitCoord},
           {roomMax, floorY, roomMax}, {splitCoord, floorY, roomMax}, floor.color);
  drawQuad({roomMin, springHeight, roomMin}, {splitCoord, springHeight, roomMin},
           {splitCoord, springHeight, splitCoord}, {roomMin, springHeight, splitCoord},
           springPadColor);
  drawQuad({splitCoord, floorY, splitCoord}, {roomMax, floorY, splitCoord},
           {roomMax, rampTop, roomMin}, {splitCoord, rampTop, roomMin}, rampColor);

  const float step = (roomMax - roomMin) / static_cast<float>(floorCells);

  for (int i = 0; i <= floorCells; ++i) {
    float coord = roomMin + step * static_cast<float>(i);
    if (coord >= splitCoord) {
      sf::Vertex across[2] = {
          {camera.project({roomMin, floorY, coord}), floorLineColor},
          {camera.project({roomMax, floorY, coord}), floorLineColor}};
      window.draw(across, 2, sf::PrimitiveType::Lines);
    }

    sf::Vertex forward[2] = {
        {camera.project({coord, floorY, splitCoord}), floorLineColor},
        {camera.project({coord, floorY, roomMax}), floorLineColor}};
    window.draw(forward, 2, sf::PrimitiveType::Lines);
  }

  for (int i = 0; i <= springCells; ++i) {
    float coord = roomMin + (splitCoord - roomMin) * static_cast<float>(i) /
                                static_cast<float>(springCells);
    sf::Vertex alongZ[2] = {
        {camera.project({coord, springHeight, roomMin}), springLineColor},
        {camera.project({coord, springHeight, splitCoord}), springLineColor}};
    sf::Vertex alongX[2] = {
        {camera.project({roomMin, springHeight, coord}), springLineColor},
        {camera.project({splitCoord, springHeight, coord}), springLineColor}};
    window.draw(alongZ, 2, sf::PrimitiveType::Lines);
    window.draw(alongX, 2, sf::PrimitiveType::Lines);
  }

  for (int i = 0; i <= rampStripes; ++i) {
    float z = roomMin + (splitCoord - roomMin) * static_cast<float>(i) /
                            static_cast<float>(rampStripes);
    float y = rampHeight(z) + rampStripeLift;
    sf::Vertex stripe[2] = {{camera.project({splitCoord, y, z}), rampLineColor},
                            {camera.project({roomMax, y, z}), rampLineColor}};
    window.draw(stripe, 2, sf::PrimitiveType::Lines);
  }

  drawQuad({roomMax, floorY, roomMin}, {roomMax, floorY, roomMax},
           {roomMax, roomCeiling, roomMax}, {roomMax, roomCeiling, roomMin},
           rightWallColor);
  drawQuad({roomMin, roomCeiling, roomMin}, {roomMax, roomCeiling, roomMin},
           {roomMax, roomCeiling, roomMax}, {roomMin, roomCeiling, roomMax},
           ceilingColor);

  sf::Vector3f corners[8] = {
      {roomMin, floorY, roomMin},         {roomMax, floorY, roomMin},
      {roomMax, floorY, roomMax},         {roomMin, floorY, roomMax},
      {roomMin, roomCeiling, roomMin}, {roomMax, roomCeiling, roomMin},
      {roomMax, roomCeiling, roomMax}, {roomMin, roomCeiling, roomMax},
  };
  const int edges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
      {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7},
  };
  for (const auto& edge : edges) {
    sf::Vertex line[2] = {{camera.project(corners[edge[0]]), roomEdgeColor},
                          {camera.project(corners[edge[1]]), roomEdgeColor}};
    window.draw(line, 2, sf::PrimitiveType::Lines);
  }

  sf::CircleShape circle(ballDrawRadius);
  circle.setOrigin({ballDrawRadius, ballDrawRadius});
  circle.setPosition(camera.project(point.position));
  circle.setFillColor(grabbed ? ballGrabbedColor : point.color);
  window.draw(circle);

  cube.draw(window, camera);
  cube2.draw(window, camera);

  // В заголовке окна показаны управление и текущие параметры.
  if (titleDirty) {
    std::ostringstream title;
    title << "Z/X жёсткость  C/V демпфирование  -/= шаг времени"
          << "  T закрепить верх  R сброс  G слипание"
          << "  мышь — тянуть  Esc выход"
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

// Z/X — жёсткость, C/V — демпфирование, -/= — шаг, T — верх, R — сброс, G — слипание.
void Scene::onKeyPressed(sf::Keyboard::Key key) {
  switch (key) {
    case sf::Keyboard::Key::X:
      cube.setStiffness(cube.getStiffness() * paramStep);
      cube2.setStiffness(cube.getStiffness());
      break;
    case sf::Keyboard::Key::Z:
      cube.setStiffness(cube.getStiffness() / paramStep);
      cube2.setStiffness(cube.getStiffness());
      break;
    case sf::Keyboard::Key::V:
      cube.setDamping(cube.getDamping() * paramStep);
      cube2.setDamping(cube.getDamping());
      break;
    case sf::Keyboard::Key::C:
      cube.setDamping(cube.getDamping() / paramStep);
      cube2.setDamping(cube.getDamping());
      break;
    case sf::Keyboard::Key::Equal:
    case sf::Keyboard::Key::Add:
      cube.setTimeStep(cube.getTimeStep() * timeStepFactor);
      cube2.setTimeStep(cube.getTimeStep());
      break;
    case sf::Keyboard::Key::Hyphen:
    case sf::Keyboard::Key::Subtract:
      cube.setTimeStep(cube.getTimeStep() / timeStepFactor);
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
      point.position = ballStart;
      point.velocity = {0.f, 0.f, 0.f};
      grabbed = false;
      dragSamples.clear();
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
