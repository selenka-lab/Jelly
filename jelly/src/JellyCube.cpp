#include "JellyCube.hpp"

#include <algorithm>
#include <cmath>

#include "Camera.hpp"

namespace {

constexpr float particleMass =
    0.05f;  // кг: масса одной частицы (64 * 0.05 = 3.2 кг)
constexpr float gravity = -9.8f;   // м/с^2 ось вверхх
constexpr float floorY = 0.f;      // плоскость пола
constexpr float friction = 0.45f;  // коэффициент трения Кулона о пол
constexpr float diagonalFactor =
    0.5f;  // жёсткость диагоналей граней (доля от рёбер)
constexpr float bodyFactor = 0.35f;  // жёсткость пространственных диагоналей
constexpr float substep =
    1.f / 480.f;  // шаг интегрирования для устойчивости системы, с
constexpr float dragStiffness = 180.f;  // Н/м: пружина мыши
constexpr float dragDamping = 6.f;      // Н*с/м: её демпфер
constexpr float pickRadius = 24.f;  // радиус захвата частицы мышью, пикселей

}  // namespace

// Инициализация
JellyCube::JellyCube(sf::Vector3f center, float cubeSize)
    : startCenter(center), size(cubeSize) {
  build();
}

// По формуле складываем координаты в линейный индекс
int JellyCube::index(int x, int y, int z) const {
  return x + y * cells + z * cells * cells;
}

// Заполняем пружинами и частицами
void JellyCube::build() {
  particles.assign(count, Particle{});
  springs.clear();

  // Расстояние между частицами
  const float step = size / static_cast<float>(cells - 1);
  const float half = size * 0.5f;

  // Перебирает все тройки коордиинат, вычисляет линейный номер, берёт частицу в
  // массиве по номеру и даёт ей начальную позицию в 3д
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

  // Построение пружин, перебраем все пары
  for (int a = 0; a < count; ++a) {
    for (int b = a + 1; b < count; ++b) {
      // Распаковка индекса обратно в координаты
      const int ax = a % cells;
      const int ay = (a / cells) % cells;
      const int az = a / (cells * cells);
      const int bx = b % cells;
      const int by = (b / cells) % cells;
      const int bz = b / (cells * cells);

      const int dx = std::abs(ax - bx);
      const int dy = std::abs(ay - by);
      const int dz = std::abs(az - bz);
      if (dx > 1 || dy > 1 || dz > 1) {
        continue;  // не соседи по решётке
      }

      const int rank =
          dx + dy + dz;  // 1 — ребро, 2 — диагональ грани, 3 — пространственная
      // Классифицируем пружиины по манхэттенскому расстоянию
      float factor = 1.f;
      if (rank == 2) {
        factor = diagonalFactor;
      } else if (rank == 3) {
        factor = bodyFactor;
      }

      // По формуле вычисляем длину покоя
      const sf::Vector3f delta = particles[b].position - particles[a].position;
      const float rest =
          std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
      springs.push_back({a, b, rest, factor});
    }
  }

  dragged = -1;
  topPinned = false;
}

// Создание решётки
void JellyCube::reset() { build(); }

// Жёсткость не меньше единицы
void JellyCube::setStiffness(float value) { stiffness = std::max(1.f, value); }

// Без отрицательного демпирования
void JellyCube::setDamping(float value) { damping = std::max(0.f, value); }

float JellyCube::getStiffness() const { return stiffness; }

float JellyCube::getDamping() const { return damping; }

// Запоминаем флаг
void JellyCube::setTopPinned(bool pinned) {
  topPinned = pinned;
  // Если y = 3, то это верхние координаты, мы их закрепляем
  for (int i = 0; i < count; ++i) {
    const int y = (i / cells) % cells;
    if (y == cells - 1) {
      particles[i].pinned = pinned;
      if (pinned) {
        // обнуляем скорость
        particles[i].velocity = {0.f, 0.f, 0.f};
      }
    }
  }
}

bool JellyCube::isTopPinned() const { return topPinned; }

void JellyCube::update(float dt) {
  // Сколько ещё осталось проинтегрировать
  float remaining = dt;
  while (remaining > 1e-6f) {
    const float h = std::min(substep, remaining);
    // на каждом шаге считаем силы и интегрируем
    computeForces();
    integrate(h);
    remaining -= h;
  }
}

// Расчёт всех сил
void JellyCube::computeForces() {
  for (Particle& p : particles) {
    p.force = {0.f, 0.f, 0.f};
    if (p.pinned) {
      p.velocity = {0.f, 0.f, 0.f};
      continue;
    }
    // Гравитация
    p.force.y += particleMass * gravity;
    // Внутреннее демпирование
    p.force -= p.velocity * (damping * particleMass);
  }

  for (const Spring& spring : springs) {
    const Particle& a = particles[spring.a];
    const Particle& b = particles[spring.b];

    // Сколько нужно идти от одной частицы до другой
    const sf::Vector3f delta = b.position - a.position;
    // Длина этого вектора
    const float length =
        std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
    // Защита от деления на ноль
    if (length < 1e-6f) {
      continue;
    }
    const sf::Vector3f direction = delta / length;

    // Закон Гука: сила вдоль связи, пропорциональна её деформации
    const sf::Vector3f force =
        direction * (stiffness * spring.factor * (length - spring.restLength));
    particles[spring.a].force += force;
    particles[spring.b].force -= force;
  }

  // Если тянем частицу - добавляем пружину мыши
  if (dragged >= 0) {
    Particle& p = particles[dragged];
    if (!p.pinned) {
      const sf::Vector3f delta = dragTarget - p.position;
      p.force += delta * dragStiffness - p.velocity * dragDamping;
    }
  }
}

// Шаг интегрирования
void JellyCube::integrate(float h) {
  for (Particle& p : particles) {
    if (p.pinned) {
      continue;
    }
    // Полуявный метод Эйлера
    const sf::Vector3f acceleration = p.force / particleMass;
    p.velocity += acceleration * h;
    p.position += p.velocity * h;
  }
  collideWithFloor(h);
}

// Столкновения с полом
void JellyCube::collideWithFloor(float h) {
  for (Particle& p : particles) {
    if (p.pinned || p.position.y > floorY) {
      continue;
    }
    // не даём провалиться под пол
    p.position.y = floorY;

    // насоклько быстро частица влетела в пол
    const float impactSpeed = -p.velocity.y;
    if (p.velocity.y < 0.f) {
      // неупругий удар: нормальная скорость гасится
      p.velocity.y = 0.f;
    }

    // Нормальный импульс за шаг
    const float normalSpeed = std::max(impactSpeed, -gravity * h);

    // Трение Кулона
    // Тангенциальная скорость
    const float tx = p.velocity.x;
    const float tz = p.velocity.z;
    const float tangentSpeed = std::sqrt(tx * tx + tz * tz);
    if (tangentSpeed > 1e-6f) {
      const float deltaV = std::min(tangentSpeed, friction * normalSpeed);
      p.velocity.x -= tx / tangentSpeed * deltaV;
      p.velocity.z -= tz / tangentSpeed * deltaV;
    }
  }
}

// Выбор частицы под курсором
int JellyCube::pick(sf::Vector2f mouse, const Camera& camera) const {
  // никто не выбран
  int best = -1;
  float bestDistanceSq = pickRadius * pickRadius;
  // закреплённые частицы не тащим
  for (int i = 0; i < count; ++i) {
    if (particles[i].pinned) {
      continue;
    }
    // проецируем 3д в 2д
    const sf::Vector2f screen = camera.project(particles[i].position);
    const float dx = mouse.x - screen.x;
    const float dy = mouse.y - screen.y;
    // квадрат расстояния от курсора до проекции частицы
    const float distanceSq = dx * dx + dy * dy;
    // запоминаем, если ближе предыдущего
    if (distanceSq < bestDistanceSq) {
      bestDistanceSq = distanceSq;
      best = i;
    }
  }
  return best;
}

// Управление перетаскиванием
void JellyCube::beginDrag(int index) {
  if (index < 0 || index >= count) {
    return;
  }
  // Запоминаем, кого тащим
  dragged = index;
  dragTarget = particles[index].position;
}

// Тащим и обновляем 3д и 2д
void JellyCube::dragTo(sf::Vector2f mouse, const Camera& camera) {
  if (dragged < 0) {
    return;
  }
  dragTarget = camera.followMouse(particles[dragged].position, mouse);
}

// Если отпустили
void JellyCube::endDrag() { dragged = -1; }

// Если тащим
bool JellyCube::dragging() const { return dragged >= 0; }

void JellyCube::draw(sf::RenderWindow& window, const Camera& camera) const {
  sf::VertexArray lines(sf::PrimitiveType::Lines);
  for (const Spring& spring : springs) {
    const sf::Vector3f& a = particles[spring.a].position;
    const sf::Vector3f& b = particles[spring.b].position;
    const sf::Color color = (spring.factor >= 1.f)
                                ? sf::Color(25, 110, 140)
                                : sf::Color(90, 160, 180, 70);
    lines.append({camera.project(a), color});
    lines.append({camera.project(b), color});
  }
  window.draw(lines);

  const float radius = 5.f;
  sf::CircleShape dot(radius);
  dot.setOrigin({radius, radius});
  for (const Particle& p : particles) {
    dot.setPosition(camera.project(p.position));
    dot.setFillColor(p.pinned ? sf::Color(250, 220, 90)
                              : sf::Color(235, 110, 70));
    window.draw(dot);
  }
}
