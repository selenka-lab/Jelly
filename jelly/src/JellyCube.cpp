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

// Границы комнаты и поверхности — те же числа, что в Scene.cpp
constexpr float roomMin = -5.f;     // левая/дальняя стена комнаты
constexpr float roomMax = 5.f;      // правая/ближняя стена комнаты
constexpr float roomCeiling = 8.f;  // потолок комнаты
constexpr float rampTop = 2.4f;     // высота рампы у дальней стены

// Шершавая рампа (правый дальний квадрант пола)
constexpr float rampGravityZ = 4.2f;  // м/с^2: ускорение скольжения по склону
constexpr float rampSlow = 8.f;       // 1/с: трение о шершавую рампу

// Контакт с пружинящей площадкой — мягкий (штрафной), чтобы при сильном
// ударе частицы не сминались в один слой и не «взрывались»
constexpr float contactStiffness = 2500.f;  // 1/с^2: отталкивание от площадки
constexpr float contactDamping = 60.f;      // 1/с: гашение удара о площадку
constexpr float contactRadius = 0.08f;      // м: на таком расстоянии куб ещё «касается» площадки

// При сжатии связи сильнее чем вдвое она становится жёстче: куб не мнётся
// «в блин» при сильном ударе и частицы не проскакивают друг через друга
constexpr float crushLimit = 0.5f;      // доля длины покоя, с которой начинается упрочнение
constexpr float crushStiffness = 20.f;  // во сколько раз жёстче сжатая связь

// Самостолкновения: частицы не могут сблизиться ближе половины шага решётки,
// иначе при сильном ударе куб сложился бы «в блин» и частицы проскочили бы
// друг сквозь друга
constexpr float selfCollisionDistance = 0.5f;  // доля шага решётки
constexpr float selfCollisionStiffness = 600.f;  // Н/м: жёсткость расталкивания

// Ограничение изменения объёма: коэффициент «давления» (Па на единицу
// относительного отклонения объёма). Чем больше — тем жёстче куб держит объём
constexpr float volumeStiffness = 600.f;

// Трение о сферу (мяч): доля гасимой касательной скорости за подшаг
constexpr float sphereFriction = 10.f;  // 1/с: скоростное трение о сферу

// «Слипание» двух желейных кубов: частицы разных кубов, оказавшиеся рядом,
// притягиваются друг к другу, как будто между ними пружина-клей. Равновесное
// расстояние равно шагу решётки, поэтому два куба при касании превращаются
// в один общий желейный блок. Если тянуть сильнее — кубы отрываются.
constexpr float glueLength = 0.4f;     // м: равновесное расстояние между частицами разных кубов
constexpr float glueRange = 0.55f;     // м: дальше этого расстояния кубы не чувствуют друг друга
constexpr float glueStiffness = 25.f;  // Н/м: жёсткость «клея»
constexpr float glueDamping = 4.f;     // Н*с/м: демпфер «клея»
// Кубы не тянутся друг к другу, пока не коснулись: до касания они просто
// сталкиваются как упругие тела (расталкивание), и только если проникновение
// стало заметным (соприкосновение), включается притяжение.
constexpr float glueTrigger = 0.04f;   // м: насколько нужно вдавиться, чтобы слипнуться
constexpr float glueBreak = 0.12f;     // м: насколько нужно отойти от равновесного, чтобы отлипнуть

// Векторное произведение (для объёма ячейки и силы давления)
sf::Vector3f cross(sf::Vector3f a, sf::Vector3f b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// Скалярное произведение
float dot(sf::Vector3f a, sf::Vector3f b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

// Высота рампы в точке z (0 при z = 0, rampTop у дальней стены)
float rampHeight(float z) { return (0.f - z) / (0.f - roomMin) * rampTop; }

// Точка над пружинящей площадкой (левый дальний квадрант пола)
bool overSpring(sf::Vector3f p) { return p.x <= 0.f && p.z <= 0.f; }

// Точка над шершавой рампой (правый дальний квадрант пола)
bool overRamp(sf::Vector3f p) { return p.x > 0.f && p.z <= 0.f; }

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
  restVolume = size * size * size;  // объём куба в покое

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
  springContact = false;
}

// Создание решётки
void JellyCube::reset() {
  build();
  glued = false;  // после сброса кубы снова просто падают, пока не коснутся
}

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

void JellyCube::update(float dt, float& springHeight, float& springVelocity,
                       const SphereCollider& sphere, const JellyCube* other) {
  // Запоминаем второй куб для расчёта сил слипания в этом кадре
  otherCube = other;
  if (otherCube == nullptr) {
    glued = false;  // слипание выключено — считаем кубы отлипшими
  }

  // Сколько ещё осталось проинтегрировать
  float remaining = dt;
  while (remaining > 1e-6f) {
    const float h = std::min(substep, remaining);
    // на каждом шаге считаем силы и интегрируем
    computeForces();
    // подшаг интегрирования и столкновений с поверхностями сцены и сферой
    integrate(h, springHeight, springVelocity, sphere);
    remaining -= h;
  }

  // Куб больше не касается площадки (ушёл в стороны, оторвался или прыгает
  // над ней) — сбрасываем признак контакта, чтобы при новом падении снова
  // передать площадке импульс удара.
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
    float forceMagnitude =
        stiffness * spring.factor * (length - spring.restLength);
    // Сильное сжатие (меньше половины длины покоя): связь резко упрочняется,
    // чтобы куб не смялся в один слой и частицы не проскакивали друг через друга
    const float crushLength = spring.restLength * crushLimit;
    if (length < crushLength) {
      forceMagnitude +=
          stiffness * spring.factor * (length - crushLength) * crushStiffness;
    }
    const sf::Vector3f force = direction * forceMagnitude;
    particles[spring.a].force += force;
    particles[spring.b].force -= force;
  }

  // Самостолкновения: не даём частицам сблизиться ближе половины шага
  // решётки, иначе при сильном ударе куб сложится «в блин», а частицы
  // проскочат друг сквозь друга (и куб «взорвётся»)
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
      // если частицы совсем совпали — расталкиваем их по вертикали
      const sf::Vector3f direction =
          (distance > 1e-4f) ? delta / distance : sf::Vector3f{0.f, 1.f, 0.f};
      const float push = selfCollisionStiffness * (minDistance - distance);
      particles[i].force -= direction * push;
      particles[j].force += direction * push;
    }
  }

  // Ограничение изменения объёма: давление не даёт кубу сжаться или
  // растянуться сильнее, чем положено
  if (volumeConstraint) {
    applyVolumeForce();
  }

  // Взаимодействие со вторым кубом: слипание при касании
  if (otherCube != nullptr) {
    applyOtherCubeForces();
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

// Текущий объём куба: сумма объёмов 3x3x3 ячеек решётки.
// Объём ячейки — скалярное тройное произведение трёх её рёбер (e1 · (e2 × e3)).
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

// Ограничение изменения объёма (метод штрафа через давление).
// Если объём стал меньше начального (куб сжали), частицы получают силы
// по направлению градиента объёма — куб «распирает» изнутри; если больше —
// силы стягивают его обратно.
// Градиент объёма ячейки по её рёбрам: dV/de1 = e2 × e3, dV/de2 = e3 × e1,
// dV/de3 = e1 × e2; e1 = p(x+1,y,z) - p(x,y,z) и т. д.
void JellyCube::applyVolumeForce() {
  const float volume = getVolume();
  // давление: > 0 — распирать наружу, < 0 — стягивать внутрь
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

        // градиенты объёма по рёбрам ячейки
        const sf::Vector3f g1 = cross(e2, e3);  // dV/de1
        const sf::Vector3f g2 = cross(e3, e1);  // dV/de2
        const sf::Vector3f g3 = cross(e1, e2);  // dV/de3

        // ребро e1 соединяет углы (x,y,z) и (x+1,y,z): +g1 дальнему, -g1 ближнему
        particles[index(x + 1, y, z)].force += g1 * pressure;
        particles[index(x, y + 1, z)].force += g2 * pressure;
        particles[index(x, y, z + 1)].force += g3 * pressure;
        particles[i000].force -= (g1 + g2 + g3) * pressure;
      }
    }
  }
}

// Включить/выключить ограничение объёма (для демонстрации влияния)
void JellyCube::setVolumeConstraint(bool enabled) {
  volumeConstraint = enabled;
}

bool JellyCube::isVolumeConstraint() const { return volumeConstraint; }

// Слипание двух желейных кубов.
// Каждая частица этого куба проверяет частицы второго куба. Если какая-то
// частица второго куба ближе glueRange, между ними действует пружина-клей:
// F = k·(d − glueLength) + c·(v_отн·n). При d < glueLength она отталкивает
// (не даёт провалиться друг в друга), при d > glueLength — притягивает к
// равновесному расстоянию glueLength (≈ шаг решётки): кубы «срастаются» в
// один блок. Действие симметрично: тот же расчёт делает второй куб, поэтому
// суммарный импульс сохраняется.
void JellyCube::applyOtherCubeForces() {
  const float rangeSq = glueRange * glueRange;

  // 1. Сначала выясняем, касаются ли кубы вообще: есть ли частицы разных
  // кубов ближе glueLength + glueTrigger. До касания кубы только
  // сталкиваются (расталкивание), а слипание не включается.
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
    glued = true;  // коснулись — теперь держимся
  }
  // Если кубы разошлись далеко от равновесного расстояния — отлипаем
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

  // 2. Силы между частицами разных кубов.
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
          (distance > 1e-4f) ? delta / distance : sf::Vector3f{0.f, 1.f, 0.f};

      const sf::Vector3f relVel = q.velocity - p.velocity;
      const float relSpeed = dot(relVel, direction);  // <0: частицы сближаются

      if (!glued) {
        // Кубы ещё не слиплись: они просто сталкиваются, как упругие тела.
        // Расталкивание только пока частицы сближаются (односторонняя
        // связь), чтобы не «приклеивать» на расстоянии и не мешать разойтись.
        if (distance < glueLength && relSpeed < 0.f) {
          const float magnitude = -glueStiffness * (glueLength - distance);
          p.force += direction * magnitude;
        }
      } else {
        // Кубы слиплись: пружина-клей тянет к равновесной длине glueLength
        // (≈ шаг решётки) и гасит колебания; при сжатии сильнее glueLength
        // отталкивает, но только пока частицы сближаются.
        float magnitude = 0.f;
        if (distance > glueLength) {
          // притяжение к равновесной длине
          magnitude = glueStiffness * (distance - glueLength);
          magnitude += glueDamping * relSpeed;  // демпфер гасит колебания
        } else if (relSpeed < 0.f) {
          // расталкивание, но только если они ещё сближаются
          magnitude = -glueStiffness * (glueLength - distance);
        }
        p.force += direction * magnitude;
      }
    }
  }
}

// Шаг интегрирования
void JellyCube::integrate(float h, float& springHeight,
                          float& springVelocity, const SphereCollider& sphere) {
  for (Particle& p : particles) {
    if (p.pinned) {
      continue;
    }
    // Полуявный метод Эйлера
    const sf::Vector3f acceleration = p.force / particleMass;
    p.velocity += acceleration * h;
    p.position += p.velocity * h;
    // Столкновения с поверхностями: частица проверяется сразу после
    // смещения, пока ход шага не увеличен в 8 раз (substep = 1/480 с)
    collideWithSurfaces(p, h, springHeight, springVelocity, sphere);
  }
  // Рёбра куба тоже не должны пропускать сферу внутрь
  collideEdgesWithSphere(sphere);
}

// Столкновение сферы с рёбрами (пружинами) куба. Одной проверки частиц
// мало: шар радиусом меньше шага решётки может пролететь сквозь грань между
// частицами, поэтому дополнительно проверяем ближайшую точку каждого ребра
// к центру сферы и выталкиваем концы ребра наружу.
void JellyCube::collideEdgesWithSphere(const SphereCollider& sphere) {
  const float radius = sphere.radius;
  if (radius <= 0.f) {
    return;
  }
  // Два прохода: после выталкивания одного ребра частицы сдвигаются, и
  // соседние рёбра могут остаться чуть внутри сферы
  for (int pass = 0; pass < 2; ++pass) {
    for (const Spring& spring : springs) {
      Particle& a = particles[spring.a];
      Particle& b = particles[spring.b];

      const sf::Vector3f ab = b.position - a.position;
      const float lengthSq = dot(ab, ab);
      if (lengthSq < 1e-12f) {
        continue;
      }
      // ближайшая к центру сферы точка на отрезке [a; b]
      float t = dot(sphere.center - a.position, ab) / lengthSq;
      t = std::max(0.f, std::min(1.f, t));
      const sf::Vector3f closest = a.position + ab * t;

      const sf::Vector3f delta = closest - sphere.center;
      const float distance = std::sqrt(dot(delta, delta));
      if (distance >= radius) {
        continue;
      }
      const sf::Vector3f normal =
          (distance > 1e-6f) ? delta / distance : sf::Vector3f{0.f, 1.f, 0.f};
      const float depth = radius - distance;

      // выталкиваем оба конца ребра наружу от сферы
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

// Столкновения одной частицы со всеми поверхностями сцены:
// пол, шершавая рампа, пружинящая площадка (у неё общие на весь куб
// springHeight и springVelocity), стены и потолок комнаты, сфера-мяч.
void JellyCube::collideWithSurfaces(Particle& p, float h,
                                    float& springHeight,
                                    float& springVelocity,
                                    const SphereCollider& sphere) {
  if (overRamp(p.position)) {
    // --- Шершавая рампа: наклонная плоскость, высота зависит от z ---
    const float surface = rampHeight(p.position.z);
    if (p.position.y <= surface) {
      // не даём провалиться ниже поверхности
      p.position.y = surface;
      // неупругий удар: нормальная скорость гасится
      if (p.velocity.y < 0.f) {
        p.velocity.y = 0.f;
      }
      // Шершавая поверхность: подталкивает вниз по склону (к z = 0) ...
      p.velocity.z += rampGravityZ * h;
      // ... и тормозит скольжение (аналог slow = 8 * dt у шара)
      const float slow = std::min(1.f, rampSlow * h);
      p.velocity.x -= p.velocity.x * slow;
      p.velocity.z -= p.velocity.z * slow;
    }
  } else if (overSpring(p.position)) {
    // --- Пружинящая площадка: подвижная горизонтальная плоскость на высоте
    // springHeight. Контакт мягкий: частицу отталкивает вверх сила,
    // пропорциональная глубине проникновения, поэтому даже при сильном ударе
    // куб сжимается, но не складывается в один слой и не «взрывается».
    if (p.position.y < springHeight) {
      // Первое касание: передаём площадке скорость удара вниз, как шару
      // в Scene::update. Дальше площадка колеблется по своему уравнению,
      // а куб получает от неё отталкивание через мягкий контакт ниже.
      if (!springContact) {
        springContact = true;
        springVelocity = std::min(springVelocity, p.velocity.y);
      }
      const float depth = springHeight - p.position.y;  // глубина проникновения
      const float relVel = p.velocity.y - springVelocity;  // скорость относительно площадки
      // отталкивание от площадки: пружина + демпфер
      p.velocity.y += (contactStiffness * depth - contactDamping * relVel) * h;
      // горизонтальное трение о площадку (слабое, как у пола)
      const float tx = p.velocity.x;
      const float tz = p.velocity.z;
      const float tangentSpeed = std::sqrt(tx * tx + tz * tz);
      if (tangentSpeed > 1e-6f) {
        const float deltaV = std::min(tangentSpeed, friction * 0.5f * contactDamping * depth * h);
        p.velocity.x -= tx / tangentSpeed * deltaV;
        p.velocity.z -= tz / tangentSpeed * deltaV;
      }
    }
  } else {
    // --- Обычный пол: трение Кулона, как было ---
    if (p.position.y <= floorY) {
      p.position.y = floorY;

      // насколько быстро частица влетела в пол
      const float impactSpeed = -p.velocity.y;
      if (p.velocity.y < 0.f) {
        // неупругий удар: нормальная скорость гасится
        p.velocity.y = 0.f;
      }

      // Нормальный импульс за шаг: скорость удара либо вес, давящий на пол
      const float normalSpeed = std::max(impactSpeed, -gravity * h);

      // Трение Кулона: тангенциальная скорость уменьшается не больше mu * v_n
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

  // --- Стены и потолок: куб не вылетает за границы комнаты ---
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

  // --- Сфера-препятствие (мяч): частица не может оказаться внутри шара ---
  if (sphere.radius > 0.f) {
    const sf::Vector3f delta = p.position - sphere.center;
    const float distanceSq = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
    const float radius = sphere.radius;
    if (distanceSq < radius * radius) {
      const float distance = std::sqrt(distanceSq);
      // нормаль от центра сферы к частице (если совпали — вверх)
      const sf::Vector3f normal =
          (distance > 1e-6f) ? delta / distance : sf::Vector3f{0.f, 1.f, 0.f};
      // выталкиваем частицу на поверхность сферы
      p.position = sphere.center + normal * radius;

      // скорость частицы относительно сферы
      const sf::Vector3f relVel = p.velocity - sphere.velocity;
      const float normalSpeed = dot(relVel, normal);
      if (normalSpeed < 0.f) {
        // нормальная составляющая относительно сферы гасится (неупругий удар)
        p.velocity -= normal * normalSpeed;
      }
      // трение о сферу: гасим касательную скорость относительно сферы
      const sf::Vector3f relAfter = p.velocity - sphere.velocity;
      const sf::Vector3f tangent =
          relAfter - normal * dot(relAfter, normal);
      const float slow = std::min(1.f, sphereFriction * h);
      p.velocity -= tangent * slow;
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
