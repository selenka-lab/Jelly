#pragma once

#include <SFML/Graphics.hpp>
#include <vector>
// Жёсткость - насколько сильно пружна сопротивляется растяжению или сжатию
// Демпирование - насколько быстро гасятся колебания

// Объявляем класс, чтобы использовать его в методах
class Camera;

// Сфера-препятствие для куба (например, мяч в сцене). Куб сталкивается с ней
// как с шаром: частицы не могут оказаться внутри сферы
struct SphereCollider {
  sf::Vector3f center;    // центр сферы
  sf::Vector3f velocity;  // скорость сферы
  float radius = 0.f;     // радиус; 0 — сферы нет
};

// Желейный куб: решётка 4x4x4 частиц, соединённых пружинами (модель масс и
// пружин)
class JellyCube {
 public:
  // Запрещаем неявное преобразование, устанавливаем центр и размер
  explicit JellyCube(sf::Vector3f center = {-2.5f, 4.f, 2.5f},
                     float cubeSize = 1.2f);

  // шаг симуляции (для посчётов сил, столкновений)
  // springHeight и springVelocity — состояние пружинящей площадки из сцены
  // (высота и скорость), куб их читает и толкает площадку вниз при ударе
  // sphere — сфера-препятствие (мяч в сцене); если radius == 0, сферы нет
  // other — второй желейный куб: с ним куб сталкивается и слипается
  void update(float dt, float& springHeight, float& springVelocity,
              const SphereCollider& sphere = SphereCollider{},
              const JellyCube* other = nullptr);
  // отрисовка
  void draw(sf::RenderWindow& window, const Camera& camera) const;

  // Возврат в исходное состояние
  void reset();

  // Сеттеры и геттеры жёсткости и демпирования
  void setStiffness(float value);
  void setDamping(float value);
  float getStiffness() const;
  float getDamping() const;

  // Ограничение изменения объёма (включить/выключить, для демонстрации)
  void setVolumeConstraint(bool enabled);
  bool isVolumeConstraint() const;
  // Текущий объём куба (м^3) — для проверки и отчёта
  float getVolume() const;

  // Закрепление верхних вершин
  void setTopPinned(bool pinned);
  bool isTopPinned() const;

  // Захват мышью
  int pick(sf::Vector2f mouse, const Camera& camera) const;
  void beginDrag(int index);
  void dragTo(sf::Vector2f mouse, const Camera& camera);
  void endDrag();
  bool dragging() const;

 private:
  // Структура частиц
  struct Particle {
    sf::Vector3f position;
    sf::Vector3f velocity;
    sf::Vector3f force;   // накопленная сила
    bool pinned = false;  // закреплена ли частица
  };

  // Структура пружины
  struct Spring {
    int a;             // первая частица
    int b;             // вторая частица
    float restLength;  // длина покоя
    float factor;      // множитель жёсткости
  };

  // Решётка
  // Член класса, который принадлежит каждому экземпляру
  static constexpr int cells = 4;
  static constexpr int count = cells * cells * cells;

  // Центр, жёсткость, затухание
  sf::Vector3f startCenter;
  float size;
  float stiffness = 60.f;
  float damping = 1.5f;
  float restVolume = 0.f;  // объём куба в покое (size^3)
  bool volumeConstraint = true;  // ограничивать ли изменение объёма
  bool topPinned = false;
  // Касается ли куб пружинящей площадки в данный момент
  bool springContact = false;

  // Массивы частиц и пружин
  std::vector<Particle> particles;
  std::vector<Spring> springs;

  // Пока частица не перетаскивается и целевая позиция курсора
  // Чтобы перетаскивание было плавным
  int dragged = -1;
  sf::Vector3f dragTarget{};

  // Второй куб, с которым взаимодействуем в текущем кадре (или nullptr)
  const JellyCube* otherCube = nullptr;

  // Слипание: пока false — кубы не притягиваются, а только сталкиваются
  // (расталкивание при сближении). Как только они соприкоснулись
  // (проникновение больше glueTrigger), включается glue — и дальше они
  // держатся друг за друга. Сбрасывается в reset() и если кубы разошлись.
  bool glued = false;

  // Преобразование координат решётки в линейный индекс массива
  int index(int x, int y, int z) const;
  // Создание частиц и пружин
  void build();
  // Расчёт сил
  void computeForces();
  // Ограничение изменения объёма: сила давления, возвращающая объём куба
  // к исходному (распирает куб изнутри при сжатии и стягивает при растяжении)
  void applyVolumeForce();
  // Взаимодействие со вторым кубом: притяжение («слипание») и расталкивание
  void applyOtherCubeForces();
  // Интегрирование шага вместе со столкновениями с поверхностями
  void integrate(float step, float& springHeight, float& springVelocity,
                 const SphereCollider& sphere);
  // Столкновения частицы с поверхностями сцены: пол, рампа, пружинящая
  // площадка, стены и потолок комнаты, сфера
  void collideWithSurfaces(Particle& p, float step, float& springHeight,
                           float& springVelocity, const SphereCollider& sphere);
  // Столкновение рёбер куба со сферой (чтобы сфера не прошла сквозь грань)
  void collideEdgesWithSphere(const SphereCollider& sphere);
};
