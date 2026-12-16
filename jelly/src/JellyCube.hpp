#pragma once

#include <SFML/Graphics.hpp>
#include <vector>
// Жёсткость - насколько сильно пружна сопротивляется растяжению или сжатию
// Демпирование - насколько быстро гасятся колебания

// Объявляем класс, чтобы использовать его в методах
class Camera;

// Желейный куб: решётка 4x4x4 частиц, соединённых пружинами (модель масс и
// пружин)
class JellyCube {
 public:
  // Запрещаем неявное преобразование, устанавливаем центр и размер
  explicit JellyCube(sf::Vector3f center = {-2.5f, 4.f, 2.5f},
                     float cubeSize = 1.2f);

  // шаг симуляции (для посчётов сил, столкновений)
  void update(float dt);
  // отрисовка
  void draw(sf::RenderWindow& window, const Camera& camera) const;

  // Возврат в исходное состояние
  void reset();

  // Сеттеры и геттеры жёсткости и демпирования
  void setStiffness(float value);
  void setDamping(float value);
  float getStiffness() const;
  float getDamping() const;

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
  bool topPinned = false;

  // Массивы частиц и пружин
  std::vector<Particle> particles;
  std::vector<Spring> springs;

  // Пока частица не перетаскивается и целевая позиция курсора
  // Чтобы перетаскивание было плавным
  int dragged = -1;
  sf::Vector3f dragTarget{};

  // Преобразование координат решётки в линейный индекс массива
  int index(int x, int y, int z) const;
  // Создание частиц и пружин
  void build();
  // Расчёт сил
  void computeForces();
  // Интегрирование
  void integrate(float step);
  // Коллизия с полом
  void collideWithFloor(float step);
};
