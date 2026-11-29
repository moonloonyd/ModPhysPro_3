#pragma once

#include <SFML/System/Vector2.hpp>
#include <string>
#include <vector>

const float DT60 = 1.0f / 60.0f;    // шаг обычных объектов
const float DT240 = 1.0f / 240.0f;  // шаг быстрых объектов

// подвижное
struct Body {
  sf::Vector2f pos;
  sf::Vector2f vel;
  float r = 10.f;                 // радиус
  float e = 0.4f;                 // упругость
  float mass() { return r * r; }  // масса
};

// прямоуг
struct StaticBox {
  float x, y, w, h;
};

class World {
 public:
  std::vector<StaticBox> statics;  // неподвижные
  std::vector<Body> normal;        // обычные 60 Гц
  std::vector<Body> fast;          // быстрые 240 Гц или 60 Гц

  bool useCCD = false;    // true = CCD, false = дискретная
  bool fastAt240 = true;  // true = снаряды на 240 Гц, false = на 60 Гц
  int shots = 0;

  void build();  // создать сцену
  void fire();
  int stepFrame();
  double checksum();        // сумма состояния
  double avgSpeedNormal();  // средняя скорость обычных объектов

 private:
  void stepNormal(float dt);
  void stepFast(float dt);
  void move(Body& b, float dt);  // перемещение дискретное или CCD
};

// experiment.cpp
struct TunnelResult {
  bool tunneled;    // пролетел ли снаряд сквозь стенку
  float maxX;       // максимальная координата x снаряда
  double usPerRun;  // время симуляции 1 секунды, микросекунды
};
TunnelResult runTunnelTest(bool ccd, bool hz240, int repeats);
std::string runFullComparison();
