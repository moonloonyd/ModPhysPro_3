#include "Physics.h"

#include <algorithm>
#include <cmath>

namespace {

const float GRAVITY = 900.f;    // px/с^2
const float REST_SPEED = 40.f;  // ниже этой скорости нет отскока
const float EPS = 0.001f;       // чтобы объект не застрял

float dot(sf::Vector2f a, sf::Vector2f b) { return a.x * b.x + a.y * b.y; }

// отражение скорости от поверхности (нормаль n)
void bounce(Body& b, sf::Vector2f n, float e) {
  float vn = dot(b.vel, n);
  if (vn >= 0.f) return;          // летит от поверхности
  if (-vn < REST_SPEED) e = 0.f;  // если медленно то без отскока
  b.vel -= n * ((1.f + e) * vn);
}

// CCD
bool sweepCircleBox(sf::Vector2f p, sf::Vector2f v, float r, const StaticBox& b,
                    float tmax, float& tHit, sf::Vector2f& n) {
  float P[2] = {p.x, p.y};
  float V[2] = {v.x, v.y};
  float mn[2] = {b.x - r, b.y - r};
  float mx[2] = {b.x + b.w + r, b.y + b.h + r};

  float tEnter = -1e30f, tExit = 1e30f;
  int axis = -1;
  float sign = 0.f;

  for (int i = 0; i < 2; ++i) {
    if (std::fabs(V[i]) < 1e-6f) {
      if (P[i] < mn[i] || P[i] > mx[i]) return false;  // параллельно и мимо
    } else {
      float t1 = (mn[i] - P[i]) / V[i];
      float t2 = (mx[i] - P[i]) / V[i];
      float s = -1.f;  // вход через минимальную грань то нормаль -1
      if (t1 > t2) {
        std::swap(t1, t2);
        s = 1.f;
      }
      if (t1 > tEnter) {
        tEnter = t1;
        axis = i;
        sign = s;
      }
      if (t2 < tExit) tExit = t2;
      if (tEnter > tExit) return false;
    }
  }
  if (axis < 0) return false;
  if (tEnter < -1e-4f || tEnter > tmax) return false;  // столкновения нет

  n = (axis == 0) ? sf::Vector2f(sign, 0.f) : sf::Vector2f(0.f, sign);
  tHit = (tEnter < 0.f) ? 0.f : tEnter;
  return true;
}

// дискретная проверка
void pushOut(Body& b, StaticBox& s) {
  float cx = std::max(
      s.x, std::min(b.pos.x, s.x + s.w));  // ближайшая точка прямоугольника
  float cy = std::max(s.y, std::min(b.pos.y, s.y + s.h));
  float dx = b.pos.x - cx, dy = b.pos.y - cy;
  float d2 = dx * dx + dy * dy;
  if (d2 >= b.r * b.r) return;  // пересечения нет

  sf::Vector2f n;
  float pen;
  if (d2 > 1e-12f) {
    float d = std::sqrt(d2);
    n = sf::Vector2f(dx / d, dy / d);
    pen = b.r - d;
  } else {
    // центр внутри прямоугольника
    float pens[4] = {(b.pos.x - s.x) + b.r, (s.x + s.w - b.pos.x) + b.r,
                     (b.pos.y - s.y) + b.r, (s.y + s.h - b.pos.y) + b.r};
    sf::Vector2f ns[4] = {sf::Vector2f(-1.f, 0.f), sf::Vector2f(1.f, 0.f),
                          sf::Vector2f(0.f, -1.f), sf::Vector2f(0.f, 1.f)};
    int best = -1;
    for (int i = 0; i < 4; ++i)
      if (dot(b.vel, ns[i]) < 0.f && (best < 0 || pens[i] < pens[best]))
        best = i;
    if (best < 0) {
      best = 0;
      for (int i = 1; i < 4; ++i)
        if (pens[i] < pens[best]) best = i;
    }
    n = ns[best];
    pen = pens[best];
  }
  b.pos += n * pen;
  bounce(b, n, b.e);
}

// столкновение двух кругов
void collideCircles(Body& a, Body& b) {
  sf::Vector2f d = b.pos - a.pos;
  float rr = a.r + b.r;
  float dist2 = dot(d, d);
  if (dist2 >= rr * rr || dist2 < 1e-12f) return;

  float dist = std::sqrt(dist2);
  sf::Vector2f n = d / dist;
  float ma = a.mass(), mb = b.mass();

  // развод кругов
  float pen = rr - dist;
  a.pos -= n * (pen * mb / (ma + mb));
  b.pos += n * (pen * ma / (ma + mb));

  // импульс
  float rel = dot(b.vel - a.vel, n);
  if (rel >= 0.f) return;
  float e = std::min(a.e, b.e);
  if (-rel < REST_SPEED) e = 0.f;
  float j = -(1.f + e) * rel / (1.f / ma + 1.f / mb);
  a.vel -= n * (j / ma);
  b.vel += n * (j / mb);
}

}  // namespace

// world
void World::build() {
  statics.clear();
  normal.clear();
  fast.clear();
  shots = 0;

  statics.push_back(StaticBox{0.f, 680.f, 1000.f, 20.f});  // пол
  statics.push_back(StaticBox{0.f, 0.f, 1000.f, 20.f});    // потолок
  statics.push_back(StaticBox{0.f, 0.f, 20.f, 700.f});     // левая стена
  statics.push_back(StaticBox{980.f, 0.f, 20.f, 700.f});   // правая стена
  statics.push_back(
      StaticBox{620.f, 350.f, 10.f, 330.f});  // тонкая стенка 10 px
  statics.push_back(StaticBox{150.f, 300.f, 200.f, 20.f});  // платформа 1
  statics.push_back(StaticBox{700.f, 450.f, 200.f, 20.f});  // платформа 2

  // 60 обычных кругов, радиус всегда одинаково
  for (int i = 0; i < 60; ++i) {
    Body b;
    int col = i % 12, row = i / 12;
    b.pos = sf::Vector2f(45.f + col * 75.f, 60.f + row * 32.f);
    b.vel = sf::Vector2f(0.f, 0.f);
    b.r = 6.f + (i * 7) % 5;
    b.e = 0.4f;
    normal.push_back(b);
  }
}

void World::fire() {
  Body b;
  b.pos = sf::Vector2f(40.f, 400.f + (shots % 5) * 40.f);
  b.vel = sf::Vector2f(2000.f, 0.f);  // 2000 px/с
  b.r = 4.f;
  b.e = 0.9f;
  fast.push_back(b);
  ++shots;
  if (fast.size() > 10)
    fast.erase(fast.begin());  // быстрых объектов не больше 10
}

void World::move(Body& b, float dt) {
  if (!useCCD) {
    // без проверки пересечения
    b.pos += b.vel * dt;
    return;
  }

  // CCD
  float remaining = dt;  // оставшееся время шага
  for (int it = 0; it < 4 && remaining > 1e-7f; ++it) {
    float bestT = remaining;
    sf::Vector2f bestN;
    bool hit = false;

    for (const StaticBox& s : statics) {  // поиск ближайшего столкновения
      float t;
      sf::Vector2f n;
      if (sweepCircleBox(b.pos, b.vel, b.r, s, bestT, t, n)) {
        if (t <= bestT) {
          bestT = t;
          bestN = n;
          hit = true;
        }
      }
    }
    if (!hit) {  // столкновения нет то до конца
      b.pos += b.vel * remaining;
      return;
    }
    b.pos +=
        b.vel * bestT + bestN * EPS;  // передвижение до момента столкновения
    bounce(b, bestN, b.e);            // отражение скорости
    remaining -= bestT;
  }
}

void World::stepNormal(float dt) {
  for (Body& b : normal) {
    b.vel.y += GRAVITY * dt;
    move(b, dt);
    for (StaticBox& s : statics) pushOut(b, s);
  }
  for (size_t i = 0; i < normal.size(); ++i)
    for (size_t j = i + 1; j < normal.size(); ++j)
      collideCircles(normal[i], normal[j]);
  for (Body& b : normal)
    for (StaticBox& s : statics) pushOut(b, s);
}

void World::stepFast(float dt) {
  for (Body& b : fast) {  // без гравитации
    move(b, dt);
    for (StaticBox& s : statics) pushOut(b, s);
    for (Body& n : normal) collideCircles(b, n);
  }
}

int World::stepFrame() {
  stepNormal(DT60);  // обычные 1 шаг по 1/60

  int steps240 = 0;
  if (fastAt240) {  // быстрые 4 шага по 1/240
    for (int i = 0; i < 4; ++i) {
      stepFast(DT240);
      ++steps240;
    }
  } else {
    stepFast(DT60);
  }

  // снаряды улетевшие за экран удаляютс
  fast.erase(std::remove_if(fast.begin(), fast.end(),
                            [](Body& b) {
                              return b.pos.x < -100.f || b.pos.x > 1100.f ||
                                     b.pos.y < -100.f || b.pos.y > 800.f;
                            }),
             fast.end());

  return steps240;
}

double World::checksum() {
  double s = 0.0;
  for (const Body& b : normal) s += b.pos.x * 1.3 + b.pos.y * 0.7;
  for (const Body& b : fast) s += b.pos.x * 1.3 + b.pos.y * 0.7;
  return s;
}

double World::avgSpeedNormal() {
  if (normal.empty()) return 0.0;
  double s = 0.0;
  for (const Body& b : normal)
    s += std::sqrt(b.vel.x * b.vel.x + b.vel.y * b.vel.y);
  return s / normal.size();
}
