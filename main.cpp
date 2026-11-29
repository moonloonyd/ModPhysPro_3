#include <SFML/Graphics.hpp>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "Physics.h"

// C- вкл/выкл CCD
// F - частота объектов 60 Гц / 240 Гц
// пробел - выстрел 2000 px/с
// R - перезапуск сцены
// E - запустить эксперименты и показать отчёт (если нажать повторно то
// скроется)
int main() {
  sf::RenderWindow window(sf::VideoMode(1000, 700),
                          "2D rigid body: CCD and multi-rate");
  window.setFramerateLimit(60);

  sf::Font font;
  bool hasFont = font.loadFromFile("C:/Windows/Fonts/arial.ttf");
  if (!hasFont) std::cout << "font not found\n";

  World world;
  world.build();

  int frame = 0, steps240 = 0;
  double avgMs = 0.0;
  bool showReport = false;
  std::string report;

  sf::CircleShape circle;
  sf::RectangleShape rect;

  while (window.isOpen()) {
    sf::Event ev;
    while (window.pollEvent(ev)) {
      if (ev.type == sf::Event::Closed) window.close();
      if (ev.type == sf::Event::KeyPressed) {
        switch (ev.key.code) {
          case sf::Keyboard::Escape:
            window.close();
            break;
          case sf::Keyboard::C:
            world.useCCD = !world.useCCD;
            break;
          case sf::Keyboard::F:
            world.fastAt240 = !world.fastAt240;
            break;
          case sf::Keyboard::Space:
            world.fire();
            break;
          case sf::Keyboard::R:
            world.build();
            frame = 0;
            break;
          case sf::Keyboard::E:
            showReport = !showReport;
            if (showReport) {
              report = runFullComparison();
              std::cout << report << std::endl;
            }
            break;
          default:
            break;
        }
      }
    }

    // замер времени
    auto t0 = std::chrono::high_resolution_clock::now();
    steps240 = world.stepFrame();
    auto t1 = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    avgMs = (frame == 0) ? ms : avgMs * 0.95 + ms * 0.05;
    ++frame;

    // вся графика
    window.clear(sf::Color(15, 15, 25));

    for (StaticBox s : world.statics) {
      rect.setSize(sf::Vector2f(s.w, s.h));
      rect.setPosition(s.x, s.y);
      rect.setFillColor(s.w <= 10.f ? sf::Color::White : sf::Color(60, 75, 95));
      window.draw(rect);
    }
    for (Body b : world.normal) {
      circle.setRadius(b.r);
      circle.setOrigin(b.r, b.r);
      circle.setPosition(b.pos);
      circle.setFillColor(sf::Color(110, 180, 255));
      window.draw(circle);
    }
    for (Body b : world.fast) {
      circle.setRadius(b.r);
      circle.setOrigin(b.r, b.r);
      circle.setPosition(b.pos);
      circle.setFillColor(sf::Color(160, 55, 255));
      window.draw(circle);
    }

    if (hasFont) {
      std::ostringstream ss;
      ss << std::fixed << std::setprecision(3);
      ss << "Collisions: " << (world.useCCD ? "CCD" : "Discrete")
         << "   Fast objects: " << (world.fastAt240 ? "240 Hz" : "60 Hz")
         << "\n";
      ss << "Frame " << frame << "   physics: " << avgMs << " ms/frame"
         << "   240 Hz steps per frame: " << steps240 << "\n";
      ss << std::setprecision(2) << "Balls: " << world.normal.size()
         << "   projectiles: " << world.fast.size()
         << "   avg ball speed: " << world.avgSpeedNormal() << " px/s"
         << "   checksum: " << world.checksum() << "\n";
      ss << "[C] CCD  [F] 60/240 Hz  [space] fire  [R] reset  [E] otchet  "
            "[Esc] exit";

      sf::Text text(ss.str(), font, 14);
      text.setPosition(30.f, 28.f);
      text.setFillColor(sf::Color::White);
      window.draw(text);

      if (showReport) {
        sf::Text rep(report, font, 14);
        rep.setPosition(60.f, 150.f);
        rep.setFillColor(sf::Color::Yellow);
        sf::FloatRect bb = rep.getGlobalBounds();
        rect.setSize(sf::Vector2f(bb.width + 30.f, bb.height + 30.f));
        rect.setPosition(bb.left - 15.f, bb.top - 15.f);
        rect.setFillColor(sf::Color(0, 0, 0, 220));
        window.draw(rect);
        window.draw(rep);
      }
    }

    window.display();
  }
  return 0;
}
