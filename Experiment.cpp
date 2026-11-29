#include <chrono>
#include <iomanip>
#include <sstream>

#include "Physics.h"

typedef std::chrono::high_resolution_clock Clock;

// эксперимент 1. снаряд 2000 px/с в стенку толщиной 10 px
// 1 секунду repeats раз для замера времени
TunnelResult runTunnelTest(bool ccd, bool hz240, int repeats) {
  TunnelResult res;
  res.tunneled = false;
  res.maxX = 0.f;
  res.usPerRun = 0.0;

  auto t0 = Clock::now();
  for (int rep = 0; rep < repeats; ++rep) {
    World w;
    w.useCCD = ccd;
    w.fastAt240 = hz240;
    w.statics.push_back(StaticBox{400.f, 0.f, 10.f, 600.f});  // стенка 10 px

    Body b;
    b.pos = sf::Vector2f(90.f, 300.f);
    b.vel = sf::Vector2f(2000.f, 0.f);
    b.r = 4.f;
    b.e = 0.9f;
    w.fast.push_back(b);

    bool tunneled = false;
    float maxX = 0.f;
    for (int f = 0; f < 60; ++f) {
      w.stepFrame();
      if (!w.fast.empty()) {
        float x = w.fast[0].pos.x;
        if (x > maxX) maxX = x;
        if (x > 410.f) tunneled = true;  // за стенкой
      }
    }
    res.tunneled = tunneled;
    res.maxX = maxX;
  }
  auto t1 = Clock::now();
  res.usPerRun =
      std::chrono::duration<double, std::micro>(t1 - t0).count() / repeats;
  return res;
}

// эксперимент 2. вся сцена 60 кругов и снаряды
static void runScene(bool ccd, bool hz240, int frames, bool shoot,
                     double& checksum, double& msPerFrame, double& avgSpeed,
                     double& steps240PerFrame) {
  World w;
  w.build();
  w.useCCD = ccd;
  w.fastAt240 = hz240;

  double totalMs = 0.0;
  long long steps = 0;
  for (int f = 0; f < frames; ++f) {
    if (shoot && f % 60 == 0) w.fire();
    auto t0 = Clock::now();
    steps += w.stepFrame();
    auto t1 = Clock::now();
    totalMs += std::chrono::duration<double, std::milli>(t1 - t0).count();
  }
  checksum = w.checksum();
  msPerFrame = totalMs / frames;
  avgSpeed = w.avgSpeedNormal();
  steps240PerFrame = (double)steps / frames;
}

std::string runFullComparison() {
  std::ostringstream ss;
  ss << std::fixed;

  const char* names[4] = {"discrete 60 Hz ", "discrete 240 Hz",
                          "CCD 60 Hz      ", "CCD 240 Hz     "};
  bool ccdFlag[4] = {false, false, true, true};
  bool hzFlag[4] = {false, true, false, true};

  ss << "EXPERIMENT 1: projectile 2000 px/s, wall 10 px, 1sec simulation\n";
  ss << "mode             tunneling   max x   time, us\n";
  for (int i = 0; i < 4; ++i) {
    TunnelResult r = runTunnelTest(ccdFlag[i], hzFlag[i], 2000);
    ss << names[i] << "  " << (r.tunneled ? "YES" : "no       ") << "  "
       << std::setw(6) << std::setprecision(0) << r.maxX << "  " << std::setw(8)
       << std::setprecision(2) << r.usPerRun << "\n";
  }

  ss << "\nEXPERIMENT 2: scene 60 balls + projectiles, 600 frames, run twice\n";
  ss << "mode             ms/frame  240Hz steps/frame  Deterministic\n";
  for (int i = 0; i < 4; ++i) {
    double c1, c2, ms1, ms2, sp, st;
    runScene(ccdFlag[i], hzFlag[i], 600, true, c1, ms1, sp, st);
    runScene(ccdFlag[i], hzFlag[i], 600, true, c2, ms2, sp, st);
    ss << names[i] << "  " << std::setw(8) << std::setprecision(4)
       << (ms1 + ms2) / 2.0 << "  " << std::setw(17) << std::setprecision(1)
       << st << "  " << (c1 == c2 ? "yes" : "NO") << "\n";
  }

  ss << "\n EXPERIMENT 3: stability, no shooting, 10 sec avg ball speed at the "
        "end (px/s)\n";
  for (int i = 0; i < 2; ++i) {
    double c, ms, sp, st;
    runScene(i == 1, true, 600, false, c, ms, sp, st);
    ss << (i == 1 ? "CCD on: " : "CCD off: ") << std::setprecision(3) << sp
       << "\n";
  }
  return ss.str();
}
