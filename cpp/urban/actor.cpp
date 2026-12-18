#include <algorithm>
#include <iostream>
#include <webots/Field.hpp>
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>
int main() {
  webots::Supervisor env;
  auto block = env.getFromDef("BLOCK");
  auto pos = block ? block->getField("translation") : nullptr;
  auto robot = env.getFromDef("ROVER");
  const double x = pos ? pos->getSFVec3f()[0] : 0,
               y = pos ? pos->getSFVec3f()[1] : 0;
  double elapsed = 0;
  auto start = env.getFromDef("START_SIGN");
  auto finish = env.getFromDef("FINISH_SIGN");
  double atFinish = 0;
  int frame = 0;
  bool inside = false;
  while (env.step(16) != -1) {
    auto p = robot->getPosition();
    if (start && env.getTime() > 2) {
      start->remove();
      start = nullptr;
    }
    if (finish && p[2] > 5 && p[0] < 2.72 && p[0] > 2.64) {
      atFinish += .016;
      if (atFinish > 1) {
        finish->remove();
        finish = nullptr;
        std::cout << "marshal finish removed " << env.getTime() << std::endl;
      }
    }
    if (const char *limit = getenv("URBAN_TEST_SECONDS");
        limit && env.getTime() > atof(limit)) {
      env.simulationQuit(0);
      break;
    }
    if (frame++ % 120 == 0)
      std::cout << "marshal " << env.getTime() << " x " << p[0] << " z " << p[2]
                << std::endl;
    if (p[0] > 5.65 && p[0] < 6.2 && p[2] > 2.9 && p[2] < 3.41)
      inside = true;
    if (inside && p[0] > 6.61) {
      std::cout << "TUNNEL CLEARED z=" << p[2] << std::endl;
      inside = false;
    }
    int n = 0;
    auto contacts = robot->getContactPoints(true, &n);
    for (int i = 0; i < n; i++)
      if (contacts[i].point[1] > .005)
        std::cout << "CONTACT " << env.getTime() << std::endl;
    if (!pos)
      continue;
    if (p[0] > x - .59)
      elapsed += .016;
    double xyz[] = {x, y, 3.345 - std::clamp((elapsed - 4) * .26, 0., .85)};
    pos->setSFVec3f(xyz);
  }
}
