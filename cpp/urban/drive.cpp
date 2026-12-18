#include "cards.hpp"
#include <iomanip>
#include <iostream>
#include <webots/Camera.hpp>
#include <webots/Display.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Gyro.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Robot.hpp>
using namespace std;
using namespace cards;
constexpr double pitch = 48 * M_PI / 180, f = 410 / tan(55 * M_PI / 180),
                 wheelbase = .205, halfTrack = .105;
struct Vision {
  const unsigned char *pixels;
  // Robot coordinates in metres, +x forward and +z to the right.
  float light(double x, double z, double y = 0) const {
    double d = x - .122, h = .2705 - y, depth = d * cos(pitch) + h * sin(pitch);
    if (depth <= 0)
      return -1;
    int u = lround(410 + f * z / depth),
        v = lround(308 + f * (h * cos(pitch) - d * sin(pitch)) / depth);
    if (u < 0 || u >= 820 || v < 0 || v >= 616)
      return -1;
    auto p = pixels + 4 * (820 * v + u);
    return (p[0] + p[1] + p[2]) / 765.f;
  }
  Action read(const Model &model, double &score, bool center = false) {
    score = 1;
    Action act = Unknown;
    for (double x = .39; x < .89; x += .01)
      for (double z = center ? -.055 : .245; z < (center ? .055 : .39);
           z += .005) {
        if (light(x, z - .046, .15) < .48 || light(x, z + .046, .15) < .48 ||
            light(x, z, .196) < .48)
          continue;
        Patch p;
        for (int j = 0; j < 256; j++)
          p[j] = light(x, z + ((j % 16) - 7.5) * .00625,
                       .15 - (j / 16 - 7.5) * .00625);
        normalize(p);
        // Fit the 8x8 printed cells separately from the pictogram classifier.
        // Each candidate must have the complete dark frame and a white margin.
        if (p[2 * 16 + 2] < .5f && p[13 * 16 + 2] < .5f)
          for (int n = 9; n < 18; n++) {
            int errors = 0;
            for (int row = 0; row < 8; row++)
              for (int col = 0; col < 8; col++) {
                int u = static_cast<int>(2.4 + col * 1.6),
                    v = static_cast<int>(2.4 + row * 1.6);
                bool expected = model[n][16 * v + u] > .5f;
                bool observed = light(x, z + (col - 3.5) * .01,
                                      .15 - (row - 3.5) * .01) > .46;
                if (expected != observed)
                  ++errors;
              }
            if (errors <= 2 && errors / 64.0 < score) {
              score = errors / 64.0;
              act = Action(n % 9);
            }
          }
        for (int n = 0; n < 18; n++) {
          double cost = distance(p, model[n]);
          if (cost < score) {
            score = cost;
            act = Action(n % 9);
          }
        }
      }
    return score < (center ? .168 : act == Cross ? .16 : .145) ? act : Unknown;
  }
  double zebra() {
    for (double x = .24; x < .63; x += .01) {
      int edges = 0;
      bool prev = false;
      for (double z = -.165; z < .17; z += .005) {
        bool a = light(x, z) > .65;
        edges += a != prev;
        prev = a;
      }
      if (edges >= 12)
        return x;
    }
    return 0;
  }
  double line(double x) {
    double best = 1, avg = 0;
    for (double z = .045; z < .38; z += .004) {
      if (light(x, z) < .62)
        continue;
      double a = z;
      while (z < .38 && light(x, z) > .62)
        z += .004;
      if (z - a > .045)
        continue;
      double off = (a + z) * .5 - .205;
      if (abs(off) < best) {
        best = abs(off);
        avg = off;
      }
    }
    return best < .16 ? avg : 999;
  }
};
int main(int argc, char **argv) {
  webots::Robot car;
  int dt = car.getBasicTimeStep();
  Model model{};
  if (!ifstream("cards.bin", ios::binary).read((char *)&model, sizeof model))
    return 2;
  auto cam = car.getCamera("road");
  cam->enable(dt);
  auto hud = car.getDisplay("panel");
  auto gyro = car.getGyro("gyro");
  gyro->enable(dt);
  webots::Motor *drive[2], *steer[2];
  webots::PositionSensor *enc[2];
  webots::DistanceSensor *ranges[5];
  for (int i = 0; i < 2; i++) {
    string s = i ? "R" : "L";
    drive[i] = car.getMotor("drive" + s);
    drive[i]->setPosition(INFINITY);
    drive[i]->setVelocity(0);
    steer[i] = car.getMotor("steer" + s);
    enc[i] = car.getPositionSensor("ticks" + s);
    enc[i]->enable(dt);
  }
  for (int i = 0; i < 5; i++) {
    ranges[i] = car.getDistanceSensor("range" + to_string(i));
    ranges[i]->enable(dt);
  }
  auto move = [&](double v, double k) {
    for (int i = 0; i < 2; i++) {
      double ratio = 1 - (i ? 1 : -1) * halfTrack * k;
      steer[i]->setPosition(atan(wheelbase * k / ratio));
      drive[i]->setVelocity(v * ratio / .039);
    }
  };
  enum State { Follow, Approach, Wait, Entry, Turning, Leave, Halt };
  State state = Follow;
  Action pending = Unknown, last = Unknown, seen = Unknown;
  int count = 0, frame = 0;
  double goal = 0, until = 0, heading = 0, turn = 0, k = 0, ignore = 0,
         missing = 0;
  bool aligning = false;
  bool blocked = false;
  string mode = argc > 1 ? argv[1] : "drive";
  bool parallel = mode == "parallel";
  auto side = car.getDistanceSensor(parallel ? "sideL" : "sideR");
  side->enable(dt);
  car.getDistanceSensor(parallel ? "sideR" : "sideL")->enable(dt);
  int park = 0;
  bool finishing = false, atLine = false;
  double removed = 0;
  cout << fixed << setprecision(3);
  while (car.step(dt) != -1) {
    double now = car.getTime(),
           s = .0195 * (enc[0]->getValue() + enc[1]->getValue());
    heading -= gyro->getValues()[1] * dt / 1000.;
    Vision vision{cam->getImage()};
    double dist = 1;
    for (auto sensor : ranges)
      dist = min(dist, sensor->getValue());
    if (frame % 6 == 0) {
      const char *labels[] = {"LANE FOLLOW", "BRAKE", "YIELD", "ENTRY",
                              "TURN",        "EXIT",  "HOLD"};
      string status = finishing     ? "FINISH"
                      : park        ? park >= 6 ? "PARKED" : "PARKING"
                      : dist < .245 ? "BLOCKED"
                                    : labels[state];
      hud->setColor(0x102032);
      hud->fillRectangle(0, 0, 310, 88);
      hud->setColor(0x53e1c4);
      hud->drawText("ATLAS 30   /   " + status, 12, 8);
      hud->setColor(0xffffff);
      hud->drawText(string("Last card   ") + names[seen] + "   " +
                        to_string(int(100 * dist)) + " cm",
                    12, 34);
      hud->setColor(0xfab146);
      hud->drawText(string("Queued      ") + names[pending] + "   " +
                        to_string(int(now)) + " s",
                    12, 60);
    }
    if (!finishing && (state == Follow || state == Leave) && frame % 5 == 0 &&
        dist < .8 && dist > .28) {
      double cost;
      auto finishCard = vision.read(model, cost, true);
      if (finishCard == Stop) {
        finishing = true;
        cout << "finish detected " << dist << endl;
      }
    }
    if (finishing) {
      if (dist < .07)
        atLine = true;
      if (atLine) {
        move(0, 0);
        if (dist > .3 && !removed)
          removed = now;
        if (removed && now - removed >= 10) {
          cout << "FINISH HOLD COMPLETE " << now << endl;
          state = Halt;
          finishing = false;
        }
      } else
        move(.10, 0);
      frame++;
      continue;
    }
    if (mode == "bay" || parallel) {
      double scan = side->getValue();
      if (!park && frame % 3 == 0) {
        double score;
        if (vision.read(model, score) == Park) {
          park = 1;
          cout << "parking sign " << s << endl;
        }
      }
      if (park == 1 && scan < .32) {
        park = 2;
        goal = s + (parallel ? 1.22 : .832);
        cout << "vehicle detected " << s << endl;
      }
      double v = .16, k = 0;
      if (park < 2 && s > .94) {
        v = 0;
      }
      if (park == 2 && s >= goal) {
        park = 3;
        heading = 0;
        until = now + .35;
      }
      if (park == 3) {
        k = (parallel ? -1 : 1) / .31;
        v = now < until ? 0 : -.105;
        if (!parallel && heading < -1.555) {
          park = 5;
          goal = s - .38;
        }
        if (parallel && heading > 1.085) {
          park = 4;
          until = now + .35;
        }
      }
      if (park == 4) {
        k = 1 / .31;
        v = now < until ? 0 : -.105;
        if (heading < .015) {
          park = 5;
          goal = s;
        }
      }
      if (park == 5) {
        v = -.08;
        k = 0;
        if (s <= goal) {
          park = 6;
          until = now + 5.1;
          cout << "park hold " << now << endl;
        }
      }
      if (park >= 6) {
        v = k = 0;
        if (park == 6 && now >= until) {
          park = 7;
          cout << "park complete " << now << endl;
        }
      }
      if (dist < .055 && v > 0)
        v = 0;
      move(v, k);
      if (frame++ % 60 == 0)
        cout << "park " << park << " yaw " << heading << " s " << s << " side "
             << scan << endl;
      continue;
    }
    double near = vision.line(.32), far = vision.line(.52),
           cross = vision.zebra();
    if (frame % 4 == 0 && (state == Follow || state == Leave)) {
      double score;
      Action a = vision.read(model, score);
      count = a == last ? count + 1 : 1;
      last = a;
      if (count == 2 && a != Unknown) {
        seen = a;
        cout << "card " << names[a] << " cost " << score << " at " << s << endl;
        if (a == Left || a == Right || a == Straight || a == Cross)
          pending = a;
      }
    }
    if (state == Follow && s > ignore && cross > .32 &&
        (pending != Cross || cross < .40)) {
      state = Approach;
      goal = s + cross - .275;
      cout << "approach " << names[pending] << " at " << s << " stop " << goal
           << endl;
    }
    if (state == Approach && s >= goal - .002) {
      state = Wait;
      until = now + 3.1;
      cout << "wait " << now << " s=" << s << endl;
    }
    if (state == Wait && now >= until && dist > .27 &&
        car.getDistanceSensor("sideL")->getValue() > .28 &&
        car.getDistanceSensor("sideR")->getValue() > .28) {
      if (pending == Unknown) {
        state = Halt;
        cout << "unreadable: holding" << endl;
      } else if (pending == Cross) {
        aligning = true;
        pending = Unknown;
        state = Leave;
        goal = s + .52;
      } else {
        state = Entry;
        goal = s + (pending == Right ? .55 : pending == Left ? .47 : .505);
        turn = pending == Left ? -1 : pending == Right ? 1 : 0;
        pending = Unknown;
        cout << "enter " << now << " turn " << turn << endl;
      }
    }
    if (state == Entry && s >= goal) {
      if (turn) {
        state = Turning;
        heading = 0;
      } else {
        state = Leave;
        goal = s + 1.12;
      }
    }
    if (state == Turning && abs(heading) > 1.54) {
      state = Leave;
      goal = s + .19;
      cout << "turn complete " << heading << endl;
    }
    if (state == Leave && s >= goal) {
      aligning = false;
      state = Follow;
      ignore = s + .19;
      missing = 0;
    }
    double v = .32;
    if (state == Follow) {
      if (near == 999) {
        missing += dt * .001;
        v = missing > .6 ? 0 : .14;
      } else {
        missing = 0;
        double e = far == 999 ? near : far;
        k = clamp(2 * e / (.62 * .62) + near * 5, -1.7, 1.7);
      }
    } else if (state == Approach) {
      v = clamp((goal - s) * 3, .06, .22);
      k = near == 999 ? 0 : clamp(near * 7, -.8, .8);
    } else if (state == Turning) {
      k = turn > 0 ? 1 / .315 : -1 / .69;
      v = .18;
    } else if (state == Wait || state == Halt) {
      v = 0;
      k = 0;
    } else {
      k = 0;
      v = .24;
    }
    if (aligning || (state == Approach && pending == Cross))
      k = clamp(-6 * remainder(heading, M_PI / 2), -1.6, 1.6);
    if (dist < .245) {
      v = 0;
      if (!blocked)
        cout << "obstacle " << s << " clearance " << dist << endl;
      blocked = true;
    } else
      blocked = false;
    move(v, k);
    if (frame++ % 60 == 0)
      cout << "t " << now << " odom " << s << " state " << state << " near "
           << near << " far " << far << " crossing " << cross << " steer " << k
           << " v " << v << " range " << dist << endl;
  }
}
