#include "cards.hpp"
#include <cairo/cairo.h>
#include <filesystem>
#include <iostream>
#include <random>
#include <sstream>
using namespace std;
using namespace cards;
constexpr double pi = M_PI;
cairo_t *c;
void color(int rgb) {
  cairo_set_source_rgb(c, (rgb >> 16) / 255., ((rgb >> 8) & 255) / 255.,
                       (rgb & 255) / 255.);
}
void rect(double x, double y, double w, double h, int col) {
  color(col);
  cairo_rectangle(c, x, y, w, h);
  cairo_fill(c);
}
void circle(double x, double y, double r, int col) {
  color(col);
  cairo_arc(c, x, y, r, 0, 2 * pi);
  cairo_fill(c);
}
void poly(initializer_list<double> ps, int col) {
  color(col);
  auto i = ps.begin();
  while (i != ps.end()) {
    double x = *i++;
    double y = *i++;
    cairo_line_to(c, x, y);
  }
  cairo_close_path(c);
  cairo_fill(c);
}
constexpr int white = 0xffffff, blue = 0x054d9f, red = 0xda1721;
// Row-major 8x8 cells, including black frame, transcribed from 2025 Figure 6.
constexpr uint64_t bits[] = {
    0x006a3a30502c0800, 0x006c2e78305a1200, 0x006e244012081c00,
    0x00720e4e52643000, 0x0022685a06423e00, 0x00022c523a040a00,
    0x001e7e4a44662a00, 0x0020741226143400, 0x00080c285c0e2800};
void paint(int k, bool tag) {
  rect(0, 0, 160, 160, white);
  if (tag) {
    for (int i = 0; i < 64; i++)
      if (!(bits[k] >> (63 - i) & 1))
        rect(16 + i % 8 * 16, 16 + i / 8 * 16, 16, 16, 0);
    return;
  }
  if (k == Left || k == Right || k == Straight) {
    circle(80, 80, 62, blue);
    if (k == Straight)
      poly({80, 29, 44, 74, 68, 74, 68, 131, 92, 131, 92, 74, 116, 74}, white);
    else {
      if (k == Left) {
        cairo_translate(c, 160, 0);
        cairo_scale(c, -1, 1);
      }
      poly({124, 61, 88,  30, 88, 49, 60, 49, 43, 69, 43,
            122, 64, 122, 64, 79, 73, 71, 88, 71, 88, 93},
           white);
    }
  } else if (k == Stop || k == Park) {
    if (k == Stop)
      poly({54, 17, 106, 17, 143, 54, 143, 106, 106, 143, 54, 143, 17, 106, 17,
            54},
           red);
    else
      rect(16, 16, 128, 128, blue);
    color(white);
    cairo_select_font_face(c, "Sans", CAIRO_FONT_SLANT_NORMAL,
                           CAIRO_FONT_WEIGHT_BOLD);
    cairo_set_font_size(c, k == Stop ? 35 : 108);
    cairo_move_to(c, k == Stop ? 26 : 41, k == Stop ? 93 : 120);
    cairo_show_text(c, k == Stop ? "STOP" : "P");
  } else if (k == Yield) {
    poly({13, 25, 147, 25, 80, 143}, red);
    poly({35, 38, 125, 38, 80, 117}, white);
  } else if (k == Cross) {
    rect(16, 16, 128, 128, blue);
    poly({80, 22, 22, 135, 138, 135}, white);
    circle(80, 67, 9, 0);
    poly({76, 78, 87, 78, 101, 121, 90, 121, 80, 98, 68, 121, 56, 121}, 0);
  } else {
    poly({80, 10, 10, 141, 150, 141}, k == Tunnel ? red : 0x808080);
    poly({80, 32, 28, 131, 132, 131}, white);
    circle(80, 104, 24, 0);
    rect(56, 104, 48, 27, 0);
    circle(80, 104, 15, white);
    rect(65, 104, 30, 27, white);
    if (k == Exit)
      poly({22, 144, 133, 68, 133, 84, 38, 144}, 0x555555);
  }
}
string card(int k, bool tag) {
  return string(tag ? "tag-" : "sign-") + names[k] + ".png";
}
void train() {
  Model model{};
  mt19937 gen(2025);
  normal_distribution<double> jitter(0, 2.4);
  for (int n = 0; n < 18; n++) {
    auto s = cairo_image_surface_create(CAIRO_FORMAT_RGB24, 256, 256);
    c = cairo_create(s);
    cairo_scale(c, 1.6, 1.6);
    paint(n % 9, n >= 9);
    cairo_surface_write_to_png(s,
                               ("worlds/urban/" + card(n % 9, n >= 9)).c_str());
    auto rgb = (unsigned *)cairo_image_surface_get_data(s);
    for (int j = 0; j < 256; j++)
      for (int a = 0; a < 128; a++) {
        auto sample = [&](int i) {
          return clamp(int(16 * i + 8 + 1.6 * jitter(gen)), 0, 255);
        };
        unsigned v = rgb[sample(j / 16) * 256 + sample(j % 16)];
        model[n][j] +=
            ((v & 255) + ((v >> 8) & 255) + (v >> 16)) / (765.f * 128);
      }
    normalize(model[n]);
    cairo_destroy(c);
    cairo_surface_destroy(s);
  }
  ofstream f("controllers/urban_cpp/cards.bin", ios::binary);
  f.write((char *)&model, sizeof model);
}
constexpr int black = 0x1d2126;
void roads() {
  auto s = cairo_image_surface_create(CAIRO_FORMAT_RGB24, 4096, 4096);
  c = cairo_create(s);
  cairo_scale(c, 4096 / 9., 4096 / 6.4);
  rect(0, 0, 9, 6.4, 0xa3aca8);
  for (double width : {.82, .78, .015}) {
    color(width == .78 ? black : white);
    cairo_set_line_width(c, width);
    double dash[] = {.25, .15};
    if (width < .02)
      cairo_set_dash(c, dash, 2, 0);
    cairo_arc(c, 6.65, 2.35, 1.45, -pi / 2, 0);
    cairo_arc(c, 6.65, 3.95, 1.45, 0, pi / 2);
    cairo_arc(c, 2.35, 3.95, 1.45, pi / 2, pi);
    cairo_arc(c, 2.35, 2.35, 1.45, pi, 1.5 * pi);
    cairo_close_path(c);
    cairo_stroke(c);
    cairo_move_to(c, .9, 3.15);
    cairo_line_to(c, 8.1, 3.15);
    cairo_stroke(c);
    cairo_move_to(c, 3.95, .9);
    cairo_line_to(c, 3.95, 5.4);
    cairo_stroke(c);
  }
  for (auto [x, z] : {pair{3.95, .9}, pair{3.95, 3.15}, pair{3.95, 5.4},
                      pair{.9, 3.15}, pair{8.1, 3.15}}) {
    rect(x - .39, z - .39, .78, .78, black);
    for (int j = 0; j < 4; j++) {
      bool road = !(j == 0 && x > 8 || j == 1 && z > 5 || j == 2 && x < 1 ||
                    j == 3 && z < 1);
      cairo_save(c);
      cairo_translate(c, x, z);
      cairo_rotate(c, j * pi / 2);
      if (road) {
        rect(.38, -.39, .27, .78, black);
        for (int i = 0; i < 19; i++)
          rect(.43, -.37 + .04 * i, .20, .02, white);
        rect(.68, -.39, .03, .38, white);
      } else
        rect(.39, -.41, .02, .82, white);
      cairo_restore(c);
    }
  }
  for (int j = 0; j < 2; j++) {
    double x = j ? 4.75 : 5.09, z = j ? 5.79 : 4.51, w = j ? .5 : .31,
           h = j ? .30 : .50;
    rect(x, z, 3 * w, h, white);
    for (int i = 0; i < 3; i++)
      rect(x + i * w + .008, z + .008, w - .016, h - .016, black);
  }
  for (int i = 0; i < 19; i++)
    rect(6.32, 5.03 + .04 * i, .20, .02, white);
  rect(2.56, .91, .03, .38, white);
  rect(2.48, 5.01, .03, .38, white);
  cairo_surface_write_to_png(s, "worlds/urban/asphalt.png");
  cairo_destroy(c);
  cairo_surface_destroy(s);
}
ofstream o;
string graphite = ".045 .065 .09", teal = ".02 .53 .48", orange = "1 .36 .04",
       silver = ".63 .71 .76";
void box(double x, double y, double z, double w, double h, double d, string col,
         bool solid = false, string id = "") {
  if (!id.empty())
    o << "DEF " << id << " ";
  o << (solid ? "Solid" : "Pose") << " { translation " << x << " " << y << " "
    << z << " children [ Shape { appearance PBRAppearance { baseColor " << col
    << " metalness .15 roughness .55 } geometry Box { size " << w << " " << h
    << " " << d << " } } ] ";
  if (solid)
    o << "name \"" << (id.empty() ? to_string(o.tellp()) : id)
      << "\" boundingObject Box { size " << w << " " << h << " " << d << " }";
  o << " }\n";
}
void texture(string file, string vertices) {
  o << "Shape { appearance PBRAppearance { metalness 0 roughness 1 "
       "baseColorMap ImageTexture { url [\"urban/"
    << file
    << "\"] filtering 2 } } geometry IndexedFaceSet { coord Coordinate { point "
       "[ "
    << vertices
    << " ] } texCoord TextureCoordinate { point [0 1, 0 0, 1 0, 1 1] } "
       "coordIndex [0 1 2 3 -1] } }\n";
}
void board(double x, double z, double yaw, int k, bool tag = false,
           string id = "") {
  if (!id.empty())
    o << "DEF " << id << " ";
  o << "Pose { translation " << x << " 0 " << z << " rotation 0 1 0 " << yaw
    << " children [\n";
  box(0, .05, 0, .009, .1, .009, silver);
  box(0, .006, 0, .07, .012, .07, graphite);
  box(.004, .15, 0, .008, .102, .102, graphite);
  texture(card(k, tag),
          "-0.001 .2 -.05, -0.001 .1 -.05, -0.001 .1 .05, -0.001 .2 .05");
  o << "] }\n";
}
void axle(bool front, int side) {
  double x = front ? .1025 : -.1025, z = .105 * side;
  string suffix = side > 0 ? "R" : "L";
  if (front)
    o << "HingeJoint { jointParameters HingeJointParameters { axis 0 -1 0 "
         "anchor "
      << x << " 0 " << z << " } device [ RotationalMotor { name \"steer"
      << suffix
      << "\" maxVelocity 6 maxTorque 2 } ] endPoint Solid { name \"fork"
      << suffix << "\" translation " << x << " 0 " << z << " children [\n";
  string origin = front ? "0 0 0" : (to_string(x) + " 0 " + to_string(z));
  o << "HingeJoint { jointParameters HingeJointParameters { axis 0 0 -1 anchor "
    << origin << " } ";
  if (!front)
    o << "device [ RotationalMotor { name \"drive" << suffix
      << "\" maxTorque .6 maxVelocity 24 } PositionSensor { name \"ticks"
      << suffix << "\" } ] ";
  o << "endPoint Solid { name \"" << (front ? "front" : "rear") << suffix
    << "\" translation " << origin
    << " children [ Shape { appearance PBRAppearance { baseColor .025 .028 .03 "
       "roughness 1 metalness 0 } geometry Cylinder { radius .039 height .024 "
       "} }\n";
  for (int i = 0; i < 3; i++) {
    o << "Pose { rotation 0 0 1 " << i * pi / 3 << " children [ ";
    box(0, 0, side * .012, .057, .006, .003, silver);
    o << "] }\n";
  }
  box(0, 0, side * .015, .014, .014, .006, orange);
  o << "] boundingObject Cylinder { radius .039 height .024 } physics Physics "
       "{ density -1 mass .06 } } }\n";
  if (front)
    o << "] boundingObject Sphere { radius .009 } physics Physics { density -1 "
         "mass .025 } } }\n";
}
void rover(double x, double z, string mode) {
  o << "DEF ROVER Robot { name \"ATLAS 30\" controller \"urban_cpp\" rotation "
       "0 1 0 "
    << (mode == "parallel" || mode == "bay" || mode == "finish" ? pi : 0)
    << " controllerArgs [\""
    << (mode == "parallel" || mode == "bay" ? mode : "drive")
    << "\"] translation " << x << " .0395 " << z << " children [\n";
  box(0, .025, 0, .29, .025, .146, graphite);
  box(0, .066, 0, .271, .007, .16, silver);
  for (int side : {-1, 1}) {
    axle(true, side);
    axle(false, side);
    box(.146 * side, .052, 0, .008, .018, .30, orange);
    for (int s : {-1, 1}) {
      box(.12 * s, .059, .067 * side, .009, .085, .009, orange);
      box(.12 * s, .105, .067 * side, .013, .009, .013, silver);
    }
    box(0, .043, side * .101, .10, .032, .04, teal);
    box(-.07, .108, side * .055, .08, .019, .016, graphite);
    box(.089, .158, .035 * side, .012, .19, .01, graphite);
    box(.142, .065, .092 * side, .014, .012, .03, ".94 1 1");
  }
  box(-.051, .078, 0, .119, .012, .142, teal);
  box(-.056, .094, 0, .048, .024, .048, graphite);
  for (int i = 0; i < 7; i++)
    box(-.076 + .007 * i, .112, 0, .003, .018, .047, silver);
  for (int i = 0; i < 12; i++)
    box(-.106 + i * .009, .091, .063, .004, .013, .004, ".94 .72 .2");
  box(.045, .091, 0, .055, .04, .113, graphite);
  box(.045, .112, 0, .017, .003, .11, orange);
  box(.093, .233, 0, .019, .038, .088, teal);
  box(.109, .235, 0, .015, .022, .029, graphite);
  double a = 48 * pi / 180, ca = cos(a / 2), sa = sin(a / 2),
         q = sqrt(1 - ca * ca / 2);
  o << "Camera { name \"road\" translation .122 .231 0 rotation "
    << -ca / sqrt(2) / q << " " << sa / sqrt(2) / q << " " << -sa / sqrt(2) / q
    << " " << 2 * acos(ca / sqrt(2))
    << " width 820 height 616 fieldOfView 1.919862 near .015 }\n";
  for (int i : {-1, 1})
    o << "DistanceSensor { name \"side" << (i > 0 ? "R" : "L")
      << "\" translation 0 .065 " << i * .145 << " rotation 0 1 0 "
      << -i * pi / 2 << " lookupTable [0 0 0, 1 1 0] }\n";
  for (int i = -2; i <= 2; i++)
    o << "DistanceSensor { name \"range" << i + 2 << "\" translation .15 .018 "
      << i * .063 << " lookupTable [0 0 0, 1 1 0] }\n";
  o << "Display { name \"panel\" width 310 height 88 } Gyro { name \"gyro\" } "
       "] boundingObject Group { children [ Pose { translation 0 .025 0 "
       "children [ Box { size .29 .025 .146 } ] } Pose { translation 0 .052 0 "
       "children [ Box { size .3 .018 .3 } ] } Pose { translation .09 .154 0 "
       "children [ Box { size .06 .2 .09 } ] } ] } physics Physics { density "
       "-1 mass 1.15 centerOfMass [0 .038 0] } }\n";
}
int main(int argc, char **argv) {
  string mode = argc > 1 ? argv[1] : "straight",
         kind = argc > 2 ? argv[2] : "sign";
  bool full = mode == "full", tag = kind == "tag";
  train();
  roads();
  o.open("worlds/urban.wbt");
  double sx = full ? 2.54 : 2.25, sz = full ? 1.095 : 3.345;
  if (mode == "finish") {
    sx = 3.28;
    sz = 5.205;
  }
  if (mode == "bay" || mode == "parallel") {
    sx = 6.9;
    sz = mode == "bay" ? 5.36 : 5.595;
  }
  o << "#VRML_SIM R2027a utf8\nWorldInfo { basicTimeStep 16 coordinateSystem "
       "\"NUE\" }\nViewpoint { position "
    << sx - .95 << " .83 " << sz + .56
    << " orientation -.909305 .415907 -.013641 1.781511 follow \"ATLAS 30\" "
       "followType \"Mounted Shot\" fieldOfView .95 }\nBackground { skyColor "
       "[.43 .57 .69] }\nDirectionalLight { direction .32 -1 -.45 intensity "
       "1.35 ambientIntensity .58 castShadows TRUE }\nSolid { translation 0 "
       "-.025 0 children [\n";
  texture("asphalt.png", "0 .025 0, 0 .025 6.4, 9 .025 6.4, 9 .025 0");
  o << "] boundingObject Pose { translation 4.5 0 3.2 children [ Box { size 9 "
       ".05 6.4 } ] } }\n";
  rover(sx, sz, mode);
  // Modular underpass with a clear 0.90 m opening.
  for (double z : {2.67, 3.63}) {
    box(5.94, .235, z, .95, .47, .06, silver, true);
    for (double x : {5.46, 6.42}) {
      box(x, .235, z, .04, .47, .075, graphite);
      for (int i = 0; i < 5; i++)
        box(x, .045 + i * .09, z, .042, .034, .077, orange);
    }
  }
  box(5.94, .49, 3.15, 1, .04, 1.02, graphite, true);
  for (double x : {5.46, 6.42}) {
    box(x, .475, 3.15, .048, .08, 1.02, teal);
    box(x, .477, 3.15, .05, .012, .8, silver);
  }
  board(5.34, 3.66, 0, Tunnel, tag);
  board(6.56, 3.66, 0, Exit, tag);
  if (full) {
    o << "DEF START_SIGN Pose { children [ ";
    board(2.79, 1.095, 0, Stop, tag);
    box(2.79, .055, 1.095, .015, .11, .015, graphite, true);
    o << "] }\n";
  }
  o << "DEF FINISH_SIGN Pose { children [ ";
  board(2.48, 5.205, pi, Stop, tag);
  box(2.48, .055, 5.205, .015, .11, .015, graphite, true);
  o << "] }\n";
  board(4.99, 4.89, pi, Straight, tag);
  board(3.00, 1.41, 0, Right, tag);
  board(3.44, 2.36, -pi / 2, Left, tag);
  if (mode != "missing")
    board(2.94, 3.66, mode == "glare" ? pi : 0,
          mode == "left"    ? Left
          : mode == "right" ? Right
          : mode == "stop"  ? Stop
          : mode == "yield" ? Yield
                            : Straight,
          tag, "TURN_CARD");
  board(7.10, 3.66, 0, Right, tag);
  board(7.66, 4.43, -pi / 2, Cross, tag);
  board(6.21,
        mode == "parallel" ? 5.29
        : mode == "bay"    ? 5.045
                           : 4.89,
        pi, Park, tag);
  for (double x : {5.245, 5.865})
    box(x, .08, 4.76, .20, .16, .36, teal, true);
  for (double x : {4.93, 6.})
    box(x, .08, 5.94, .32, .16, .20, orange, true);
  for (double x : {1.86, 2.18, 2.50})
    o << "Pose { translation " << x
      << " .07 3.80 rotation 1 0 0 -1.570796 children [ Shape { appearance "
         "PBRAppearance { baseColor 1 .19 .015 metalness 0 } geometry Cone { "
         "bottomRadius .065 height .14 } } ] }\n";
  for (int i = 0; i < 5; i++) {
    double x = 4.88 + i * .51;
    box(x, .17, 2.03, .41, .34, .43, i % 2 ? teal : silver);
    for (int j = 0; j < 3; j++)
      box(x - .12 + j * .12, .21, 2.25, .075, .105, .016, graphite);
    box(x, .103, 4.15, .047, .206, .047, ".39 .23 .14");
    o << "Pose { translation " << x
      << " .27 4.15 children [ Shape { appearance PBRAppearance { baseColor "
         ".16 .42 .16 metalness 0 } geometry Sphere { radius .14 } } ] }\n";
  }
  box(3.42, .16, 2.62, .023, .32, .023, graphite);
  box(3.42, .33, 2.62, .06, .174, .07, graphite);
  for (int i = 0; i < 3; i++)
    box(3.387, .38 - .05 * i, 2.62, .01, .03, .035,
        i == 2 ? ".05 1 .2" : ".24 .12 .11");
  if (mode == "static" || mode == "moving" || mode == "pedestrian") {
    bool ped = mode == "pedestrian";
    box(ped ? 3.42 : 5.11, ped ? .135 : .07, 3.345, ped ? .08 : .23,
        ped ? .27 : .14, ped ? .09 : .18, orange, true,
        mode == "static" ? "FIXED" : "BLOCK");
  }
  {
    o << "Robot { name \"course marshal\" supervisor TRUE controller "
         "\"urban_actor\" }\n";
  }
}
