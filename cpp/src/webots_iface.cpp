#include "lab/webots_iface.hpp"

#include <limits>
#include <webots/Camera.hpp>
#include <webots/Field.hpp>
#include <webots/Keyboard.hpp>
#include <webots/Motor.hpp>
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>

namespace lab {

WebotsApi::WebotsApi() {
  robot_ = new webots::Supervisor();
  timestep_ = robot_->getBasicTimeStep();
  camera_ = dynamic_cast<webots::Camera*>(robot_->getDevice("front_camera"));
  left_ = dynamic_cast<webots::Motor*>(robot_->getDevice("left_motor"));
  right_ = dynamic_cast<webots::Motor*>(robot_->getDevice("right_motor"));
  self_node_ = robot_->getSelf();
  if (camera_) {
    width_ = camera_->getWidth();
    height_ = camera_->getHeight();
  }
  if (self_node_) {
    webots::Field* children = self_node_->getField("children");
    if (children) {
      for (int i = 0; i < children->getCount(); ++i) {
        webots::Node* child = children->getMFNode(i);
        if (child && child->getTypeName() == "Camera") {
          camera_node_ = child;
          break;
        }
      }
    }
  }
}

WebotsApi::~WebotsApi() {
  delete robot_;
}

void WebotsApi::quit(int status) { robot_->simulationQuit(status); }

int WebotsApi::step(int timestep) { return robot_->step(timestep); }
double WebotsApi::time() const { return robot_->getTime(); }
std::string WebotsApi::worldPath() const { return robot_->getWorldPath(); }
int WebotsApi::basicTimeStep() const { return timestep_; }
void WebotsApi::enableKeyboard() { robot_->getKeyboard()->enable(timestep_); }
int WebotsApi::keyboardKey() const { return robot_->getKeyboard()->getKey(); }

const unsigned char* WebotsApi::image(int& width, int& height) const {
  width = width_;
  height = height_;
  return camera_ ? camera_->getImage() : nullptr;
}

void WebotsApi::enableCamera(int timestep) {
  if (camera_) camera_->enable(timestep);
}

double WebotsApi::cameraFov() const {
  return camera_ ? camera_->getFov() : 0.0;
}

void WebotsApi::setMotorVelocity(double left_rad_s, double right_rad_s) {
  if (left_) left_->setVelocity(left_rad_s);
  if (right_) right_->setVelocity(right_rad_s);
}

void WebotsApi::setMotorPositionInf() {
  if (left_) left_->setPosition(std::numeric_limits<double>::infinity());
  if (right_) right_->setPosition(std::numeric_limits<double>::infinity());
}

webots::Node* WebotsApi::self() const { return self_node_; }
webots::Node* WebotsApi::cameraNode() const { return camera_node_; }

std::vector<double> WebotsApi::nodePosition(webots::Node* node) const {
  const double* values = node->getPosition();
  return {values[0], values[1], values[2]};
}

std::vector<double> WebotsApi::nodeOrientation(webots::Node* node) const {
  const double* values = node->getOrientation();
  return {values[0], values[1], values[2], values[3], values[4], values[5],
          values[6], values[7], values[8]};
}

void WebotsApi::setNodeTranslation(webots::Node* node,
                                   const std::vector<double>& xyz) {
  double values[3] = {xyz[0], xyz[1], xyz[2]};
  node->getField("translation")->setSFVec3f(values);
}

void WebotsApi::setNodeRotation(webots::Node* node,
                                const std::vector<double>& axis_angle) {
  double values[4] = {axis_angle[0], axis_angle[1], axis_angle[2], axis_angle[3]};
  node->getField("rotation")->setSFRotation(values);
}

void WebotsApi::zeroNodeVelocity(webots::Node* node, const std::string& name) {
  try {
    webots::Field* field = node->getField(name);
    if (field) {
      double values[3] = {0.0, 0.0, 0.0};
      field->setSFVec3f(values);
    }
  } catch (...) {
  }
}

void WebotsApi::setLabel(int id, const std::string& text, double x, double y,
                         double size, int colour, double transparency,
                         const std::string& font) {
  robot_->setLabel(id, text, x, y, size, colour, transparency, font);
}

}  // namespace lab
