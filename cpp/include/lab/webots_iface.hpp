#pragma once
#include <string>
#include <vector>

namespace webots {
class Supervisor;
class Camera;
class Motor;
class Node;
class Field;
}  // namespace webots

namespace lab {

class WebotsApi {
 public:
  WebotsApi();
  ~WebotsApi();

  int step(int timestep);
  void quit(int status);
  double time() const;
  std::string worldPath() const;
  int basicTimeStep() const;
  void enableKeyboard();
  int keyboardKey() const;

  const unsigned char* image(int& width, int& height) const;
  void enableCamera(int timestep);
  double cameraFov() const;
  void setMotorVelocity(double left_rad_s, double right_rad_s);
  void setMotorPositionInf();

  webots::Node* self() const;
  webots::Node* cameraNode() const;
  std::vector<double> nodePosition(webots::Node* node) const;
  std::vector<double> nodeOrientation(webots::Node* node) const;
  void setNodeTranslation(webots::Node* node, const std::vector<double>& xyz);
  void setNodeRotation(webots::Node* node, const std::vector<double>& axis_angle);
  void zeroNodeVelocity(webots::Node* node, const std::string& field_name);

  void setLabel(int id, const std::string& text, double x, double y, double size,
                int colour, double transparency, const std::string& font);

 private:
  webots::Supervisor* robot_{nullptr};
  webots::Camera* camera_{nullptr};
  webots::Motor* left_{nullptr};
  webots::Motor* right_{nullptr};
  webots::Node* self_node_{nullptr};
  webots::Node* camera_node_{nullptr};
  int width_{0};
  int height_{0};
  int timestep_{16};
};

}  // namespace lab
