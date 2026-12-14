// 真下向きの平面腕姿勢を求める ROS 非依存の幾何計算
#ifndef TUKAMUKAI__PLANAR_IK_HPP_
#define TUKAMUKAI__PLANAR_IK_HPP_

#include <cmath>
#include <initializer_list>
#include <optional>

namespace tukamukai
{

struct PlanarJoints
{
  double pan;
  double shoulder;
  double elbow;
  double wrist;
};

inline std::optional<PlanarJoints> planar_joints(
  double x, double y, double hand_z, double elbow_min, double elbow_max)
{
  constexpr double shoulder_z = 0.105;
  constexpr double upper = 0.250;
  constexpr double forearm = 0.250;
  constexpr double wrist_offset = 0.019;
  const double r = std::hypot(x, y);
  const double u = r;
  const double v = hand_z + wrist_offset - shoulder_z;
  const double distance2 = u * u + v * v;
  const double cos_bend = (distance2 - upper * upper - forearm * forearm) /
    (2.0 * upper * forearm);
  if (cos_bend < -1.0 || cos_bend > 1.0) {return std::nullopt;}
  const double pan = std::atan2(y, x);
  for (const double bend : {std::acos(cos_bend), -std::acos(cos_bend)}) {
    const double shoulder_forward = std::atan2(u, v) -
      std::atan2(forearm * std::sin(bend), upper + forearm * std::cos(bend));
    const double shoulder = -shoulder_forward;
    const double elbow = -bend;
    const double wrist = std::remainder(-M_PI - shoulder - elbow, 2.0 * M_PI);
    if (shoulder >= -92.0 * M_PI / 180.0 && shoulder <= 92.0 * M_PI / 180.0 &&
      elbow >= elbow_min && elbow <= elbow_max &&
      wrist >= -M_PI / 2.0 && wrist <= M_PI / 2.0)
    {
      return PlanarJoints{pan, shoulder, elbow, wrist};
    }
  }
  return std::nullopt;
}

}  // namespace tukamukai

#endif  // TUKAMUKAI__PLANAR_IK_HPP_
