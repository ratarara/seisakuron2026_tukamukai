// 固定置き場のピース割り当てと到達範囲判定（ROS 非依存）
#ifndef TUKAMUKAI__TRAY_LAYOUT_HPP_
#define TUKAMUKAI__TRAY_LAYOUT_HPP_

#include <string>
#include <vector>

#include "tukamukai/solver.hpp"

namespace tukamukai
{

struct TraySpot
{
  char kind;
  double x;
  double y;
  double yaw_deg;
};

// 解の順に、同じ種類の置き場を先頭から割り当てる。個数が一致しなければ失敗。
bool assign_tray_spots(
  const std::vector<Placement> & solution, const std::vector<TraySpot> & tray,
  std::vector<TraySpot> & assigned, std::string & error);

// 全座標が base_link 原点から max_reach 以内かを判定する。
bool all_within_reach(const std::vector<std::pair<double, double>> & points, double max_reach);

}  // namespace tukamukai

#endif  // TUKAMUKAI__TRAY_LAYOUT_HPP_
