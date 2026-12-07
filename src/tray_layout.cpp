#include "tukamukai/tray_layout.hpp"

#include <cmath>
#include <map>

namespace tukamukai
{

bool assign_tray_spots(
  const std::vector<Placement> & solution, const std::vector<TraySpot> & tray,
  std::vector<TraySpot> & assigned, std::string & error)
{
  std::map<char, std::vector<TraySpot>> by_kind;
  std::map<char, int> needed;
  for (const auto & spot : tray) {
    by_kind[spot.kind].push_back(spot);
  }
  for (const auto & piece : solution) {
    ++needed[piece.kind];
  }
  for (const auto & [kind, count] : needed) {
    if (static_cast<int>(by_kind[kind].size()) != count) {
      error = std::string("kind ") + kind + ": need " + std::to_string(count) +
        ", tray has " + std::to_string(by_kind[kind].size());
      return false;
    }
  }
  for (const auto & [kind, spots] : by_kind) {
    if (needed[kind] != static_cast<int>(spots.size())) {
      error = std::string("kind ") + kind + ": need " + std::to_string(needed[kind]) +
        ", tray has " + std::to_string(spots.size());
      return false;
    }
  }
  assigned.clear();
  std::map<char, size_t> used;
  for (const auto & piece : solution) {
    assigned.push_back(by_kind[piece.kind][used[piece.kind]++]);
  }
  error.clear();
  return true;
}

bool all_within_reach(const std::vector<std::pair<double, double>> & points, double max_reach)
{
  if (!std::isfinite(max_reach) || max_reach < 0.0) {return false;}
  const double limit2 = max_reach * max_reach;
  for (const auto & point : points) {
    if (!std::isfinite(point.first) || !std::isfinite(point.second) ||
      point.first * point.first + point.second * point.second > limit2)
    {
      return false;
    }
  }
  return true;
}

}  // namespace tukamukai
