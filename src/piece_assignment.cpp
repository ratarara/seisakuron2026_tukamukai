#include "tukamukai/piece_assignment.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <sstream>

#include "tukamukai/grasp_yaw.hpp"

namespace tukamukai
{

std::optional<char> kind_from_frame(const std::string & frame, const std::string & prefix)
{
  // prefix + 種類1文字 + '_' + 数字1文字以上
  if (frame.size() < prefix.size() + 3 || frame.compare(0, prefix.size(), prefix) != 0) {
    return std::nullopt;
  }
  const char kind = frame[prefix.size()];
  if (std::find(kKinds.begin(), kKinds.end(), kind) == kKinds.end() ||
    frame[prefix.size() + 1] != '_')
  {
    return std::nullopt;
  }
  const std::string number = frame.substr(prefix.size() + 2);
  if (!std::all_of(
      number.begin(), number.end(), [](unsigned char c) {return std::isdigit(c) != 0;}))
  {
    return std::nullopt;
  }
  return kind;
}

std::optional<std::vector<size_t>> assign_pieces(
  const std::vector<Placement> & solution, const std::vector<DetectedPiece> & detected,
  std::string & error)
{
  // 種類ごとに、見つけたピースの番号をフレーム名の順に並べる
  std::vector<size_t> sorted(detected.size());
  std::iota(sorted.begin(), sorted.end(), 0);
  std::sort(
    sorted.begin(), sorted.end(),
    [&detected](size_t a, size_t b) {return detected[a].frame < detected[b].frame;});
  std::map<char, std::vector<size_t>> by_kind;
  for (size_t i : sorted) {
    by_kind[detected[i].kind].push_back(i);
  }

  std::map<char, int> need;
  for (const auto & p : solution) {
    ++need[p.kind];
  }
  error.clear();
  for (const auto & [kind, n] : need) {
    const int have = static_cast<int>(by_kind[kind].size());
    if (have < n) {
      error += std::string(error.empty() ? "" : ", ") + kind + ": need " + std::to_string(n) +
        ", found " + std::to_string(have);
    }
  }
  if (!error.empty()) {
    return std::nullopt;
  }

  std::map<char, size_t> used;
  std::vector<size_t> order;
  for (const auto & p : solution) {
    order.push_back(by_kind[p.kind][used[p.kind]++]);
  }
  return order;
}

bool in_case(double x, double y, const CaseFrame & frame, int rows, int cols, double margin)
{
  // ケース座標（x 軸＝行が増える向き、y 軸＝列が増える向き）に直す
  const double dx = x - frame.x;
  const double dy = y - frame.y;
  const double c = std::cos(frame.yaw);
  const double s = std::sin(frame.yaw);
  const double u = c * dx + s * dy;
  const double v = -s * dx + c * dy;
  return u >= -margin && u <= rows * frame.cell_size + margin &&
         v >= -margin && v <= cols * frame.cell_size + margin;
}

std::optional<size_t> choose_piece(
  const std::vector<DetectedPiece> & detected, char kind, const CaseFrame & frame, int rows,
  int cols, double margin)
{
  std::optional<size_t> best;
  for (size_t i = 0; i < detected.size(); ++i) {
    const auto & d = detected[i];
    if (d.kind != kind || in_case(d.x, d.y, frame, rows, cols, margin)) {continue;}
    if (!best || d.frame < detected[*best].frame) {best = i;}
  }
  return best;
}

std::optional<Placement> snap_to_case(
  const DetectedPiece & piece, const CaseFrame & frame, const int rows, const int cols,
  const double max_shift_cells, const double max_turn_deg)
{
  // base_link → ケース座標
  const double c = std::cos(frame.yaw);
  const double s = std::sin(frame.yaw);
  const double dx = piece.x - frame.x;
  const double dy = piece.y - frame.y;
  const double x = c * dx + s * dy;
  const double y = -s * dx + c * dy;
  const double yaw = normalize_angle(piece.yaw - frame.yaw);
  const double period = piece_symmetry_deg(piece.kind);
  std::optional<Placement> best;
  double best_cost = std::numeric_limits<double>::infinity();
  for (const auto & [rotation, shape] : orientations(piece.kind)) {
    for (int r0 = 0; r0 < rows; ++r0) {
      for (int c0 = 0; c0 < cols; ++c0) {
        Placement p{piece.kind, rotation, {}};
        bool inside = true;
        for (size_t k = 0; k < shape.size(); ++k) {
          p.cells[k] = {shape[k].row + r0, shape[k].col + c0};
          inside = inside && p.cells[k].row < rows && p.cells[k].col < cols;
        }
        if (!inside) {continue;}
        const auto at = placement_in_case(p, frame.cell_size);
        const double shift = std::hypot(at.x - x, at.y - y) / frame.cell_size;
        double turn = std::fmod(
          std::fabs(normalize_deg((yaw - at.yaw) * 180.0 / M_PI)), period);
        turn = std::min(turn, period - turn);
        if (shift > max_shift_cells || turn > max_turn_deg) {continue;}
        const double cost = shift + turn / 90.0;
        if (cost < best_cost) {
          best_cost = cost;
          best = p;
        }
      }
    }
  }
  return best;
}

std::optional<std::vector<Placement>> placed_in_case(
  const std::vector<DetectedPiece> & detected, const CaseFrame & frame, const int rows,
  const int cols, const double margin, std::string & error)
{
  std::vector<Placement> placed;
  std::set<Cell> used;
  std::ostringstream problems;
  for (const auto & d : detected) {
    if (!in_case(d.x, d.y, frame, rows, cols, margin)) {continue;}
    const auto p = snap_to_case(d, frame, rows, cols);
    if (!p) {
      problems << " " << d.kind << " at (" << d.x << ", " << d.y << ") is not on the grid;";
      continue;
    }
    bool overlap = false;
    for (const auto & cell : p->cells) {
      overlap = overlap || used.count(cell) > 0;
    }
    if (overlap) {
      problems << " " << d.kind << " at (" << d.x << ", " << d.y << ") overlaps another piece;";
      continue;
    }
    used.insert(p->cells.begin(), p->cells.end());
    placed.push_back(*p);
  }
  error = problems.str();
  if (!error.empty()) {return std::nullopt;}
  return placed;
}

}  // namespace tukamukai
