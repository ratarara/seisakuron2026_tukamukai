#include "tukamukai/place_order.hpp"

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace tukamukai
{
namespace
{

// 盤面のマスを 64 ビットで表す（solve() と同じく 64 マスまで）
using Mask = std::uint64_t;

Mask bit(int cols, const Cell & c)
{
  return Mask{1} << (c.row * cols + c.col);
}

Mask cells_mask(int cols, const Placement & p)
{
  Mask m = 0;
  for (const auto & c : p.cells) {
    m |= bit(cols, c);
  }
  return m;
}

// occupied が埋まっているときに、マス集合 piece を置く様子
PlaceContact contact_of(int rows, int cols, Mask occupied, const Placement & p)
{
  const Mask piece = cells_mask(cols, p);
  // 向き：0 = 行の負（上）、1 = 行の正（下）、2 = 列の負（左）、3 = 列の正（右）
  const int dr[4] = {-1, 1, 0, 0};
  const int dc[4] = {0, 0, -1, 1};
  bool blocked_side[4] = {false, false, false, false};
  PlaceContact r;
  for (const auto & c : p.cells) {
    bool cell_blocked[4];
    for (int d = 0; d < 4; ++d) {
      const Cell n{c.row + dr[d], c.col + dc[d]};
      const bool wall = n.row < 0 || n.row >= rows || n.col < 0 || n.col >= cols;
      const bool blocked = wall || ((occupied & ~piece & bit(cols, n)) != 0);
      cell_blocked[d] = blocked;
      if (blocked) {
        blocked_side[d] = true;
        ++r.contact;
      }
    }
    if ((cell_blocked[0] || cell_blocked[1]) && (cell_blocked[2] || cell_blocked[3])) {
      ++r.corner_cells;
    }
  }
  r.pinched_axes = (blocked_side[0] && blocked_side[1] ? 1 : 0) +
    (blocked_side[2] && blocked_side[3] ? 1 : 0);
  return r;
}

// 同じコストのときに先に置く方が小さくなるキー（角のマスが多い → 接する辺が多い → 元の順）
std::tuple<int, int, size_t> tie_key(const PlaceContact & c, size_t index)
{
  return {-c.corner_cells, -c.contact, index};
}

void check_size(int rows, int cols)
{
  if (rows <= 0 || cols <= 0 || rows * cols > 64) {
    throw std::invalid_argument("order_walls_first: the board must be 1 to 64 cells");
  }
}

}  // namespace

PlaceContact place_contact(
  int rows, int cols, const std::set<Cell> & occupied, const Placement & p)
{
  check_size(rows, cols);
  Mask m = 0;
  for (const auto & c : occupied) {
    m |= bit(cols, c);
  }
  return contact_of(rows, cols, m, p);
}

std::vector<Placement> order_walls_first(
  int rows, int cols, const std::vector<Placement> & solution, const std::set<Cell> & filled)
{
  check_size(rows, cols);
  const size_t n = solution.size();
  Mask base = 0;
  for (const auto & c : filled) {
    base |= bit(cols, c);
  }
  std::vector<Mask> masks(n);
  for (size_t i = 0; i < n; ++i) {
    masks[i] = cells_mask(cols, solution[i]);
  }

  std::vector<Placement> order;
  order.reserve(n);

  if (n > 20) {
    // 多すぎるときは 1 手ずつ：挟まれる軸が少ない → 同じなら tie_key
    std::vector<bool> used(n, false);
    Mask occupied = base;
    for (size_t step = 0; step < n; ++step) {
      size_t best = n;
      std::tuple<int, int, int, size_t> best_key{};
      for (size_t i = 0; i < n; ++i) {
        if (used[i]) {continue;}
        const auto c = contact_of(rows, cols, occupied, solution[i]);
        const auto t = tie_key(c, i);
        const std::tuple<int, int, int, size_t> key{
          c.pinched_axes, std::get<0>(t), std::get<1>(t), i};
        if (best == n || key < best_key) {
          best = i;
          best_key = key;
        }
      }
      used[best] = true;
      occupied |= masks[best];
      order.push_back(solution[best]);
    }
    return order;
  }

  // remain[s]：置いたピースの組 s（ビット i が 1 なら i 番目を置いた）から、残りを全部置く最小コスト
  const size_t full = (size_t{1} << n) - 1;
  std::vector<int> remain(full + 1, std::numeric_limits<int>::max());
  std::vector<Mask> occupied(full + 1, base);
  for (size_t s = 1; s <= full; ++s) {
    size_t low = 0;
    while (((s >> low) & 1) == 0) {++low;}
    occupied[s] = occupied[s & (s - 1)] | masks[low];
  }
  remain[full] = 0;
  for (size_t s = full; s-- > 0; ) {
    for (size_t i = 0; i < n; ++i) {
      if ((s >> i) & 1) {continue;}
      const int cost = contact_of(rows, cols, occupied[s], solution[i]).pinched_axes +
        remain[s | (size_t{1} << i)];
      if (cost < remain[s]) {remain[s] = cost;}
    }
  }

  // 最小コストを保つ手のうち、tie_key が小さいものを選んでいく
  size_t s = 0;
  for (size_t step = 0; step < n; ++step) {
    size_t best = n;
    std::tuple<int, int, size_t> best_key{};
    for (size_t i = 0; i < n; ++i) {
      if ((s >> i) & 1) {continue;}
      const auto c = contact_of(rows, cols, occupied[s], solution[i]);
      if (c.pinched_axes + remain[s | (size_t{1} << i)] != remain[s]) {continue;}
      const auto key = tie_key(c, i);
      if (best == n || key < best_key) {
        best = i;
        best_key = key;
      }
    }
    s |= size_t{1} << best;
    order.push_back(solution[best]);
  }
  return order;
}

}  // namespace tukamukai
