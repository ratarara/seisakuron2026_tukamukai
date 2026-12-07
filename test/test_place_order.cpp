// 置く順番の並べ替え（place_order）のテスト

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <set>
#include <vector>

#include "tukamukai/place_order.hpp"
#include "tukamukai/solver.hpp"

namespace
{

using tukamukai::Cell;
using tukamukai::Placement;

Placement make(char kind, std::vector<Cell> cells)
{
  Placement p{kind, 0, {}};
  std::copy(cells.begin(), cells.end(), p.cells.begin());
  return p;
}

// 順番どおりに置いたときの、挟まれる軸の数の合計
int total_pinch(int rows, int cols, const std::vector<Placement> & order)
{
  std::set<Cell> occupied;
  int total = 0;
  for (const auto & p : order) {
    total += tukamukai::place_contact(rows, cols, occupied, p).pinched_axes;
    occupied.insert(p.cells.begin(), p.cells.end());
  }
  return total;
}

bool has_corner(int rows, int cols, const Placement & p)
{
  for (const auto & c : p.cells) {
    if ((c.row == 0 || c.row == rows - 1) && (c.col == 0 || c.col == cols - 1)) {
      return true;
    }
  }
  return false;
}

// 同じピースが 1 回ずつ出てくるか（cells で比べる）
bool same_pieces(const std::vector<Placement> & a, const std::vector<Placement> & b)
{
  std::multiset<Cell> ca, cb;
  for (const auto & p : a) {
    ca.insert(p.cells.begin(), p.cells.end());
  }
  for (const auto & p : b) {
    cb.insert(p.cells.begin(), p.cells.end());
  }
  return a.size() == b.size() && ca == cb;
}

TEST(PlaceContact, CornerWallAndMiddle)
{
  // O を左上の角に置く：上と左が枠。角のマスは (0, 0) だけ
  const auto corner = tukamukai::place_contact(4, 4, {},
      make('O', {{0, 0}, {0, 1}, {1, 0}, {1, 1}}));
  EXPECT_EQ(corner.pinched_axes, 0);
  EXPECT_EQ(corner.corner_cells, 1);
  EXPECT_EQ(corner.contact, 4);

  // 真ん中：どこにも接しない
  const auto middle = tukamukai::place_contact(4, 4, {},
      make('O', {{1, 1}, {1, 2}, {2, 1}, {2, 2}}));
  EXPECT_EQ(middle.pinched_axes, 0);
  EXPECT_EQ(middle.corner_cells, 0);
  EXPECT_EQ(middle.contact, 0);

  // 1 行目いっぱいの I：左右の枠に挟まれる
  const auto row = tukamukai::place_contact(4, 4, {}, make('I', {{0, 0}, {0, 1}, {0, 2}, {0, 3}}));
  EXPECT_EQ(row.pinched_axes, 1);
  EXPECT_EQ(row.contact, 6);

  // 2 行目の I の上下が埋まっている：上下・左右とも挟まれる
  std::set<Cell> occupied;
  for (int c = 0; c < 4; ++c) {
    occupied.insert({0, c});
    occupied.insert({2, c});
  }
  const auto slot =
    tukamukai::place_contact(4, 4, occupied, make('I', {{1, 0}, {1, 1}, {1, 2}, {1, 3}}));
  EXPECT_EQ(slot.pinched_axes, 2);
}

TEST(OrderWallsFirst, Midterm4x4IsOptimalAndStartsAtCorner)
{
  const auto solution = tukamukai::solve(4, 4, {{'I', 1}, {'S', 1}, {'L', 2}});
  ASSERT_TRUE(solution.has_value());
  const auto order = tukamukai::order_walls_first(4, 4, *solution);

  EXPECT_TRUE(same_pieces(order, *solution));
  EXPECT_TRUE(has_corner(4, 4, order.front()));

  // 24 通りを全部試して、合計が最小になっているか
  std::vector<int> idx(solution->size());
  for (size_t i = 0; i < idx.size(); ++i) {
    idx[i] = static_cast<int>(i);
                                                                        }
  int best = 1000;
  do {
    std::vector<Placement> perm;
    for (int i : idx) {
      perm.push_back((*solution)[i]);
    }
    best = std::min(best, total_pinch(4, 4, perm));
  } while (std::next_permutation(idx.begin(), idx.end()));
  EXPECT_EQ(total_pinch(4, 4, order), best);
}

TEST(OrderWallsFirst, RowsFromOneSide)
{
  // I を 4 本、ソルバーがばらばらの行の順に出したとき：端の行から順に積み、
  // 両側を埋めてから真ん中に入れる（挟まれる回数が増える）置き方をしない
  auto row = [](int r) {return make('I', {{r, 0}, {r, 1}, {r, 2}, {r, 3}});};
  const std::vector<Placement> solution{row(1), row(3), row(0), row(2)};
  const auto order = tukamukai::order_walls_first(4, 4, solution);
  ASSERT_EQ(order.size(), 4u);
  EXPECT_TRUE(same_pieces(order, solution));
  EXPECT_TRUE(order.front().cells[0].row == 0 || order.front().cells[0].row == 3);
  // どの順でも最後は上下左右を挟まれる（2）ので、最小は 1 + 1 + 1 + 2 = 5
  EXPECT_EQ(total_pinch(4, 4, order), 5);
  EXPECT_LT(total_pinch(4, 4, order), total_pinch(4, 4, solution));
}

TEST(OrderWallsFirst, Final8x8IsFastAndNotWorse)
{
  const auto solution = tukamukai::solve(
    8, 8, {{'I', 2}, {'O', 3}, {'T', 2}, {'S', 2}, {'Z', 2}, {'J', 3}, {'L', 2}});
  ASSERT_TRUE(solution.has_value());
  const auto start = std::chrono::steady_clock::now();
  const auto order = tukamukai::order_walls_first(8, 8, *solution);
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_TRUE(same_pieces(order, *solution));
  EXPECT_TRUE(has_corner(8, 8, order.front()));
  EXPECT_LE(total_pinch(8, 8, order), total_pinch(8, 8, *solution));
  EXPECT_LT(elapsed.count(), 2.0);
}

TEST(OrderWallsFirst, FilledCellsCountAsBlocked)
{
  // 左半分が最初から埋まっている 4×4 に、右半分の O を 2 つ置く
  std::set<Cell> filled;
  for (int r = 0; r < 4; ++r) {
    filled.insert({r, 0});
    filled.insert({r, 1});
  }
  const auto top = make('O', {{0, 2}, {0, 3}, {1, 2}, {1, 3}});
  const auto bottom = make('O', {{2, 2}, {2, 3}, {3, 2}, {3, 3}});
  const auto c = tukamukai::place_contact(4, 4, filled, top);
  EXPECT_EQ(c.pinched_axes, 1);  // 左（埋めてあるマス）と右（枠）に挟まれる
  const auto order = tukamukai::order_walls_first(4, 4, {bottom, top}, filled);
  ASSERT_EQ(order.size(), 2u);
  EXPECT_TRUE(same_pieces(order, {bottom, top}));
}

}  // namespace
