// ソルバーの解を、ロボットが置きやすい順番に並べ替える（ROS に依存しない、#91）
//
// ピースの外形とケースのすき間はほぼ 0 で、置く位置は補正しても約 2 mm ずれる。
// すでに置いたピースや枠に「両側から挟まれる」すき間に後から入れると、どちらにずれても当たって
// 乗り上げる。片側だけがふさがっているなら、反対側にずれても当たらない。
//
// そこで、置くときに挟まれる軸の数（行の向き・列の向きのそれぞれで、両側がふさがっているか。0〜2）を
// コストとし、全部置くまでの合計が最小になる順番を選ぶ（置いたピースの組ごとに残りの最小コストを
// 求める動的計画法。16 個でも 2^16 通りなので一瞬）。その場で一番よいものを選ぶだけだと、
// 後でひどく挟まれる置き方が残るため、全体で見る。
//
// 合計が同じ順番が複数あるときは、各手で次の順に選ぶ：
//   1. 角に入るマスが多い（行・列の両方の向きで、片側が枠か置いたピース。始めはケースの角）
//   2. 枠や置いたピースに接する辺が多い（角から詰めて育て、宙に浮いたピースを作らない）
//   3. ソルバーの出力の順
//
// 使い方:
//   auto order = tukamukai::order_walls_first(4, 4, *solution);
#ifndef TUKAMUKAI__PLACE_ORDER_HPP_
#define TUKAMUKAI__PLACE_ORDER_HPP_

#include <set>
#include <vector>

#include "tukamukai/solver.hpp"

namespace tukamukai
{

// 1 個を置くときの様子
struct PlaceContact
{
  int pinched_axes = 0;  // 両側がふさがっている軸の数（0〜2）。大きいほど入れにくい
  int corner_cells = 0;  // 角に入るマス（行・列の両方の向きで、どちらか片側がふさがっている）の数
  int contact = 0;       // 枠・置いたピース・埋めてあったマスに接する辺の数
};

// occupied（すでに埋まっているマス）がある盤面に p を置くときの様子
PlaceContact place_contact(
  int rows, int cols, const std::set<Cell> & occupied, const Placement & p);

// 置きやすい順番に並べ替える。filled は最初から埋めてあるマス（solve() と同じ）
// 解のピースが 20 個を超えるときは、動的計画法の代わりに 1 手ずつ選ぶ
std::vector<Placement> order_walls_first(
  int rows, int cols, const std::vector<Placement> & solution,
  const std::set<Cell> & filled = {});

}  // namespace tukamukai

#endif  // TUKAMUKAI__PLACE_ORDER_HPP_
