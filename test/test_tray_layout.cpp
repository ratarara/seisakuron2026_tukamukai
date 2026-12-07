#include "tukamukai/tray_layout.hpp"

#include <gtest/gtest.h>

TEST(TrayLayout, AssignsKindsInTrayOrder)
{
  auto solution = tukamukai::solve(4, 4, {{'I', 1}, {'S', 1}, {'L', 2}});
  ASSERT_TRUE(solution);
  std::vector<tukamukai::TraySpot> tray{
    {'L', 1, 0, 0}, {'I', 2, 0, 0}, {'S', 3, 0, 0}, {'L', 4, 0, 0}};
  std::vector<tukamukai::TraySpot> assigned;
  std::string error;
  ASSERT_TRUE(tukamukai::assign_tray_spots(*solution, tray, assigned, error)) << error;
  ASSERT_EQ(assigned.size(), solution->size());
  for (size_t i = 0; i < assigned.size(); ++i) {
    EXPECT_EQ(assigned[i].kind, (*solution)[i].kind);
                                                                                                 }
}

TEST(TrayLayout, RejectsWrongCounts)
{
  auto solution = tukamukai::solve(4, 4, {{'I', 1}, {'S', 1}, {'L', 2}});
  ASSERT_TRUE(solution);
  std::vector<tukamukai::TraySpot> assigned;
  std::string error;
  EXPECT_FALSE(tukamukai::assign_tray_spots(*solution, {{'I', 1, 0, 0}}, assigned, error));
  EXPECT_FALSE(error.empty());
}

TEST(TrayLayout, ChecksHorizontalRadius)
{
  EXPECT_TRUE(tukamukai::all_within_reach({{0.3, 0.0}, {0.0, -0.3}}, 0.3));
  EXPECT_FALSE(tukamukai::all_within_reach({{0.3, 0.01}}, 0.3));
}
