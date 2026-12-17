#pragma once

#include <explore/frontier_search.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>

// The pinned upstream defines this function in a non-inline header already
// included by frontier_search.cpp. Reuse that translation unit's definition.
namespace frontier_exploration {
std::vector<unsigned int> nhood4(unsigned int, const nav2_costmap_2d::Costmap2D&);
}

struct SimViewpoint {
  geometry_msgs::msg::Point position;
  double yaw = 0.0;
  unsigned int cost = 0;
  int path_cells = 0;
};

// Keep Explore's frontier ranking. Project each frontier onto the component
// reachable from the robot in the same inflated grid used by Nav2's A*.
template<class Visited>
bool selectViewpoint(nav2_costmap_2d::Costmap2D& grid,
                     const geometry_msgs::msg::Point& robot,
                     const std::vector<frontier_exploration::Frontier>& frontiers,
                     Visited visited, SimViewpoint& result)
{
  using namespace frontier_exploration;
  unsigned int x, y;
  if (!grid.worldToMap(robot.x, robot.y, x, y) || grid.getCost(x, y) >= 253)
    return false;
  const auto start = grid.getIndex(x, y);
  const auto count = grid.getSizeInCellsX() * grid.getSizeInCellsY();
  std::vector<unsigned int> parent(count, count);
  std::vector<int> depth(count, 0);
  std::queue<unsigned int> queue;
  queue.push(start);
  parent[start] = start;
  while (!queue.empty()) {
    const auto cell = queue.front();
    queue.pop();
    for (const auto next : nhood4(cell, grid)) {
      if (parent[next] != count || grid.getCost(next) >= 253) continue;
      parent[next] = cell;
      depth[next] = depth[cell] + 1;
      queue.push(next);
    }
  }

  const auto backoff = std::max(1, static_cast<int>(std::ceil(0.30 / grid.getResolution())));
  for (const auto& frontier : frontiers) {
    double best = std::numeric_limits<double>::infinity();
    auto consider = [&](const geometry_msgs::msg::Point& edge) {
      if (!grid.worldToMap(edge.x, edge.y, x, y)) return;
      for (auto cell : nhood4(grid.getIndex(x, y), grid)) {
        if (parent[cell] == count || depth[cell] <= backoff) continue;
        for (int step = 0; step < backoff; ++step) cell = parent[cell];
        if (depth[cell] * grid.getResolution() < 0.20) continue;
        geometry_msgs::msg::Point view;
        unsigned int vx, vy;
        grid.indexToCells(cell, vx, vy);
        grid.mapToWorld(vx, vy, view.x, view.y);
        const auto cost = grid.getCost(cell);
        if (cost >= 100 || visited(view)) continue;
        const double score = std::hypot(edge.x - frontier.centroid.x, edge.y - frontier.centroid.y)
                           + 0.01 * cost + 0.10 * depth[cell] * grid.getResolution();
        if (score >= best) continue;
        best = score;
        result.position = view;
        result.yaw = std::atan2(edge.y - view.y, edge.x - view.x);
        result.cost = cost;
        result.path_cells = depth[cell];
      }
    };
    consider(frontier.initial);
    for (const auto& edge : frontier.points) consider(edge);
    if (std::isfinite(best)) return true;
  }
  return false;
}
