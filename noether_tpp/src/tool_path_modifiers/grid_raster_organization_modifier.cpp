#include <noether_tpp/tool_path_modifiers/grid_raster_organization_modifier.h>
#include <noether_tpp/utils.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace noether
{
namespace
{
void alignPath(ToolPath& tool_path, const Eigen::Vector3d& direction)
{
  for (ToolPathSegment& segment : tool_path)
  {
    if (segment.size() < 2)
      continue;
    if ((segment.back().translation() - segment.front().translation()).dot(direction) < 0.0)
      std::reverse(segment.begin(), segment.end());
  }

  if (tool_path.empty() || tool_path.front().empty())
    return;

  const Eigen::Vector3d origin = tool_path.front().front().translation();
  std::sort(tool_path.begin(), tool_path.end(), [&](const ToolPathSegment& a, const ToolPathSegment& b) {
    if (a.empty() || b.empty())
      return a.empty() && !b.empty();
    const double a_distance = (a.front().translation() - origin).dot(direction);
    const double b_distance = (b.front().translation() - origin).dot(direction);
    return a_distance < b_distance;
  });
}

void orderGroup(ToolPaths& group, const Eigen::Vector3d& segment_direction)
{
  const auto has_waypoint = [](const ToolPath& path) { return !path.empty() && !path.front().empty(); };
  if (group.size() < 2 || !has_waypoint(group.front()) || !has_waypoint(group.back()))
    return;

  const Eigen::Vector3d raster_direction = estimateRasterDirection(group, segment_direction);
  const Eigen::Vector3d origin = group.front().front().front().translation();
  std::sort(group.begin(), group.end(), [&](const ToolPath& a, const ToolPath& b) {
    if (a.empty() || a.front().empty() || b.empty() || b.front().empty())
      return false;
    const double a_distance = (a.front().front().translation() - origin).dot(raster_direction);
    const double b_distance = (b.front().front().translation() - origin).dot(raster_direction);
    return a_distance < b_distance;
  });
}
}  // namespace

ToolPaths GridRasterOrganizationModifier::modify(ToolPaths tool_paths) const
{
  tool_paths.erase(std::remove_if(tool_paths.begin(), tool_paths.end(),
                                  [](const ToolPath& path) {
                                    return path.empty() ||
                                           std::all_of(path.begin(), path.end(),
                                                       [](const ToolPathSegment& segment) { return segment.size() < 2; });
                                  }),
                   tool_paths.end());
  if (tool_paths.empty())
    return tool_paths;

  std::vector<Eigen::Vector3d> directions;
  directions.reserve(tool_paths.size());
  for (const ToolPath& path : tool_paths)
    directions.push_back(estimateToolPathDirection(path));

  for (std::size_t i = 0; i < tool_paths.size(); ++i)
    alignPath(tool_paths[i], directions[i]);

  std::size_t split = tool_paths.size();
  for (std::size_t i = 1; i < directions.size(); ++i)
  {
    if (std::abs(directions[i].normalized().dot(directions.front().normalized())) < 0.5)
    {
      split = i;
      break;
    }
  }

  if (split == tool_paths.size())
  {
    orderGroup(tool_paths, directions.front());
    return tool_paths;
  }

  ToolPaths primary(tool_paths.begin(), tool_paths.begin() + static_cast<std::ptrdiff_t>(split));
  ToolPaths secondary(tool_paths.begin() + static_cast<std::ptrdiff_t>(split), tool_paths.end());
  orderGroup(primary, directions.front());
  orderGroup(secondary, directions[split]);

  tool_paths = std::move(primary);
  tool_paths.insert(tool_paths.end(), std::make_move_iterator(secondary.begin()), std::make_move_iterator(secondary.end()));
  return tool_paths;
}

}  // namespace noether
