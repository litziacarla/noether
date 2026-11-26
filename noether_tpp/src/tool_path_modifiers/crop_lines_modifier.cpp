#include <noether_tpp/tool_path_modifiers/crop_lines_modifier.h>
#include <noether_tpp/serialization.h>
#include <noether_tpp/utils.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace noether
{
namespace
{
ToolPaths cropBothEnds(ToolPaths tool_paths, const std::size_t crop)
{
  if (crop == 0 || tool_paths.size() == 0)
    return tool_paths;
  if (tool_paths.size() <= crop * 2)
    return {};

  tool_paths.erase(tool_paths.begin(), tool_paths.begin() + static_cast<std::ptrdiff_t>(crop));
  tool_paths.erase(tool_paths.end() - static_cast<std::ptrdiff_t>(crop), tool_paths.end());
  return tool_paths;
}

std::vector<ToolPaths> splitByDirection(ToolPaths tool_paths)
{
  std::vector<ToolPaths> groups;
  ToolPaths current;
  Eigen::Vector3d reference = Eigen::Vector3d::Zero();
  bool have_reference = false;

  for (ToolPath& path : tool_paths)
  {
    Eigen::Vector3d direction = Eigen::Vector3d::Zero();
    bool have_direction = false;
    try
    {
      direction = estimateToolPathDirection(path);
      have_direction = direction.allFinite() && direction.squaredNorm() > 0.0;
    }
    catch (const std::runtime_error&)
    {
      have_direction = false;
    }

    if (have_direction && have_reference && std::abs(direction.normalized().dot(reference.normalized())) < 0.5)
    {
      groups.push_back(std::move(current));
      current.clear();
      reference = direction;
    }
    else if (have_direction && !have_reference)
    {
      reference = direction;
      have_reference = true;
    }

    current.push_back(std::move(path));
  }

  if (!current.empty())
    groups.push_back(std::move(current));
  return groups;
}
}  // namespace

CropLinesToolPathModifier::CropLinesToolPathModifier(const int crop_lines)
  : OneTimeToolPathModifier(), crop_lines_(std::max(crop_lines, 0))
{
}

ToolPaths CropLinesToolPathModifier::modify(ToolPaths tool_paths) const
{
  if (crop_lines_ <= 0 || tool_paths.empty())
    return tool_paths;

  const auto crop = static_cast<std::size_t>(crop_lines_);
  ToolPaths cropped;
  for (ToolPaths& group : splitByDirection(std::move(tool_paths)))
  {
    ToolPaths group_cropped = cropBothEnds(std::move(group), crop);
    cropped.insert(cropped.end(), std::make_move_iterator(group_cropped.begin()),
                   std::make_move_iterator(group_cropped.end()));
  }
  return cropped;
}

}  // namespace noether

namespace YAML
{
/** @cond */
Node convert<noether::CropLinesToolPathModifier>::encode(const noether::CropLinesToolPathModifier& val)
{
  Node node;
  node["crop_lines"] = val.crop_lines_;
  return node;
}

bool convert<noether::CropLinesToolPathModifier>::decode(const Node& node, noether::CropLinesToolPathModifier& val)
{
  val.crop_lines_ = std::max(getMember<int>(node, "crop_lines"), 0);
  return true;
}
/** @endcond */
}  // namespace YAML
