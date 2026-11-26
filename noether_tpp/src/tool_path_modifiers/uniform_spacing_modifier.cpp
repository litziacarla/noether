#include <noether_tpp/tool_path_modifiers/uniform_spacing_modifier.h>
#include <noether_tpp/utils.h>
#include <noether_tpp/serialization.h>
#include <noether_tpp/splines.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace noether
{
namespace
{
std::vector<double> sampleDistances(const double length, const double spacing, const bool include_endpoints)
{
  std::vector<double> distances;
  if (!(length > 0.0))
    return distances;

  if (!(spacing > 0.0))
  {
    distances.push_back(0.0);
    distances.push_back(length);
    return distances;
  }

  const double remainder = std::fmod(length, spacing);
  double distance = remainder < (spacing / 2.0) ? spacing / 2.0 + remainder / 2.0 : remainder / 2.0;
  while (distance < length)
  {
    distances.push_back(distance);
    distance += spacing;
  }

  if (include_endpoints)
  {
    distances.insert(distances.begin(), 0.0);
    distances.push_back(length);
  }
  return distances;
}

Eigen::Isometry3d poseOnSegment(const ToolPathSegment& segment,
                                const std::vector<double>& cumulative,
                                const double distance)
{
  const auto end = std::lower_bound(cumulative.begin(), cumulative.end(), distance);
  if (end == cumulative.begin())
    return segment.front();
  if (end == cumulative.end())
    return segment.back();

  const std::size_t i1 = static_cast<std::size_t>(std::distance(cumulative.begin(), end));
  const std::size_t i0 = i1 - 1;
  const double span = cumulative[i1] - cumulative[i0];
  const double t = span > 1e-12 ? (distance - cumulative[i0]) / span : 0.0;

  const Eigen::Vector3d position = (1.0 - t) * segment[i0].translation() + t * segment[i1].translation();
  Eigen::Vector3d normal = (1.0 - t) * segment[i0].linear().col(2) + t * segment[i1].linear().col(2);
  if (normal.squaredNorm() < 1e-12)
    normal = segment[i0].linear().col(2);
  normal.normalize();

  Eigen::Vector3d travel = segment[i1].translation() - segment[i0].translation();
  if (travel.squaredNorm() < 1e-12)
    travel = segment[i0].linear().col(0);
  Eigen::Vector3d y = normal.cross(travel);
  if (y.squaredNorm() < 1e-12)
    return segment[i0];
  y.normalize();
  const Eigen::Vector3d x = y.cross(normal).normalized();

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = position;
  pose.linear().col(0) = x;
  pose.linear().col(1) = y;
  pose.linear().col(2) = normal;
  return pose;
}

ToolPathSegment resampleLinear(const ToolPathSegment& segment, const double spacing, const bool include_endpoints)
{
  std::vector<double> cumulative(segment.size(), 0.0);
  for (std::size_t i = 1; i < segment.size(); ++i)
    cumulative[i] = cumulative[i - 1] + (segment[i].translation() - segment[i - 1].translation()).norm();

  const std::vector<double> distances = sampleDistances(cumulative.back(), spacing, include_endpoints);
  if (distances.empty())
    return segment;

  ToolPathSegment output;
  output.reserve(distances.size());
  for (const double distance : distances)
    output.push_back(poseOnSegment(segment, cumulative, distance));
  return output;
}
}  // namespace
UniformSpacingModifier::UniformSpacingModifier(const double point_spacing,
                                               const long spline_degree,
                                               const bool include_endpoints)
  : ToolPathModifier()
  , point_spacing_(point_spacing)
  , spline_degree_(spline_degree)
  , include_endpoints_(include_endpoints)
{
}

noether::ToolPathSegment UniformSpacingModifier::resample(const noether::ToolPathSegment& segment) const
{
  if (segment.size() < spline_degree_ + 2)
    throw std::runtime_error("Spline cannot be fit to tool path segment with less than degree+2 waypoints");

  // Extract the spline points
  Eigen::Matrix3Xd points(3, segment.size());
  for (std::size_t i = 0; i < segment.size(); ++i)
    points.col(i) = segment[i].translation();

  // Interpolate the spline
  const Eigen::Spline3d spline = Eigen::SplineFitting<Eigen::Spline3d>::Interpolate(points, spline_degree_);

  // Compute the length of the spline and estimate the number of new samples
  std::vector<double> u = computeEquidistantKnots(spline, point_spacing_, include_endpoints_);

  // Allocate the output segment
  noether::ToolPathSegment output;
  output.reserve(u.size());

  // Use the first waypoint z-axis as the reference normal
  Eigen::Vector3d ref_z = segment.front().matrix().col(2).head<3>();

  for (std::size_t i = 0; i < u.size(); ++i)
  {
    Eigen::Isometry3d pose = sample(spline, u[i], ref_z);
    output.push_back(pose);

    // Update the reference z-axis for the next waypoint
    ref_z = pose.matrix().col(2).head<3>();
  }

  return output;
}

ToolPaths UniformSpacingModifier::modify(ToolPaths tool_paths) const
{
  ToolPaths output;
  output.reserve(tool_paths.size());

  for (const ToolPath& tool_path : tool_paths)
  {
    ToolPath tp;
    tp.reserve(tool_path.size());

    for (const ToolPathSegment& segment : tool_path)
    {
      // A grid cut through one mesh edge has only two waypoints. A spline of degree 1 needs three,
      // so space those cuts along the straight segment instead of aborting the whole plan.
      if (segment.size() < static_cast<std::size_t>(std::max(spline_degree_, 0L)) + 2)
      {
        if (segment.size() >= 2)
          tp.push_back(resampleLinear(segment, point_spacing_, include_endpoints_));
        continue;
      }
      tp.push_back(resample(segment));
    }

    if (!tp.empty())
      output.push_back(std::move(tp));
  }

  return output;
}

}  // namespace noether

namespace YAML
{
/** @cond */
Node convert<noether::UniformSpacingModifier>::encode(const noether::UniformSpacingModifier& val)
{
  Node node;
  node["point_spacing"] = val.point_spacing_;
  node["spline_degree"] = val.spline_degree_;
  node["include_endpoints"] = val.include_endpoints_;
  return node;
}

bool convert<noether::UniformSpacingModifier>::decode(const Node& node, noether::UniformSpacingModifier& val)
{
  val.point_spacing_ = getMember<double>(node, "point_spacing");
  val.spline_degree_ = getMember<long>(node, "spline_degree");
  val.include_endpoints_ = getMember<bool>(node, "include_endpoints");
  return true;
}
/** @endcond */

}  // namespace YAML
