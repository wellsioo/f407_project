/** @file radar_pose.hpp
 *  @brief MG996R 雷达挡位与静态外参的一致性检查。伸出量由人工测量，单位 mm。
 */
#pragma once
#include <cmath>

namespace gx {
inline bool radar_pose_matches(double actual, double measured) {
    return std::isfinite(actual) && actual >= 0. && actual <= 72. && actual == measured;
}
} // namespace gx
