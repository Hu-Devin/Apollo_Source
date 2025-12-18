/******************************************************************************
 * Copyright 2017 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/**
 * @file:
 **/

#include "modules/map/pnc_map/route_segments.h"

#include <algorithm>

#include "modules/common/util/util.h"

namespace apollo {
namespace hdmap {
namespace {

// Minimum error in lane segmentation.
constexpr double kSegmentationEpsilon = 0.5;
}  // namespace

const std::string &RouteSegments::Id() const { return id_; }

void RouteSegments::SetId(const std::string &id) { id_ = id; }

void RouteSegments::SetCanExit(bool can_exit) { can_exit_ = can_exit; }

bool RouteSegments::CanExit() const { return can_exit_; }

bool RouteSegments::StopForDestination() const { return stop_for_destination_; }

void RouteSegments::SetStopForDestination(bool stop_for_destination) {
  stop_for_destination_ = stop_for_destination;
}

bool RouteSegments::WithinLaneSegment(const LaneSegment &lane_segment,
                                      const LaneWaypoint &waypoint) {
  return waypoint.lane &&
         lane_segment.lane->id().id() == waypoint.lane->id().id() &&
         lane_segment.start_s - kSegmentationEpsilon <= waypoint.s &&
         lane_segment.end_s + kSegmentationEpsilon >= waypoint.s;
}

bool RouteSegments::WithinLaneSegment(const LaneSegment &lane_segment,
                                      const routing::LaneWaypoint &waypoint) {
  return lane_segment.lane && lane_segment.lane->id().id() == waypoint.id() &&
         lane_segment.start_s - kSegmentationEpsilon <= waypoint.s() &&
         lane_segment.end_s + kSegmentationEpsilon >= waypoint.s();
}

bool RouteSegments::WithinLaneSegment(const routing::LaneSegment &lane_segment,
                                      const LaneWaypoint &waypoint) {
  return waypoint.lane && lane_segment.id() == waypoint.lane->id().id() &&
         lane_segment.start_s() - kSegmentationEpsilon <= waypoint.s &&
         lane_segment.end_s() + kSegmentationEpsilon >= waypoint.s;
}

bool RouteSegments::WithinLaneSegment(const routing::LaneSegment &lane_segment,
                                      const routing::LaneWaypoint &waypoint) {
  return lane_segment.id() == waypoint.id() &&
         lane_segment.start_s() - kSegmentationEpsilon <= waypoint.s() &&
         lane_segment.end_s() + kSegmentationEpsilon >= waypoint.s();
}

bool RouteSegments::Stitch(const RouteSegments &other) {
  auto first_waypoint = FirstWaypoint();
  bool has_overlap = IsWaypointOnSegment(other.FirstWaypoint());
  if (other.IsWaypointOnSegment(first_waypoint)) {
    auto iter = other.begin();
    while (iter != other.end() && !WithinLaneSegment(*iter, first_waypoint)) {
      ++iter;
    }
    begin()->start_s = std::min(begin()->start_s, iter->start_s);
    begin()->end_s = std::max(begin()->end_s, iter->end_s);
    insert(begin(), other.begin(), iter);
    has_overlap = true;
  }
  auto last_waypoint = LastWaypoint();
  if (other.IsWaypointOnSegment(last_waypoint)) {
    auto iter = other.rbegin();
    while (iter != other.rend() && !WithinLaneSegment(*iter, last_waypoint)) {
      ++iter;
    }
    back().start_s = std::min(back().start_s, iter->start_s);
    back().end_s = std::max(back().end_s, iter->end_s);
    insert(end(), iter.base(), other.end());
    has_overlap = true;
  }
  return has_overlap;
}

const LaneWaypoint &RouteSegments::RouteEndWaypoint() const {
  return route_end_waypoint_;
}

bool RouteSegments::IsOnSegment() const { return is_on_segment_; }

void RouteSegments::SetIsOnSegment(bool on_segment) {
  is_on_segment_ = on_segment;
}

bool RouteSegments::IsNeighborSegment() const { return is_neighbor_; }

void RouteSegments::SetIsNeighborSegment(bool is_neighbor) {
  is_neighbor_ = is_neighbor;
}

void RouteSegments::SetRouteEndWaypoint(const LaneWaypoint &waypoint) {
  route_end_waypoint_ = waypoint;
}

LaneWaypoint RouteSegments::FirstWaypoint() const {
  return LaneWaypoint(front().lane, front().start_s, 0.0);
}

LaneWaypoint RouteSegments::LastWaypoint() const {
  return LaneWaypoint(back().lane, back().end_s, 0.0);
}

void RouteSegments::SetProperties(const RouteSegments &other) {
  route_end_waypoint_ = other.RouteEndWaypoint();
  can_exit_ = other.CanExit();
  is_on_segment_ = other.IsOnSegment();
  next_action_ = other.NextAction();
  previous_action_ = other.PreviousAction();
  id_ = other.Id();
  stop_for_destination_ = other.StopForDestination();
}

double RouteSegments::Length(const RouteSegments &segments) {
  double s = 0.0;
  for (const auto &seg : segments) {
    s += seg.Length();
  }
  return s;
}

bool RouteSegments::GetProjection(const common::PointENU &point_enu,
                                  common::SLPoint *sl_point,
                                  LaneWaypoint *waypoint) const {
  return GetProjection({point_enu.x(), point_enu.y()}, sl_point, waypoint);
}

bool RouteSegments::IsConnectedSegment(const RouteSegments &other) const {
  if (empty() || other.empty()) {
    return false;
  }
  if (IsWaypointOnSegment(other.FirstWaypoint())) {
    return true;
  }
  if (IsWaypointOnSegment(other.LastWaypoint())) {
    return true;
  }
  if (other.IsWaypointOnSegment(FirstWaypoint())) {
    return true;
  }
  if (other.IsWaypointOnSegment(LastWaypoint())) {
    return true;
  }
  return false;
}

bool RouteSegments::Shrink(const common::math::Vec2d &point,
                           const double look_backward,
                           const double look_forward) {
  common::SLPoint sl_point;
  LaneWaypoint waypoint;
  if (!GetProjection(point, &sl_point, &waypoint)) {
    AERROR << "failed to project " << point.DebugString() << " to segment";
    return false;
  }
  return Shrink(sl_point.s(), look_backward, look_forward);
}

bool RouteSegments::Shrink(const double s, const double look_backward,
                           const double look_forward) {
  LaneWaypoint waypoint;
  if (!GetWaypoint(s, &waypoint)) {
    return false;
  }
  return Shrink(s, waypoint, look_backward, look_forward);
}

bool RouteSegments::Shrink(const double s, const LaneWaypoint &waypoint,
                           const double look_backward,
                           const double look_forward) {
  double acc_s = 0.0;
  auto iter = begin();
  while (iter != end() && acc_s + iter->Length() < s - look_backward) {
    acc_s += iter->Length();
    ++iter;
  }
  if (iter == end()) {
    return true;
  }
  iter->start_s =
      std::max(iter->start_s, s - look_backward - acc_s + iter->start_s);
  if (iter->Length() < kSegmentationEpsilon) {
    ++iter;
  }
  erase(begin(), iter);

  iter = begin();
  acc_s = 0.0;
  while (iter != end() && !WithinLaneSegment(*iter, waypoint)) {
    ++iter;
  }
  if (iter == end()) {
    return true;
  }
  acc_s = iter->end_s - waypoint.s;
  if (acc_s >= look_forward) {
    iter->end_s = waypoint.s + look_forward;
    ++iter;
    erase(iter, end());
    return true;
  }
  ++iter;
  while (iter != end() && acc_s + iter->Length() < look_forward) {
    acc_s += iter->Length();
    ++iter;
  }
  if (iter == end()) {
    return true;
  }
  iter->end_s = std::min(iter->end_s, look_forward - acc_s + iter->start_s);
  erase(iter + 1, end());
  return true;
}

bool RouteSegments::GetWaypoint(const double s, LaneWaypoint *waypoint) const {
  double accumulated_s = 0.0;
  bool has_projection = false;
  for (auto iter = begin(); iter != end();
       accumulated_s += (iter->end_s - iter->start_s), ++iter) {
    if (accumulated_s - kSegmentationEpsilon < s &&
        s < accumulated_s + iter->end_s - iter->start_s +
                kSegmentationEpsilon) {
      waypoint->lane = iter->lane;
      waypoint->s = s - accumulated_s + iter->start_s;
      if (waypoint->s < iter->start_s) {
        waypoint->s = iter->start_s;
      } else if (waypoint->s > iter->end_s) {
        waypoint->s = iter->end_s;
      }
      has_projection = true;
      break;
    }
  }
  return has_projection;
}

bool RouteSegments::GetProjection(const common::math::Vec2d &point,
                                  common::SLPoint *sl_point,
                                  LaneWaypoint *waypoint) const {
  // 该函的主要目的，将三维坐标点投影到 当前的 RouteSegments 上，sl 的长度是基于 RouteSegments 中多段 LaneSegments的起点
  //waypoint 还是lane上点
  double min_l = std::numeric_limits<double>::infinity();
  double accumulated_s = 0.0;
  bool has_projection = false;
  for (auto iter = begin(); iter != end();   //提取RouteSegments 中的 LaneSegment ,并迭代
       accumulated_s += (iter->end_s - iter->start_s), ++iter) {
        //迭代器的语法，iter->lane 相当于 (*iter).lane
    double lane_s = 0.0;
    double lane_l = 0.0;
    if (!iter->lane->GetProjection(point, &lane_s, &lane_l)) {    //LaneInfo.GetPrjection() 
      //将point 投影到 车道，获取 s/l 的大小，有正负，且定义会有对应的投影点
      // Lane_l 是point到lane 的最小距离
      ////详细定义在modules/map/hdmap/hdmap_common.cc
      AERROR << "Failed to get projection from point " << point.DebugString()
             << " on lane " << iter->lane->id().id();
      return false;
    }
    if (lane_s < iter->start_s - kSegmentationEpsilon ||   //  不在当前 laneSegment的长度范围内
        lane_s > iter->end_s + kSegmentationEpsilon) {
      continue;
    }
    if (std::fabs(lane_l) < min_l) {  //提取最小的纵向距离
      has_projection = true;
      lane_s = std::max(iter->start_s, lane_s);  
      lane_s = std::min(iter->end_s, lane_s);   //保证lane_s 至少 等于 start_s   
      min_l = std::fabs(lane_l);   
      sl_point->set_l(lane_l);   // sl_point 的 l 是 横向距离
      sl_point->set_s(lane_s - iter->start_s + accumulated_s);   //******重点****** */
      //lane_s 是车道lane上纵向距离，iter->start_s 当前lanesegment 在lane上对应点
      //accumulated_s 是routeSegment 中的laneSegments 累加值
      waypoint->lane = iter->lane;   // lanesegment上航点
      waypoint->s = lane_s;     // 航点一定是某一个laneSegment上
    }
  }
  return has_projection;
}

bool RouteSegments::GetProjection(const common::math::Vec2d &point,
                                  const double heading,
                                  common::SLPoint *sl_point,
                                  LaneWaypoint *waypoint) const {
  double min_l = std::numeric_limits<double>::infinity();
  double accumulated_s = 0.0;
  bool has_projection = false;
  for (auto iter = begin(); iter != end();
       accumulated_s += (iter->end_s - iter->start_s), ++iter) {
    double lane_s = 0.0;
    double lane_l = 0.0;
    if (!iter->lane->GetProjection(point, heading, &lane_s, &lane_l)) {
      AERROR << "Failed to get projection from point " << point.DebugString()
             << " on lane " << iter->lane->id().id();
      return false;
    }
    if (lane_s < iter->start_s - kSegmentationEpsilon ||
        lane_s > iter->end_s + kSegmentationEpsilon) {
      continue;
    }
    if (std::fabs(lane_l) < min_l) {
      has_projection = true;
      lane_s = std::max(iter->start_s, lane_s);
      lane_s = std::min(iter->end_s, lane_s);
      min_l = std::fabs(lane_l);
      sl_point->set_l(lane_l);
      sl_point->set_s(lane_s - iter->start_s + accumulated_s);
      waypoint->lane = iter->lane;
      waypoint->s = lane_s;
    }
  }
  return has_projection;
}

void RouteSegments::SetPreviousAction(routing::ChangeLaneType action) {
  previous_action_ = action;
}

routing::ChangeLaneType RouteSegments::PreviousAction() const {
  return previous_action_;
}

void RouteSegments::SetNextAction(routing::ChangeLaneType action) {
  next_action_ = action;
}

routing::ChangeLaneType RouteSegments::NextAction() const {
  return next_action_;
}

bool RouteSegments::IsWaypointOnSegment(const LaneWaypoint &waypoint) const {
  for (auto iter = begin(); iter != end(); ++iter) {
    if (WithinLaneSegment(*iter, waypoint)) {
      return true;
    }
  }
  return false;
}

bool RouteSegments::CanDriveFrom(const LaneWaypoint &waypoint) const {
  auto point = waypoint.lane->GetSmoothPoint(waypoint.s);

  // 0 if waypoint is on segment, ok
  if (IsWaypointOnSegment(waypoint)) {
    return true;
  }

  // 1. should have valid projection.
  LaneWaypoint segment_waypoint;
  common::SLPoint route_sl;
  bool has_projection = GetProjection(point, &route_sl, &segment_waypoint);   //将point 投影到 车道上的 点，以及获取对应的laneSegment 航点
  //该操作轮询了 当前 routeSegment 中所有lansegments,进行了投映计算，获取了 横向向距离最小的投影点
  // segment_waypoint 是投影到 laneSegment上的点， 还需要经过getSmoothPoint 转为 LineSegment2d 上的插值点
  if (!has_projection) {
    AERROR << "No projection from waypoint: " << waypoint.DebugString();
    return false;
  }
  static constexpr double kMaxLaneWidth = 10.0;
  if (std::fabs(route_sl.l()) > 2 * kMaxLaneWidth) {   //如果横向距离过大，则失败
    return false;
  }

  // 2. heading should be the same.
  double waypoint_heading = waypoint.lane->Heading(waypoint.s);   //当前车辆所在点
  double segment_heading = segment_waypoint.lane->Heading(segment_waypoint.s);   // 目标passage上点的朝向
  double heading_diff =
      common::math::AngleDiff(waypoint_heading, segment_heading);
  if (std::fabs(heading_diff) > M_PI / 2) {
    ADEBUG << "Angle diff too large:" << heading_diff;   //朝向偏差不能大于180度
    return false;
  }

  // 3. the waypoint and the projected lane should not be separated apart.
  double waypoint_left_width = 0.0;
  double waypoint_right_width = 0.0;
  waypoint.lane->GetWidth(waypoint.s, &waypoint_left_width,
                          &waypoint_right_width);       //获取当前车道点距离左右的边界值
  double segment_left_width = 0.0;
  double segment_right_width = 0.0;
  segment_waypoint.lane->GetWidth(segment_waypoint.s, &segment_left_width,
                                  &segment_right_width);     //目标点的边界值
  auto segment_projected_point =
      segment_waypoint.lane->GetSmoothPoint(segment_waypoint.s);  
      ////详细定义在modules/map/hdmap/hdmap_common.cc   属于LaneInfo::GetSmoothPoint()
      // segment_waypoint 是投影到 laneSegment上的点， 还需要经过getSmoothPoint 转为 LineSegment2d 上的插值点
  double dist = common::util::DistanceXY(point, segment_projected_point);
  const double kLaneSeparationDistance = 0.3;

    //下面是一个横向可达性检测，避免 跨越多个车道进行 变道，
  if (route_sl.l() < 0) {  // waypoint at right side
    if (dist >
        waypoint_left_width + segment_right_width + kLaneSeparationDistance) {
      AERROR << "waypoint is too far to reach: " << dist;
      return false;
    }
  } else {  // waypoint at left side
    if (dist >
        waypoint_right_width + segment_left_width + kLaneSeparationDistance) {
      AERROR << "waypoint is too far to reach: " << dist;
      return false;
    }
  }

  return true;
}

}  // namespace hdmap
}  // namespace apollo
