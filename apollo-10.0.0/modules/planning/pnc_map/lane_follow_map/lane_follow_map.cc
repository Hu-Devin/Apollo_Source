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
 * @file lane_follow_map.cc
 **/

#include "modules/planning/pnc_map/lane_follow_map/lane_follow_map.h"

#include <algorithm>
#include <limits>

#include "absl/strings/str_cat.h"
#include "google/protobuf/text_format.h"

#include "modules/common_msgs/map_msgs/map_id.pb.h"

#include "cyber/common/log.h"
#include "modules/common/util/point_factory.h"
#include "modules/common/util/string_util.h"
#include "modules/common/util/util.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/planning/planning_base/common/util/print_debug_info.h"
#include "modules/planning/planning_base/gflags/planning_gflags.h"

namespace apollo {
namespace planning {

using apollo::common::PointENU;
using apollo::common::VehicleState;
using apollo::common::util::PointFactory;
using apollo::routing::RoutingResponse;

namespace {

// Maximum lateral error used in trajectory approximation.
const double kTrajectoryApproximationMaxError = 2.0;

}  // namespace

LaneFollowMap::LaneFollowMap() : hdmap_(hdmap::HDMapUtil::BaseMapPtr()) {}

bool LaneFollowMap::CanProcess(const planning::PlanningCommand &command) const {
  return command.has_lane_follow_command();
}

hdmap::LaneWaypoint LaneFollowMap::ToLaneWaypoint(
    const routing::LaneWaypoint &waypoint) const {
  auto lane = hdmap_->GetLaneById(hdmap::MakeMapId(waypoint.id()));
  ACHECK(lane) << "Invalid lane id: " << waypoint.id();
  return hdmap::LaneWaypoint(lane, waypoint.s());
}

hdmap::LaneSegment LaneFollowMap::ToLaneSegment(
    const routing::LaneSegment &segment) const {
  auto lane = hdmap_->GetLaneById(hdmap::MakeMapId(segment.id()));
  ACHECK(lane) << "Invalid lane id: " << segment.id();
  return hdmap::LaneSegment(lane, segment.start_s(), segment.end_s());
}

void LaneFollowMap::UpdateNextRoutingWaypointIndex(int cur_index) {
  if (cur_index < 0) {
    next_routing_waypoint_index_ = 0;
    return;
  }
  if (cur_index >= static_cast<int>(route_indices_.size())) {
    next_routing_waypoint_index_ = routing_waypoint_index_.size() - 1;
    return;
  }
  // Search backwards when the car is driven backward on the route.
  // 一个 LaneSegment 中包含多个 航点，所以 先进行 index的检索，然进行 纵向距离 s的检索
  //防止 倒车这类行为导致的 航点与 实际位置相距 过远的问题， 先采取 向后索引，再向前，保证 索引的航点 与 实际位置相比 不至于过远
  while (next_routing_waypoint_index_ != 0 &&
         next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index >   // 当前维护的下一个有效航点 其对应的 LaneSegment Index 大于 当前 laneSegment Index
             cur_index) {
    --next_routing_waypoint_index_;  
  }
  while (next_routing_waypoint_index_ != 0 &&
         next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index ==
             cur_index &&
         adc_waypoint_.s <
             routing_waypoint_index_[next_routing_waypoint_index_].waypoint.s) {
    --next_routing_waypoint_index_;
  }
  // Search forwards
  while (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         routing_waypoint_index_[next_routing_waypoint_index_].index <
             cur_index) {
    ++next_routing_waypoint_index_;
  }
  while (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&
         cur_index ==
             routing_waypoint_index_[next_routing_waypoint_index_].index &&
         adc_waypoint_.s >=
             routing_waypoint_index_[next_routing_waypoint_index_].waypoint.s) {
    ++next_routing_waypoint_index_;
  }
  if (next_routing_waypoint_index_ >= routing_waypoint_index_.size()) {
    next_routing_waypoint_index_ = routing_waypoint_index_.size() - 1;
  }
}

std::vector<routing::LaneWaypoint> LaneFollowMap::FutureRouteWaypoints() const {
  const auto &waypoints =
      last_command_.lane_follow_command().routing_request().waypoint();
  return std::vector<routing::LaneWaypoint>(
      waypoints.begin() + next_routing_waypoint_index_, waypoints.end());
}

void LaneFollowMap::GetEndLaneWayPoint(
    std::shared_ptr<routing::LaneWaypoint> &end_point) const {
  if (!last_command_.has_lane_follow_command() ||
      !last_command_.lane_follow_command().has_routing_request()) {
    end_point = nullptr;
    return;
  }
  const auto &routing_request =
      last_command_.lane_follow_command().routing_request();
  if (routing_request.waypoint().size() < 1) {
    end_point = nullptr;
    return;
  }
  end_point = std::make_shared<routing::LaneWaypoint>();
  end_point->CopyFrom(*(routing_request.waypoint().rbegin()));
}

hdmap::LaneInfoConstPtr LaneFollowMap::GetLaneById(const hdmap::Id &id) const {
  if (nullptr == hdmap_) {
    return nullptr;
  }
  return hdmap_->GetLaneById(id);
}

bool LaneFollowMap::IsValid(const planning::PlanningCommand &command) const {
  if (!CanProcess(command)) {
    return false;
  }
  const auto &routing = command.lane_follow_command();
  const int num_road = routing.road_size();
  if (num_road == 0) {
    return false;
  }
  if (!routing.has_routing_request() ||
      routing.routing_request().waypoint_size() < 2) {
    AERROR << "Routing does not have request.";
    return false;
  }
  for (const auto &waypoint : routing.routing_request().waypoint()) {
    if (!waypoint.has_id() || !waypoint.has_s()) {
      AERROR << "Routing waypoint has no lane_id or s.";
      return false;
    }
  }
  return true;
}

void LaneFollowMap::UpdateRoutingRange(int adc_index) {
  // Track routing range.  该函数的本质目的 ： 为了告诉后续模块，在接下来的 几十米/几百米 内，仅仅需要关注 这些车道
  range_lane_ids_.clear();
  range_start_ = std::max(0, adc_index - 1);   // 计算laneSegment 的起点，以当前laneSegment 的index 作为起点
  range_end_ = range_start_;   // 同时作为终点
  while (range_end_ < static_cast<int>(route_indices_.size())) {    // 向前检索 laneSegment
    const auto &lane_id = route_indices_[range_end_].segment.lane->id().id();
    if (range_lane_ids_.count(lane_id) != 0) {    // 出现重复的lane id， 则退出
      break;
    }
    range_lane_ids_.insert(lane_id);   //将后续lane ID 保存到 range_lane_ids
    ++range_end_;
  }
}

bool LaneFollowMap::UpdateVehicleState(const VehicleState &vehicle_state) {
  if (!IsValid(last_command_)) {
    AERROR << "The routing is invalid when updating vehicle state.";
    route_segments_lane_ids_.clear();
    return false;
  }
  if (!adc_state_.has_x() ||
      (common::util::DistanceXY(adc_state_, vehicle_state) >
       FLAGS_replan_lateral_distance_threshold +
           FLAGS_replan_longitudinal_distance_threshold)) {
    // Position is reset, but not replan.
    next_routing_waypoint_index_ = 0;
    adc_route_index_ = -1;
    stop_for_destination_ = false;
  }

  adc_state_ = vehicle_state;
  if (!GetNearestPointFromRouting(vehicle_state, &adc_waypoint_)) {      // 根据车辆位置，遍历所有有效的车道，找到横向距离最小的投影点
                                                                              // 获取 车道lane上 最近的点，保存
    AERROR << "Failed to get waypoint from routing with point: " << "("
           << vehicle_state.x() << ", " << vehicle_state.y() << ", "
           << vehicle_state.z() << ").";
    route_segments_lane_ids_.clear();
    return false;
  }

  
  int route_index = GetWaypointIndex(adc_waypoint_);  // 根据车辆当前位置，遍历 route_indices_ 中的所有元素，返回对应的Lansgement 的 index
  if (route_index < 0 ||
      route_index >= static_cast<int>(route_indices_.size())) {
    AERROR << "Cannot find waypoint: " << adc_waypoint_.DebugString();
    return false;
  }
  ADEBUG << "adc_waypoint_" << adc_waypoint_.DebugString() << "route_index"
         << route_index;
  // Track how many routing request waypoints the adc have passed.
  UpdateNextRoutingWaypointIndex(route_index);   //更新下一个有效航点 next_routing_waypoint_index 
  //所有的航点信息保存在 routing_waypoint_index_    变量中，一个laneSegment 可能有多个航点 ， 这个变量 包含航点信息 以及对应的 laneSegment的索引
  adc_route_index_ = route_index;   // routing 中的 laneSegment 的 index 号
  UpdateRoutingRange(adc_route_index_); // 建立一个动态的，基于车道拓扑的局部路由范围，以优化后续规划 和 决策
  // 更新 容器 range_lane_ids_ ， 这个容器动态保存 接下来 需要 关注 的 lane Ids

  if (routing_waypoint_index_.empty()) {
    AERROR << "No routing waypoint index.";
    return false;
  }

  if (next_routing_waypoint_index_ == routing_waypoint_index_.size() - 1) {
    stop_for_destination_ = true;
  }
  return true;
}

bool LaneFollowMap::UpdatePlanningCommand(
    const planning::PlanningCommand &command) {
  if (!CanProcess(command)) {
    AERROR << "Command cannot be processed by LaneFollowMap!";
    return false;
  }
  if (!PncMapBase::UpdatePlanningCommand(command)) {
    return false;
  }
  const auto &routing = command.lane_follow_command();
  range_lane_ids_.clear();
  route_indices_.clear();
  all_lane_ids_.clear();
  for (int road_index = 0; road_index < routing.road_size(); ++road_index) {
    const auto &road_segment = routing.road(road_index);
    for (int passage_index = 0; passage_index < road_segment.passage_size();
         ++passage_index) {
      const auto &passage = road_segment.passage(passage_index);
      for (int lane_index = 0; lane_index < passage.segment_size();
           ++lane_index) {
        all_lane_ids_.insert(passage.segment(lane_index).id());
        route_indices_.emplace_back();
        route_indices_.back().segment =
            ToLaneSegment(passage.segment(lane_index));
        if (route_indices_.back().segment.lane == nullptr) {
          AERROR << "Failed to get lane segment from passage.";
          return false;
        }
        route_indices_.back().index = {road_index, passage_index, lane_index};
      }
    }
  }

  range_start_ = 0;
  range_end_ = 0;
  adc_route_index_ = -1;
  next_routing_waypoint_index_ = 0;
  UpdateRoutingRange(adc_route_index_);

  routing_waypoint_index_.clear();
  const auto &request_waypoints = routing.routing_request().waypoint();
  if (request_waypoints.empty()) {
    AERROR << "Invalid routing: no request waypoints.";
    return false;
  }
  int i = 0;
  for (size_t j = 0; j < route_indices_.size(); ++j) {
    while (i < request_waypoints.size() &&
           hdmap::RouteSegments::WithinLaneSegment(route_indices_[j].segment,
                                                   request_waypoints.Get(i))) {
      routing_waypoint_index_.emplace_back(
          hdmap::LaneWaypoint(route_indices_[j].segment.lane,
                              request_waypoints.Get(i).s()),
          j);
      ++i;
    }
  }
  adc_waypoint_ = hdmap::LaneWaypoint();
  stop_for_destination_ = false;
  return true;
}

int LaneFollowMap::SearchForwardWaypointIndex(
    int start, const hdmap::LaneWaypoint &waypoint) const {
  int i = std::max(start, 0);   //从上一个laneSegment 在 route_indices_ 中的索引位置开始，
  while (i < static_cast<int>(route_indices_.size()) &&
         !hdmap::RouteSegments::WithinLaneSegment(route_indices_[i].segment,
                                                  waypoint)) {
    ++i;
  }    // 如果 在 lanesegment 中检索到 waypoint, 则退出，否则 i 为  route_indices_ 的size
  return i;
}

int LaneFollowMap::SearchBackwardWaypointIndex(
    int start, const hdmap::LaneWaypoint &waypoint) const {
  int i = std::min(static_cast<int>(route_indices_.size() - 1), start);
  while (i >= 0 && !hdmap::RouteSegments::WithinLaneSegment(
                       route_indices_[i].segment, waypoint)) {
    --i;
  }
  return i;
}

int LaneFollowMap::NextWaypointIndex(int index) const {
  if (index >= static_cast<int>(route_indices_.size() - 1)) {
    return static_cast<int>(route_indices_.size()) - 1;
  } else if (index < 0) {
    return 0;
  } else {
    return index + 1;
  }
}

int LaneFollowMap::GetWaypointIndex(const hdmap::LaneWaypoint &waypoint) const {
  int forward_index = SearchForwardWaypointIndex(adc_route_index_, waypoint);   //从上一个laneSegment 在 route_indices_ 中的索引位置开始，
  if (forward_index >= static_cast<int>(route_indices_.size())) {   // 表示没有检索到
    return SearchBackwardWaypointIndex(adc_route_index_, waypoint);   // 则向后检索
  }
  if (forward_index == adc_route_index_ ||
      forward_index == adc_route_index_ + 1) {   //如果索引为当前的 laneSegment index 或 下一个 则返回 新的index
    return forward_index;       
  }                          // 如果 forward_index == adc_route_index_ + 2... ???? 那后向索引的意义??
  auto backward_index = SearchBackwardWaypointIndex(adc_route_index_, waypoint);  //
  if (backward_index < 0) {
    return forward_index;
  }

  return (backward_index + 1 == adc_route_index_) ? backward_index
                                                  : forward_index;
}

bool LaneFollowMap::PassageToSegments(routing::Passage passage,
                                      hdmap::RouteSegments *segments) const {
  CHECK_NOTNULL(segments);
  segments->clear();
  for (const auto &lane : passage.segment()) {   //轮询 LaneSegment 对象，这里是routing::LaneSegment对象
    auto lane_ptr = hdmap_->GetLaneById(hdmap::MakeMapId(lane.id()));   //根据id 返回 hdmap::Lane 对象的指针
    if (!lane_ptr) {  
      AERROR << "Failed to find lane: " << lane.id();
      return false;
    }
    segments->emplace_back(lane_ptr, std::max(0.0, lane.start_s()),
                           std::min(lane_ptr->total_length(), lane.end_s()));    // hdmap::RouteSegments 对象直接继承自Vector 容器类型
                           //emplace_back（）是在容器尾部添加 元素的方法
  }
  return !segments->empty();
}

std::vector<int> LaneFollowMap::GetNeighborPassages(
    const routing::RoadSegment &road, int start_passage) const {
  CHECK_GE(start_passage, 0);        // start_passage 是当前车辆位置所在 RoadSegment 中对应Passage的索引
  CHECK_LE(start_passage, road.passage_size());  //确保当前的 passage index 没有超出 RoadSegment中 所有Passage的大小
  std::vector<int> result;
  const auto &source_passage = road.passage(start_passage);   //提取当前Passage 对象 ，此时的变量类型是 routing::Passage 
  // 是基于Protobuf生成的对象

  result.emplace_back(start_passage);   //emplace_back 在vector尾部直接构造元素，将当前passage 索引号保存
  if (source_passage.change_lane_type() == routing::FORWARD) {    //如果 “车道是保持直行”，则退出
    return result;
  }
  if (source_passage.can_exit()) {  // No need to change lane    如果“passage可以通向下一个road”，则退出
    return result;
  }

  //如果当前passage 无法保持直行，也无法通向下一个 road，则需要准备变道
  hdmap::RouteSegments source_segments;    //创建RoutineSegment对象，继承自 vector<LaneSegment> 类型 ，有容器的特性外，还有额外的接口函数
  if (!PassageToSegments(source_passage, &source_segments)) {    //将routing 传递过来的LaneSegment 信息存放到RouteSegments 容器的末端
    AERROR << "Failed to convert passage to segments";
    return result;
  }
  if (next_routing_waypoint_index_ < routing_waypoint_index_.size() &&   //routing_waypoint_index_ 是航点信息的集合
      source_segments.IsWaypointOnSegment(
          routing_waypoint_index_[next_routing_waypoint_index_].waypoint)) {    //检查有效航点是否在当前的一系列LaneSegment上
    ADEBUG << "Need to pass next waypoint[" << next_routing_waypoint_index_      //如果下一个有效航点在当前的LaneSegment 上，则禁止变道
           << "] before change lane";
    return result;
  }
  // 这么做的意义： 如果当前在 最右侧车道，同时前方50米 有 一个乘客上车点，这个点在最右侧车道上，诱惑：左侧车道很快，规划算法觉得变道去左侧更便利
  // 则此处的算法就可以有效规避这个行为



  std::unordered_set<std::string> neighbor_lanes;
  //此处轮询了 当前 passage中所有 LaneSegment ，并保存了每一个 laneSegment 的 相邻 车道 id
  if (source_passage.change_lane_type() == routing::LEFT) {    //查看routing::Passage 变量，当前车道是否需要 向左
    for (const auto &segment : source_segments) {    //轮询 Lansegment 数据
      for (const auto &left_id :
           segment.lane->lane().left_neighbor_forward_lane_id()) {      //返回的是列表型数据，为什么需要列表，考虑到可能存在部分复杂路口
           //lane()方法返回是 Protobuf 数据 apollo :: hdmap :: Lane
           //left_xxxxx 是repeated数据类型，返回的是Lane中 message中的  左侧相邻 同向行驶车道 ID 列表
        neighbor_lanes.insert(left_id.id());   // 在neighbor_lanes 容器中插入 对应的 LaneSegmentID
      }
    }
  } else if (source_passage.change_lane_type() == routing::RIGHT) {  //如果车辆需要 向右，则检索对应的右侧车道
    for (const auto &segment : source_segments) {
      for (const auto &right_id :
           segment.lane->lane().right_neighbor_forward_lane_id()) {
        neighbor_lanes.insert(right_id.id());       
      }
    }
  }

  for (int i = 0; i < road.passage_size(); ++i) {   //轮询当前roadsegment 中的所有 passage，如有包含上文 计算的 向量车道，则 保存该passageID
    if (i == start_passage) {       // 如果当前车道 需要 向左 或向右，则跳过操作，针对下一车道进行运算
      continue;
    }
    const auto &target_passage = road.passage(i);    // 第i 个车道
    for (const auto &segment : target_passage.segment()) {  //轮询当前车道的全部 LaneSegment
      if (neighbor_lanes.count(segment.id())) {      //相邻车道的结果中，含有该车道
       // routing中的lanesegment定义 中的 id,表示 车道的唯一 ID
        result.emplace_back(i);     //将当前RoadSegment 中的 不同 Passage 索引号 存入 result
        break;
      }
    }
  }
  return result;       //
}
bool LaneFollowMap::GetRouteSegments(
    const VehicleState &vehicle_state,
    std::list<hdmap::RouteSegments> *const route_segments) {
  double look_forward_distance =
      LookForwardDistance(vehicle_state.linear_velocity());
  double look_backward_distance = FLAGS_look_backward_distance;
  return GetRouteSegments(vehicle_state, look_backward_distance,
                          look_forward_distance, route_segments);
}

//该函数本质，根据车辆位置，获取 未来一段可行驶的 laneSegment区域，如果需要变道，则会有多段并行的 大小一致的 laneSegment，方便变道
bool LaneFollowMap::GetRouteSegments(
    const VehicleState &vehicle_state, const double backward_length,
    const double forward_length,
    std::list<hdmap::RouteSegments> *const route_segments) {
  // 该函数 根据 车辆状态，计算 adc_waypoint_ 最小横向距离车道投影点; adc_routine_index_ 投影点所在lanesgement的index; next_routing_waypoint_index_ 
  // 以及 range_lane_ids 接下来需要关注的车道信息
  if (!UpdateVehicleState(vehicle_state)) {     
    AERROR << "Failed to update vehicle state in pnc_map.";
    return false;
  }
  // Vehicle has to be this close to lane center before considering change
  // lane
  //检查是否查找到了 合适的 LanSemgment 以及对应的 LaneSegment 索引
  if (!adc_waypoint_.lane || adc_route_index_ < 0 ||
      adc_route_index_ >= static_cast<int>(route_indices_.size())) {
    AERROR << "Invalid vehicle state in pnc_map, update vehicle state first.";
    return false;
  }


  const auto &route_index = route_indices_[adc_route_index_].index;   //指向 LaneSegment的索引，是一个大小为 3 的组数
  // 3个整数中的 index 分别代表 {Road Index, Passage Index, Lane Index}
  const int road_index = route_index[0];   // Road index
  // 代表该片段属于 Routing 结果中的第几段 RoadSegment ;  Routing 结果是由一系列 Road 连接而成的（例如：Road A -> Road B -> Road C）
  const int passage_index = route_index[1];  // 代表该片段属于当前 Road 中的第几个 Passage。
  // 在一个 Road 中，可能有多组可通行的 Passage（例如换道时，目标车道和当前车道可能属于不同的 Passage，或者在路口有直行和左转不同的 Passage）
  //index[2] 代表 该片段属于 Passage 中的 第几条 Lane, 一个 Passage 可能由多段 Lane 前后拼接而成（例如：Lane 1 -> Lane 2）
  const auto &road = last_command_.lane_follow_command().road(road_index); 
  // 从上一次的路由指令（`last_command_`）中获取当前 `road_index` 对应的 `Road` 对象。`Road` 对象包含了多个 `Passage`（通道）信息。


  // Raw filter to find all neighboring passages   
  //提取 当前的 passage 索引号，以及如果需要变道，则同时提取对应的变道 passage 索引号
  //这里的索引代表着 RoadSegment 中 passage 容器的索引号
  //Step1 检索过程，先根据当前passage中laneSegment 对应得lane 信息，查看他们左侧或右侧lane id， 
  //Step2 然后再检索 road中的其他passage， 如果passage的任意一个lanesegment变量中的 id 信息 与 上面检索的lane id 一致，则保存该passage
  //Step3 这些passage id 均为相邻的可行驶passage
  auto drive_passages = GetNeighborPassages(road, passage_index);

  for (const int index : drive_passages) {   //轮询可行驶的passage 索引
    const auto &passage = road.passage(index);   // 返回passage 类型对象
    hdmap::RouteSegments segments;
    if (!PassageToSegments(passage, &segments)) {     //将passage中的laneSegment 提取存放到 Segments 容器中
      ADEBUG << "Failed to convert passage to lane segments.";
      continue;
    }
    const PointENU nearest_point =  //返回的是全局坐标系的点
        index == passage_index    //   当前passage是否就是 车辆所在 passage
            ? adc_waypoint_.lane->GetSmoothPoint(adc_waypoint_.s)    //当前passage 就是车辆所在 passage， 则 通过平滑处理，计算车道线上的对应点
            : PointFactory::ToPointENU(adc_state_);   // 车辆实际位置
            //此处计算的原则，是基于某一个lane 线，s是基于该条车道起点 的偏移量
    common::SLPoint sl;
    hdmap::LaneWaypoint segment_waypoint;
    if (!segments.GetProjection(nearest_point, &sl, &segment_waypoint)) {   //将nearest_point 投影到 laneSegment 上，返回 sl 坐标 以及 航点
       //详细定义在modules/map/pnc_map/route_segments.cc
       //这里RouteSegments 对象调用的，将全局坐标 转换为 相对于 整条导航路径 起点的 累加 纵向距离
      ADEBUG << "Failed to get projection from point: "
             << nearest_point.ShortDebugString();
      continue;
    }
    if (index != passage_index) {      // 当前passage 不是车辆所在的 passage
      if (!segments.CanDriveFrom(adc_waypoint_)) {         // 检查 adc_waypoint_ 是否已经直接落在 ‘Segments’所包含的任何一条车道， 如果不是，它会进一步
        //进一步判断 ‘adc_waypoint_’是否可以合法且合理地连接到‘Segments’的入口点。
        //详细定义在modules/map/pnc_map/route_segments.cc
        //计算逻辑，先查当前点 到 潜在车道中心线的横向距离不能过大； 对应投影点的 heading 与车辆heading 不易过大； 不能跨越多个车道 进行 变道
        //如果找到这样的 RoutingSegment，则通过
        ADEBUG << "You cannot drive from current waypoint to passage: "
               << index;
        continue;
      }
    }


    //输出列表 rout_segments
    route_segments->emplace_back();    // route_segments 末尾新增一个变量
    const auto last_waypoint = segments.LastWaypoint();  //获取当前route_segment 最后一个航点
    //ExtendSegments 根据车辆在各条passage上的投影点，向前/向后延申，得到并行 且等长的多个 ROuteSegments,方便后的变道 和 多路径决策
    if (!ExtendSegments(segments, sl.s() - backward_length,
                        sl.s() + forward_length, &route_segments->back())) {  //从segment 中截取有效长度的指定路段，保存
      AERROR << "Failed to extend segments with s=" << sl.s()
             << ", backward: " << backward_length
             << ", forward: " << forward_length;
      return false;
    }
    if (route_segments->back().IsWaypointOnSegment(last_waypoint)) {  //如果原始通道的最后一个航点仍在扩展后的路段内，则将其设置为路段的导航终点
      route_segments->back().SetRouteEndWaypoint(last_waypoint);
    }
    route_segments->back().SetCanExit(passage.can_exit()); 
    route_segments->back().SetNextAction(passage.change_lane_type());
    const std::string route_segment_id = absl::StrCat(road_index, "_", index);
    route_segments->back().SetId(route_segment_id);
    route_segments->back().SetStopForDestination(stop_for_destination_);
    if (index == passage_index) {
      route_segments->back().SetIsOnSegment(true);
      route_segments->back().SetPreviousAction(routing::FORWARD);
    } else if (sl.l() > 0) {
      route_segments->back().SetPreviousAction(routing::RIGHT);
    } else {
      route_segments->back().SetPreviousAction(routing::LEFT);
    }
  }
  UpdateRouteSegmentsLaneIds(route_segments);
  return !route_segments->empty();
}

bool LaneFollowMap::GetNearestPointFromRouting(
    const common::VehicleState &state, hdmap::LaneWaypoint *waypoint) const {
  waypoint->lane = nullptr;
  std::vector<hdmap::LaneInfoConstPtr> lanes;
  const auto point = PointFactory::ToPointENU(state);  //创建地球坐标写法
  std::vector<hdmap::LaneInfoConstPtr> valid_lanes;
  for (auto lane_id : all_lane_ids_) {    //all_lane_ids 指当前导航规划路径上 所有的车道
    hdmap::Id id = hdmap::MakeMapId(lane_id);
    auto lane = hdmap_->GetLaneById(id);
    if (nullptr != lane) {
      valid_lanes.emplace_back(lane);    //将查找到的标准LaneInfo对象添加到valid_lanes 容器中
    }
  }

  // Get nearest_waypoints for current position
  std::vector<hdmap::LaneWaypoint> valid_way_points;
  for (const auto &lane : valid_lanes) {                  //如果当前车道id不在 有效的 车道ID集合内，则忽略
    if (range_lane_ids_.count(lane->id().id()) == 0) {   //range_lane_ids_  存储车道ID的集合，包含当前车辆感知范围内的车道
      ADEBUG << "not in range" << lane->id().id();   //hdmap::LaneInfo：：id() 返回的是 apollo::common::PointID 对象
      continue;
    }
    if (route_segments_lane_ids_.size() > 0 &&
        route_segments_lane_ids_.count(lane->id().id()) == 0) { // route_segments_lane_ids_  也是存储车道ID的集合，可能包含了规划路径中的所有车道ID
      ADEBUG << "not in last frame route_segments: " << lane->id().id();
      continue;
    }
    double s = 0.0;
    double l = 0.0;
    {
      if (!lane->GetProjection({point.x(), point.y()}, &s, &l)) {   //将 x/y 的点投影到 s/l 上
        continue;                                    // 此处由于lane 包含了导航路径上所有lane，所以此时做投影运算时，如果多车道线路，会存在多个有效点
      }
      ADEBUG << lane->id().id() << "," << s << "," << l;
      // Use large epsilon to allow projection diff
      static constexpr double kEpsilon = 0.5;
      if (s > (lane->total_length() + kEpsilon) || (s + kEpsilon) < 0.0) {    //如果投影点的s 大于车道的总长，或小于0，则跳过该车道
        continue;
      }
      double lane_heading = lane->Heading(s);
      if (std::fabs(common::math::AngleDiff(lane_heading, state.heading())) >   //忽略车道方向与 车辆方向大于135°的车道，主要为对向车道
          M_PI_2 * 1.5) {
        continue;
      }
    }

    valid_way_points.emplace_back();           
    auto &last = valid_way_points.back();   //在容器末尾立刻创建新的元素，并立即获取对该元素的引用
    last.lane = lane;                       //遍历相关 车道 lane，并找到每一个lane 对应的投影点，存储在 valid_way_points中
    last.s = s;
    last.l = l;
    ADEBUG << "distance:" << std::fabs(l);
  }
  if (valid_way_points.empty()) {
    AERROR << "Failed to find nearest point: " << point.ShortDebugString();
    return false;
  }

  // find closest lane that satisfy vehicle heading
  int closest_index = -1;
  double distance = std::numeric_limits<double>::max();   // 给distance 变量赋值一个 最大的初始化值
  double lane_heading = 0.0;
  double vehicle_heading = state.heading();
  for (size_t i = 0; i < valid_way_points.size(); i++) {
    lane_heading = valid_way_points[i].lane->Heading(valid_way_points[i].s);   //获取当前lane上的这一点的朝向
    if (std::abs(common::math::AngleDiff(lane_heading, vehicle_heading)) >  // 如果线路投影点的朝向，与车辆朝向 偏差大，则跳过该点
        M_PI_2 * 1.5) {
      continue;
    }
    if (std::fabs(valid_way_points[i].l) < distance) {
      distance = std::fabs(valid_way_points[i].l);
      closest_index = i;         //存储目前最小的横向距离 
    }
  }
  if (closest_index == -1) {
    AERROR << "Can not find nearest waypoint. vehicle heading:"
           << vehicle_heading << "lane heading:" << lane_heading;
    return false;
  }
  waypoint->lane = valid_way_points[closest_index].lane;     //保存横向距离最小的点，以及对应的lane 到 waypoint 中
  waypoint->s = valid_way_points[closest_index].s;
  waypoint->l = valid_way_points[closest_index].l;
  return true;
}

hdmap::LaneInfoConstPtr LaneFollowMap::GetRouteSuccessor(
    hdmap::LaneInfoConstPtr lane) const {
  if (lane->lane().successor_id().empty()) {
    return nullptr;
  }
  hdmap::Id preferred_id = lane->lane().successor_id(0);
  for (const auto &lane_id : lane->lane().successor_id()) {
    if (range_lane_ids_.count(lane_id.id()) != 0) {
      preferred_id = lane_id;
      break;
    }
  }
  return hdmap_->GetLaneById(preferred_id);
}

hdmap::LaneInfoConstPtr LaneFollowMap::GetRoutePredecessor(
    hdmap::LaneInfoConstPtr lane) const {
  if (lane->lane().predecessor_id().empty()) {
    return nullptr;
  }

  std::unordered_set<std::string> predecessor_ids;
  for (const auto &lane_id : lane->lane().predecessor_id()) {
    predecessor_ids.insert(lane_id.id());
  }

  hdmap::Id preferred_id = lane->lane().predecessor_id(0);
  for (const auto &route_index : route_indices_) {
    auto &lane = route_index.segment.lane->id();
    if (predecessor_ids.count(lane.id()) != 0) {
      preferred_id = lane;
      break;
    }
  }
  return hdmap_->GetLaneById(preferred_id);
}

bool LaneFollowMap::ExtendSegments(const hdmap::RouteSegments &segments,
                                   const common::PointENU &point,
                                   double look_backward, double look_forward,
                                   hdmap::RouteSegments *extended_segments) {
  common::SLPoint sl;
  hdmap::LaneWaypoint waypoint;
  if (!segments.GetProjection(point, &sl, &waypoint)) {
    AERROR << "point: " << point.ShortDebugString() << " is not on segment";
    return false;
  }
  return ExtendSegments(segments, sl.s() - look_backward, sl.s() + look_forward,
                        extended_segments);
}

bool LaneFollowMap::ExtendSegments(
    const hdmap::RouteSegments &segments, double start_s, double end_s,
    hdmap::RouteSegments *const truncated_segments) const {
  if (segments.empty()) {
    AERROR << "The input segments is empty";
    return false;
  }
  CHECK_NOTNULL(truncated_segments);
  truncated_segments->SetProperties(segments);

  if (start_s >= end_s) {
    AERROR << "start_s(" << start_s << " >= end_s(" << end_s << ")";
    return false;
  }
  std::unordered_set<std::string> unique_lanes;
  static constexpr double kRouteEpsilon = 1e-3;
  // Extend the trajectory towards the start of the trajectory.
  if (start_s < 0) {
    const auto &first_segment = *segments.begin();
    auto lane = first_segment.lane;
    double s = first_segment.start_s;
    double extend_s = -start_s;
    std::vector<hdmap::LaneSegment> extended_lane_segments;
    while (extend_s > kRouteEpsilon) {
      if (s <= kRouteEpsilon) {
        lane = GetRoutePredecessor(lane);
        if (lane == nullptr ||
            unique_lanes.find(lane->id().id()) != unique_lanes.end()) {
          break;
        }
        s = lane->total_length();
      } else {
        const double length = std::min(s, extend_s);
        extended_lane_segments.emplace_back(lane, s - length, s);
        extend_s -= length;
        s -= length;
        unique_lanes.insert(lane->id().id());
      }
    }
    truncated_segments->insert(truncated_segments->begin(),
                               extended_lane_segments.rbegin(),
                               extended_lane_segments.rend());
  }
  bool found_loop = false;
  double router_s = 0;
  for (const auto &lane_segment : segments) {
    const double adjusted_start_s = std::max(
        start_s - router_s + lane_segment.start_s, lane_segment.start_s);
    const double adjusted_end_s =
        std::min(end_s - router_s + lane_segment.start_s, lane_segment.end_s);
    if (adjusted_start_s < adjusted_end_s) {
      if (!truncated_segments->empty() &&
          truncated_segments->back().lane->id().id() ==
              lane_segment.lane->id().id()) {
        truncated_segments->back().end_s = adjusted_end_s;
      } else if (unique_lanes.find(lane_segment.lane->id().id()) ==
                 unique_lanes.end()) {
        truncated_segments->emplace_back(lane_segment.lane, adjusted_start_s,
                                         adjusted_end_s);
        unique_lanes.insert(lane_segment.lane->id().id());
      } else {
        found_loop = true;
        break;
      }
    }
    router_s += (lane_segment.end_s - lane_segment.start_s);
    if (router_s > end_s) {
      break;
    }
  }
  if (found_loop) {
    return true;
  }
  // Extend the trajectory towards the end of the trajectory.
  if (router_s < end_s && !truncated_segments->empty()) {
    auto &back = truncated_segments->back();
    if (back.lane->total_length() > back.end_s) {
      double origin_end_s = back.end_s;
      back.end_s =
          std::min(back.end_s + end_s - router_s, back.lane->total_length());
      router_s += back.end_s - origin_end_s;
    }
  }
  auto last_lane = segments.back().lane;
  while (router_s < end_s - kRouteEpsilon) {
    last_lane = GetRouteSuccessor(last_lane);
    if (last_lane == nullptr ||
        unique_lanes.find(last_lane->id().id()) != unique_lanes.end()) {
      break;
    }
    const double length = std::min(end_s - router_s, last_lane->total_length());
    truncated_segments->emplace_back(last_lane, 0, length);
    unique_lanes.insert(last_lane->id().id());
    router_s += length;
  }
  return true;
}

void LaneFollowMap::AppendLaneToPoints(
    hdmap::LaneInfoConstPtr lane, const double start_s, const double end_s,
    std::vector<hdmap::MapPathPoint> *const points) {
  if (points == nullptr || start_s >= end_s) {
    return;
  }
  double accumulate_s = 0.0;
  for (size_t i = 0; i < lane->points().size(); ++i) {
    if (accumulate_s >= start_s && accumulate_s <= end_s) {
      points->emplace_back(lane->points()[i], lane->headings()[i],
                           hdmap::LaneWaypoint(lane, accumulate_s));
    }
    if (i < lane->segments().size()) {
      const auto &segment = lane->segments()[i];
      const double next_accumulate_s = accumulate_s + segment.length();
      if (start_s > accumulate_s && start_s < next_accumulate_s) {
        points->emplace_back(segment.start() + segment.unit_direction() *
                                                   (start_s - accumulate_s),
                             lane->headings()[i],
                             hdmap::LaneWaypoint(lane, start_s));
      }
      if (end_s > accumulate_s && end_s < next_accumulate_s) {
        points->emplace_back(
            segment.start() + segment.unit_direction() * (end_s - accumulate_s),
            lane->headings()[i], hdmap::LaneWaypoint(lane, end_s));
      }
      accumulate_s = next_accumulate_s;
    }
    if (accumulate_s > end_s) {
      break;
    }
  }
}

void LaneFollowMap::UpdateRouteSegmentsLaneIds(
    const std::list<hdmap::RouteSegments> *route_segments) {
  route_segments_lane_ids_.clear();
  for (auto &route_seg : *route_segments) {
    for (auto &lane_seg : route_seg) {
      if (nullptr == lane_seg.lane) {
        continue;
      }
      route_segments_lane_ids_.insert(lane_seg.lane->id().id());
    }
  }
}

apollo::hdmap::LaneWaypoint LaneFollowMap::GetAdcWaypoint() const {
  return adc_waypoint_;
}

double LaneFollowMap::GetDistanceToDestination() const {
  if (adc_route_index_ < 0 || adc_route_index_ >= route_indices_.size()) {
    AERROR << "adc_route_index error, can not get distance to destination, "
              "return 0.";
    return 0.0;
  }
  const auto &routing = last_command_.lane_follow_command();
  int adc_road_index = route_indices_[adc_route_index_].index[0];
  int adc_passage_index = route_indices_[adc_route_index_].index[1];
  int adc_lane_index = route_indices_[adc_route_index_].index[2];

  bool get_adc_exit_waypoint =
      routing.road(adc_road_index).passage(adc_passage_index).can_exit();
  int start_passage_index = adc_passage_index;
  int start_lane_index = adc_lane_index;
  double start_lane_s = adc_waypoint_.s;

  double dis_to_destination = 0.0;

  for (int road_index = adc_road_index; road_index < routing.road_size();
       ++road_index) {
    const auto &road_segment = routing.road(road_index);
    for (int passage_index = 0; passage_index < road_segment.passage_size();
         ++passage_index) {
      const auto &passage = road_segment.passage(passage_index);
      if (!passage.can_exit()) {
        continue;
      }
      // check this passsage is can_exit
      if (!get_adc_exit_waypoint) {
        get_adc_exit_waypoint = true;
        // find adc waypoint in passage which can exit
        for (int index = 0; index < passage.segment_size(); ++index) {
          auto lane = hdmap_->GetLaneById(
              hdmap::MakeMapId(passage.segment(index).id()));
          double s = 0.0;
          double l = 0.0;
          if (!lane->GetProjection({adc_state_.x(), adc_state_.y()}, &s, &l)) {
            continue;
          }
          static constexpr double kEpsilon = 0.5;
          if (s > (lane->total_length() + kEpsilon) || (s + kEpsilon) < 0.0) {
            continue;
          }
          start_passage_index = passage_index;
          start_lane_index = index;
          start_lane_s = s;
        }
      }

      // add distance by lane in can_exit passage
      if (get_adc_exit_waypoint) {
        if (road_index == adc_road_index &&
            passage_index == start_passage_index) {
          for (int lane_index = start_lane_index;
               lane_index < passage.segment_size(); ++lane_index) {
            if (lane_index == start_lane_index) {
              dis_to_destination +=
                  passage.segment(lane_index).end_s() - start_lane_s;
            } else {
              dis_to_destination += passage.segment(lane_index).end_s() -
                                    passage.segment(lane_index).start_s();
            }
          }
        } else {
          for (int lane_index = 0; lane_index < passage.segment_size();
               ++lane_index) {
            dis_to_destination += passage.segment(lane_index).end_s() -
                                  passage.segment(lane_index).start_s();
          }
        }
        break;
      }
    }
  }
  return dis_to_destination;
}

}  // namespace planning
}  // namespace apollo
