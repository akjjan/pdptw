#pragma once

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

struct Task {
  int x = 0;
  int y = 0;
  int demand = 0;
  int ready_time = 0;
  int due_time = 0;
  int service_time = 0;
  int pickup = 0;
  int delivery = 0;
};

struct ProblemInstance {
  std::unordered_map<int, std::pair<int, int>> requests;
  std::unordered_map<int, int> delivery_to_pickup;
  std::unordered_map<int, int> pickup_to_request;
  std::unordered_map<int, int> delivery_to_request;

  std::map<int, Task> tasks;
  std::vector<std::vector<double>> distance_mat;

  int number_of_vehicles = 0;
  int vehicle_capacity = 0;
  int depot_x = 0;
  int depot_y = 0;

  double max_distance = 0.0;
  double average_time_window_width = 0.0;
  double half_capacity = 0.0;
};

class LiLimParser {
public:
  static double calculate_distance(const Task &a, const Task &b) {
    const double dx = static_cast<double>(a.x - b.x);
    const double dy = static_cast<double>(a.y - b.y);
    return std::sqrt(dx * dx + dy * dy);
  }

  static ProblemInstance parse(const std::string &filepath) {
    std::ifstream fin(filepath);
    if (!fin.is_open()) {
      throw std::runtime_error("打开文件失败: " + filepath);
    }

    ProblemInstance instance;

    std::string line;
    if (!std::getline(fin, line)) {
      throw std::runtime_error("文件为空: " + filepath);
    }

    {
      std::istringstream iss(line);
      int k = 0;
      int q = 0;
      int s = 0;
      if (!(iss >> k >> q >> s)) {
        throw std::runtime_error("无效的第一行 " + filepath);
      }
      (void)s;
      instance.number_of_vehicles = k;
      instance.vehicle_capacity = q;
      instance.half_capacity = static_cast<double>(q) / 2.0;
    }

    double tw_sum = 0.0;
    int line_cnt = 0;

    while (std::getline(fin, line)) {
      if (line.empty()) {
        continue;
      }
      std::istringstream iss(line);
      int task_id = 0;
      Task t;
      if (!(iss >> task_id >> t.x >> t.y >> t.demand >> t.ready_time >>
            t.due_time >> t.service_time >> t.pickup >> t.delivery)) {
        throw std::runtime_error("无效的任务行 " + filepath);
      }
      if (line_cnt > 0) {
        tw_sum += static_cast<double>(t.due_time - t.ready_time);
      }
      instance.tasks[task_id] = t;
      ++line_cnt;
    }

    if (instance.tasks.empty()) {
      throw std::runtime_error("文件中没有解析到任务: " + filepath);
    }

    if (!instance.tasks.count(0)) {
      throw std::runtime_error("没有找到仓库任务：" + filepath);
    }

    instance.depot_x = instance.tasks[0].x;
    instance.depot_y = instance.tasks[0].y;

    instance.average_time_window_width =
        tw_sum / static_cast<double>(instance.tasks.size() - 1);

    int request_id = 1;
    for (const auto &[id, task] : instance.tasks) {
      if (task.delivery > 0) {
        instance.requests[request_id] = {id, task.delivery};
        instance.pickup_to_request[id] = request_id;
        instance.delivery_to_request[task.delivery] = request_id;
        ++request_id;
      }
    }

    for (const auto &[rid, pair] : instance.requests) {
      instance.delivery_to_pickup[pair.second] = pair.first;
    }

    int max_task_id = 0;
    for (const auto &[id, _] : instance.tasks) {
      max_task_id = std::max(max_task_id, id);
    }

    instance.distance_mat.assign(max_task_id + 1,
                                 std::vector<double>(max_task_id + 1, 0.0));
    for (const auto &[i, t1] : instance.tasks) {
      for (const auto &[j, t2] : instance.tasks) {
        const double d = calculate_distance(t1, t2);
        instance.distance_mat[i][j] = d;
        instance.max_distance = std::max(instance.max_distance, d);
      }
    }

    return instance;
  }
};