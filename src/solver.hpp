#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iomanip>
#include <limits>
#include <ostream>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "problem.hpp"

class Solution;

class FeasibilityChecker {
public:
  static bool check_solution(const Solution &solution);
  static bool check_route(const std::vector<int> &route,
                          const ProblemInstance &instance);
  static bool check_capacity(const std::vector<int> &route,
                             const ProblemInstance &instance);
  static int calculate_capacity_violation(const std::vector<int> &route,
                                          const ProblemInstance &instance);
  static bool check_time_windows(const std::vector<int> &route,
                                 const ProblemInstance &instance);
  static int calculate_time_window_violation(const std::vector<int> &route,
                                             const ProblemInstance &instance);
  static bool check_pickup_before_delivery(const std::vector<int> &route,
                                           const ProblemInstance &instance);
  static bool
  check_pickup_before_delivery_for_solution(const Solution &solution);
};

class CostEvaluator {
public:
  static double route_cost(const std::vector<int> &route,
                           const ProblemInstance &instance) {
    int last_task = 0;
    double cost = 0.0;
    for (int task_id : route) {
      cost += instance.distance_mat[last_task][task_id];
      last_task = task_id;
    }
    cost += instance.distance_mat[last_task][0];
    return cost;
  }

  static double distance_cost(const Solution &solution);
  static double calculate_capacity_violation(const Solution &solution);
  static double calculate_time_window_violation(const Solution &solution);
};

class Solution {
public:
  const ProblemInstance *instance = nullptr;
  std::vector<std::vector<int>> routes;
  std::set<int> assigned_requests;
  std::set<int> request_bank;
  std::unordered_map<int, int> task_to_route;

  double distance_cost = 0.0;
  int vehicle_count = 0;

  Solution() = default;

  explicit Solution(const ProblemInstance &ins) : instance(&ins) {
    routes.assign(ins.number_of_vehicles, std::vector<int>{0, 0});
    for (const auto &[rid, _] : ins.requests) {
      request_bank.insert(rid);
    }
  }

  std::string to_string() const {
    std::ostringstream oss;
    oss << "未分配请求: " << request_bank.size() << "\n";
    oss << std::fixed << std::setprecision(2) << "距离成本: " << distance_cost
        << "\n";
    oss << "车辆数量: " << vehicle_count << "\n";
    return oss.str();
  }

  void update_info() {
    vehicle_count = 0;
    for (const auto &route : routes) {
      if (route.size() > 2) {
        ++vehicle_count;
      }
    }
    distance_cost = CostEvaluator::distance_cost(*this);
  }

  double calculate_insertion_cost_increase(int request_id, int route_idx,
                                           int pickup_pos, int delivery_pos,
                                           std::mt19937 &rng) const {
    const auto &ins = *instance;
    int pickup_id = ins.requests.at(request_id).first;
    int delivery_id = ins.requests.at(request_id).second;

    const auto &route = routes[route_idx];

    std::uniform_real_distribution<double> noise_dist(-0.01 * ins.max_distance,
                                                      0.01 * ins.max_distance);
    const double noise = noise_dist(rng);

    if (pickup_pos == delivery_pos) {
      const int after = route[delivery_pos];
      const int before = route[delivery_pos - 1];
      double ans = 0.0;
      ans += ins.distance_mat[before][pickup_id];
      ans += ins.distance_mat[pickup_id][delivery_id];
      ans += ins.distance_mat[delivery_id][after];
      ans -= ins.distance_mat[before][after];
      return std::max(0.0, ans + noise);
    }

    const int after_delivery = route[delivery_pos];
    const int before_delivery = route[delivery_pos - 1];
    const int after_pickup = route[pickup_pos];
    const int before_pickup = route[pickup_pos - 1];

    double ans = 0.0;
    ans += ins.distance_mat[before_pickup][pickup_id];
    ans += ins.distance_mat[pickup_id][after_pickup];
    ans += ins.distance_mat[before_delivery][delivery_id];
    ans += ins.distance_mat[delivery_id][after_delivery];
    ans -= ins.distance_mat[before_pickup][after_pickup];
    ans -= ins.distance_mat[before_delivery][after_delivery];

    return std::max(0.0, ans + noise);
  }

  double calculate_removal_cost_reduction(int request_id,
                                          std::mt19937 &rng) const {
    const auto &ins = *instance;
    int pickup_id = ins.requests.at(request_id).first;
    int delivery_id = ins.requests.at(request_id).second;

    auto route_idx = task_to_route.at(pickup_id);

    const auto &route = routes[route_idx];
    auto p_it = std::find(route.begin(), route.end(), pickup_id);
    auto d_it = std::find(route.begin(), route.end(), delivery_id);
    const int pickup_pos = static_cast<int>(std::distance(route.begin(), p_it));
    const int delivery_pos =
        static_cast<int>(std::distance(route.begin(), d_it));

    std::uniform_real_distribution<double> noise_dist(-0.01 * ins.max_distance,
                                                      0.01 * ins.max_distance);
    const double noise = noise_dist(rng);

    if (pickup_pos + 1 == delivery_pos) {
      const int after = route[delivery_pos + 1];
      const int before = route[pickup_pos - 1];
      double ans = 0.0;
      ans += ins.distance_mat[before][pickup_id];
      ans += ins.distance_mat[pickup_id][delivery_id];
      ans += ins.distance_mat[delivery_id][after];
      ans -= ins.distance_mat[before][after];
      return std::max(0.0, ans + noise);
    }

    const int after_delivery = route[delivery_pos + 1];
    const int before_delivery = route[delivery_pos - 1];
    const int after_pickup = route[pickup_pos + 1];
    const int before_pickup = route[pickup_pos - 1];

    double ans = 0.0;
    ans += ins.distance_mat[before_pickup][pickup_id];
    ans += ins.distance_mat[pickup_id][after_pickup];
    ans += ins.distance_mat[before_delivery][delivery_id];
    ans += ins.distance_mat[delivery_id][after_delivery];
    ans -= ins.distance_mat[before_pickup][after_pickup];
    ans -= ins.distance_mat[before_delivery][after_delivery];

    return std::max(0.0, ans + noise);
  }

  std::tuple<int, int, double> best_insert(int request_id, int route_idx,
                                           std::mt19937 &rng) const {
    const auto &req = instance->requests.at(request_id);
    int pickup_id = req.first;
    int delivery_id = req.second;

    int best_pickup_pos = -1;
    int best_delivery_pos = -1;
    double best_cost_increase = std::numeric_limits<double>::infinity();
    constexpr double tie_epsilon = 1e-6;

    const auto &route = routes[route_idx];
    std::uniform_real_distribution<double> tie_break(0.0, 1.0);

    for (int pickup_pos = 1; pickup_pos < (route.size()); ++pickup_pos) {
      for (int delivery_pos = pickup_pos; delivery_pos < (route.size());
           ++delivery_pos) {
        const double cost_increase = calculate_insertion_cost_increase(
            request_id, route_idx, pickup_pos, delivery_pos, rng);

        std::vector<int> new_route;
        new_route.reserve(route.size() + 2);
        new_route.insert(new_route.end(), route.begin(),
                         route.begin() + pickup_pos);
        new_route.push_back(pickup_id);
        new_route.insert(new_route.end(), route.begin() + pickup_pos,
                         route.begin() + delivery_pos);
        new_route.push_back(delivery_id);
        new_route.insert(new_route.end(), route.begin() + delivery_pos,
                         route.end());

        if (!FeasibilityChecker::check_route(new_route, *instance)) {
          continue;
        }

        if (cost_increase < best_cost_increase - tie_epsilon) {
          best_cost_increase = cost_increase;
          best_pickup_pos = pickup_pos;
          best_delivery_pos = delivery_pos;
        } else if (std::abs(cost_increase - best_cost_increase) <=
                   tie_epsilon) {
          if (tie_break(rng) < 0.5) {
            best_cost_increase = cost_increase;
            best_pickup_pos = pickup_pos;
            best_delivery_pos = delivery_pos;
          }
        }
      }
    }

    return {best_pickup_pos, best_delivery_pos, best_cost_increase};
  }

  std::tuple<int, int, int, double>
  greedy_insert_cost_increase(int request_id, std::mt19937 &rng) const {
    double best_cost_increase = std::numeric_limits<double>::infinity();
    int best_pickup_pos = -1;
    int best_delivery_pos = -1;
    int best_insert_route_idx = -1;

    for (int i = 0; i < static_cast<int>(routes.size()); ++i) {
      auto [pickup_pos, delivery_pos, cost_increase] =
          best_insert(request_id, i, rng);
      if (cost_increase < best_cost_increase) {
        best_cost_increase = cost_increase;
        best_pickup_pos = pickup_pos;
        best_delivery_pos = delivery_pos;
        best_insert_route_idx = i;
      }
    }

    return {best_insert_route_idx, best_pickup_pos, best_delivery_pos,
            best_cost_increase};
  }

  double regret_value(int request_id, int k, std::mt19937 &rng) const {
    std::vector<double> cost_increases;
    cost_increases.reserve(routes.size());
    for (int i = 0; i < static_cast<int>(routes.size()); ++i) {
      auto [p, d, cost] = best_insert(request_id, i, rng);
      (void)p;
      (void)d;
      cost_increases.push_back(cost);
    }
    std::sort(cost_increases.begin(), cost_increases.end());
    if (static_cast<int>(cost_increases.size()) < k) {
      throw std::runtime_error("Insufficient routes for regret value");
    }
    return cost_increases[k - 1] - cost_increases[0];
  }
};

inline bool FeasibilityChecker::check_solution(const Solution &solution) {
  const auto &instance = *solution.instance;
  for (const auto &route : solution.routes) {
    if (!check_route(route, instance)) {
      return false;
    }
  }
  return true;
}

inline bool FeasibilityChecker::check_route(const std::vector<int> &route,
                                            const ProblemInstance &instance) {
  return check_capacity(route, instance) &&
         check_time_windows(route, instance) &&
         check_pickup_before_delivery(route, instance);
}

inline bool
FeasibilityChecker::check_capacity(const std::vector<int> &route,
                                   const ProblemInstance &instance) {
  int current_load = 0;
  // const double capacity = 1.2 *
  // static_cast<double>(instance.vehicle_capacity);
  const double capacity = static_cast<double>(instance.vehicle_capacity);
  for (int task_id : route) {
    const auto &task = instance.tasks.at(task_id);
    current_load += task.demand;
    if (static_cast<double>(current_load) > capacity) {
      return false;
    }
  }
  return true;
}

inline int FeasibilityChecker::calculate_capacity_violation(
    const std::vector<int> &route, const ProblemInstance &instance) {
  int current_load = 0;
  int violation = 0;
  for (int task_id : route) {
    const auto &task = instance.tasks.at(task_id);
    current_load += task.demand;
    if (current_load > instance.vehicle_capacity) {
      violation = std::max(violation, current_load - instance.vehicle_capacity);
    }
    /*
    if (static_cast<double>(violation) >
        0.2 * static_cast<double>(instance.vehicle_capacity)) {
      return static_cast<int>(1e9);
    }
    */
  }
  return violation;
}

inline bool
FeasibilityChecker::check_time_windows(const std::vector<int> &route,
                                       const ProblemInstance &instance) {
  double current_time = 0.0;
  int last_visit = 0;
  for (int task_id : route) {
    const auto &task = instance.tasks.at(task_id);
    const double due_time = static_cast<double>(task.due_time);
    //+0.2 * instance.average_time_window_width;
    const double arrival =
        current_time + instance.distance_mat[last_visit][task_id];
    if (arrival < static_cast<double>(task.ready_time)) {
      current_time = static_cast<double>(task.ready_time + task.service_time);
    } else if (arrival > due_time) {
      return false;
    } else {
      current_time = arrival + static_cast<double>(task.service_time);
    }
    last_visit = task_id;
  }
  return true;
}

inline int FeasibilityChecker::calculate_time_window_violation(
    const std::vector<int> &route, const ProblemInstance &instance) {
  double current_time = 0.0;
  int last_visit = 0;
  double violation = 0.0;
  for (int task_id : route) {
    const auto &task = instance.tasks.at(task_id);
    const double arrival =
        current_time + instance.distance_mat[last_visit][task_id];
    if (arrival < static_cast<double>(task.ready_time)) {
      current_time = static_cast<double>(task.ready_time + task.service_time);
    } else if (arrival > static_cast<double>(task.due_time)) {
      violation += (arrival - static_cast<double>(task.due_time));
      current_time = arrival + static_cast<double>(task.service_time);
    } else {
      current_time = arrival + static_cast<double>(task.service_time);
    }
    last_visit = task_id;

    /*
    if (violation > 0.2 * instance.average_time_window_width) {
      return static_cast<int>(1e9);
    }
    */
  }
  return static_cast<int>(violation);
}

inline bool FeasibilityChecker::check_pickup_before_delivery(
    const std::vector<int> &route, const ProblemInstance &instance) {
  std::set<int> vis;
  for (int task_id : route) {
    const auto &task = instance.tasks.at(task_id);
    if (task.pickup > 0 && !vis.count(task.pickup)) {
      return false;
    }
    vis.insert(task_id);
  }
  return true;
}

inline bool FeasibilityChecker::check_pickup_before_delivery_for_solution(
    const Solution &solution) {
  const auto &instance = *solution.instance;
  for (const auto &route : solution.routes) {
    if (!check_pickup_before_delivery(route, instance)) {
      return false;
    }
  }
  return true;
}

inline double CostEvaluator::distance_cost(const Solution &solution) {
  const auto &instance = *solution.instance;
  double total = 0.0;
  for (const auto &route : solution.routes) {
    total += route_cost(route, instance);
  }
  return total;
}

inline double
CostEvaluator::calculate_capacity_violation(const Solution &solution) {
  const auto &instance = *solution.instance;
  double total = 0.0;
  for (const auto &route : solution.routes) {
    total += FeasibilityChecker::calculate_capacity_violation(route, instance);
  }
  return total;
}

inline double
CostEvaluator::calculate_time_window_violation(const Solution &solution) {
  const auto &instance = *solution.instance;
  double total = 0.0;
  for (const auto &route : solution.routes) {
    total +=
        FeasibilityChecker::calculate_time_window_violation(route, instance);
  }
  return total;
}

inline bool real_check_solution(const Solution &solution) {
  int capacity = solution.instance->vehicle_capacity;
  auto &dist = solution.instance->distance_mat;
  for (const auto &route : solution.routes) {
    int load = 0;
    int current_time = 0;
    int last_task = 0;
    for (int task_id : route) {
      const auto &task = solution.instance->tasks.at(task_id);
      load += task.demand;
      if (load > capacity) {
        return false;
      }
      int arrival_time = current_time + dist[last_task][task_id];
      if (arrival_time < task.ready_time) {
        current_time = task.ready_time + task.service_time;
      } else if (arrival_time > task.due_time) {
        return false;
      } else {
        current_time = arrival_time + task.service_time;
      }
      last_task = task_id;
    }
  }
  return true;
}

class DestroyOperator {
public:
  int num_requests_to_remove = 4;
  double remove_greedy_index = 1.5;

  explicit DestroyOperator(int num = 4, double greedy = 1.5)
      : num_requests_to_remove(num), remove_greedy_index(greedy) {}

  static double calculate_similarity(const ProblemInstance &instance,
                                     int req_id1, int req_id2,
                                     double distance_coef, double time_coef) {
    const auto &req1 = instance.requests.at(req_id1);
    int pickup1 = req1.first;
    int delivery1 = req1.second;
    const auto &req2 = instance.requests.at(req_id2);
    int pickup2 = req2.first;
    int delivery2 = req2.second;

    const auto &p1 = instance.tasks.at(pickup1);
    const auto &d1 = instance.tasks.at(delivery1);
    const auto &p2 = instance.tasks.at(pickup2);
    const auto &d2 = instance.tasks.at(delivery2);

    double similarity = 0.0;
    similarity += distance_coef * instance.distance_mat[pickup1][pickup2];
    similarity += distance_coef * instance.distance_mat[delivery1][delivery2];
    similarity += time_coef * std::abs(p1.ready_time - p2.ready_time);
    similarity += time_coef * std::abs(d1.ready_time - d2.ready_time);
    similarity += time_coef * std::abs(p1.due_time - p2.due_time);
    similarity += time_coef * std::abs(d1.due_time - d2.due_time);
    similarity += std::abs(p1.demand - p2.demand);
    return similarity;
  }

  static void remove_inplace(Solution &solution, int request_id) {
    const auto &req = solution.instance->requests.at(request_id);
    int pickup_id = req.first;
    int delivery_id = req.second;

    auto route_it = solution.task_to_route.find(pickup_id);
    if (route_it == solution.task_to_route.end() || route_it->second < 0) {
      return;
    }
    auto &route = solution.routes[route_it->second];

    route.erase(std::remove(route.begin(), route.end(), pickup_id),
                route.end());
    route.erase(std::remove(route.begin(), route.end(), delivery_id),
                route.end());

    solution.task_to_route[pickup_id] = -1;
    solution.task_to_route[delivery_id] = -1;
    solution.request_bank.insert(request_id);
    solution.assigned_requests.erase(request_id);
  }

  Solution remove(const Solution &solution, int request_id) const {
    Solution out = solution;
    remove_inplace(out, request_id);
    out.update_info();
    return out;
  }

  Solution shaw_remove(const Solution &solution, std::mt19937 &rng,
                       double distance_coef, double time_coef) const {
    Solution out = solution;
    if (out.assigned_requests.empty()) {
      return out;
    }

    std::vector<int> assigned(out.assigned_requests.begin(),
                              out.assigned_requests.end());
    std::uniform_int_distribution<size_t> pick(0, assigned.size() - 1);
    const int r = assigned[pick(rng)];

    std::set<int> to_remove{r};

    std::vector<int> sorted_assigned = assigned;
    std::sort(sorted_assigned.begin(), sorted_assigned.end(),
              [&](int a, int b) {
                return calculate_similarity(*out.instance, r, a, distance_coef,
                                            time_coef) <
                       calculate_similarity(*out.instance, r, b, distance_coef,
                                            time_coef);
              });

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    const int remove_count = std::max(0, num_requests_to_remove - 1);
    for (int i = 0; i < remove_count; ++i) {
      const int idx =
          static_cast<int>(std::pow(u01(rng), remove_greedy_index) *
                           static_cast<double>(sorted_assigned.size()));
      to_remove.insert(sorted_assigned[std::min(
          idx, static_cast<int>(sorted_assigned.size()) - 1)]);
    }

    for (int req_id : to_remove) {
      remove_inplace(out, req_id);
    }

    out.update_info();
    return out;
  }

  Solution worst_random_remove(const Solution &solution,
                               std::mt19937 &rng) const {
    Solution out = solution;
    if (out.assigned_requests.empty()) {
      return out;
    }

    std::vector<int> sorted_assigned(out.assigned_requests.begin(),
                                     out.assigned_requests.end());
    std::unordered_map<int, double> removal_score;
    for (int req_id : sorted_assigned) {
      removal_score[req_id] = out.calculate_removal_cost_reduction(req_id, rng);
    }
    std::sort(
        sorted_assigned.begin(), sorted_assigned.end(),
        [&](int a, int b) { return removal_score[a] > removal_score[b]; });

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::set<int> idx_to_remove;
    const int remove_count = std::min(num_requests_to_remove,
                                      static_cast<int>(sorted_assigned.size()));
    for (int i = 0; i < remove_count; ++i) {
      const int idx =
          static_cast<int>(std::pow(u01(rng), remove_greedy_index) *
                           static_cast<double>(sorted_assigned.size()));
      idx_to_remove.insert(
          std::min(idx, static_cast<int>(sorted_assigned.size()) - 1));
    }

    for (int idx : idx_to_remove) {
      remove_inplace(out, sorted_assigned[idx]);
    }

    out.update_info();
    return out;
  }

  Solution random_remove(const Solution &solution, std::mt19937 &rng) const {
    Solution out = solution;
    if (out.assigned_requests.empty()) {
      return out;
    }

    std::vector<int> assigned(out.assigned_requests.begin(),
                              out.assigned_requests.end());
    std::shuffle(assigned.begin(), assigned.end(), rng);
    const int remove_count =
        std::min(num_requests_to_remove, static_cast<int>(assigned.size()));

    for (int i = 0; i < remove_count; ++i) {
      remove_inplace(out, assigned[i]);
    }

    out.update_info();
    return out;
  }

  Solution route_remove(const Solution &solution, std::mt19937 &rng) const {
    Solution out = solution;
    if (out.assigned_requests.empty()) {
      return out;
    }

    auto route_idx = std::uniform_int_distribution<int>(
        0, static_cast<int>(out.routes.size()) - 1)(rng);

    while (solution.routes[route_idx].size() <= 2) {
      route_idx = std::uniform_int_distribution<int>(
          0, static_cast<int>(out.routes.size()) - 1)(rng);
    }

    const auto &route = solution.routes[route_idx];
    int request_num = (route.size() - 2) / 2;
    int remove_count = static_cast<int>(0.7 * static_cast<double>(request_num));

    for (auto task_id : route) {
      if (solution.instance->tasks.at(task_id).delivery > 0) {
        int req_id = solution.instance->pickup_to_request.at(task_id);
        remove_inplace(out, req_id);
      }
    }
    out.update_info();
    return out;
  }
};

class RepairOperator {
public:
  static void insert_inplace(Solution &solution, int request_id, int route_idx,
                             int pickup_pos, int delivery_pos) {
    const auto &req = solution.instance->requests.at(request_id);
    int pickup_id = req.first;
    int delivery_id = req.second;

    auto &route = solution.routes[route_idx];

    std::vector<int> new_route;
    new_route.reserve(route.size() + 2);
    new_route.insert(new_route.end(), route.begin(),
                     route.begin() + pickup_pos);
    new_route.push_back(pickup_id);
    new_route.insert(new_route.end(), route.begin() + pickup_pos,
                     route.begin() + delivery_pos);
    new_route.push_back(delivery_id);
    new_route.insert(new_route.end(), route.begin() + delivery_pos,
                     route.end());

    route = std::move(new_route);

    solution.task_to_route[pickup_id] = route_idx;
    solution.task_to_route[delivery_id] = route_idx;
    solution.assigned_requests.insert(request_id);
    solution.request_bank.erase(request_id);
  }

  static Solution insert(const Solution &solution, int request_id,
                         int route_idx, int pickup_pos, int delivery_pos) {
    Solution out = solution;
    insert_inplace(out, request_id, route_idx, pickup_pos, delivery_pos);
    out.update_info();
    return out;
  }

  static Solution swap_fix(const Solution &solution) {
    Solution out = solution;
    const auto &dist = out.instance->distance_mat;

    for (auto &route : out.routes) {
      if (route.size() <= 2) {
        continue;
      }
      for (size_t i = 1; i + 2 < route.size(); ++i) {
        const size_t j = i + 1;
        const double old_cost = dist[route[i - 1]][route[i]] +
                                dist[route[i]][route[j]] +
                                dist[route[j]][route[j + 1]];
        const double new_cost = dist[route[i - 1]][route[j]] +
                                dist[route[j]][route[i]] +
                                dist[route[i]][route[j + 1]];
        if (old_cost > new_cost) {
          std::swap(route[i], route[j]);
          if (FeasibilityChecker::check_route(route, *out.instance)) {
            break;
          }
          std::swap(route[i], route[j]);
        }
      }
    }

    out.update_info();
    return out;
  }

  static Solution greedy_repair(const Solution &solution, std::mt19937 &rng) {
    Solution out = solution;

    std::unordered_map<int, int> best_route;
    std::unordered_map<int, int> best_pickup;
    std::unordered_map<int, int> best_delivery;
    std::unordered_map<int, double> best_cost;

    for (int request_id : out.request_bank) {
      auto [route_idx, pickup_pos, delivery_pos, cost_increase] =
          out.greedy_insert_cost_increase(request_id, rng);
      best_route[request_id] = route_idx;
      best_pickup[request_id] = pickup_pos;
      best_delivery[request_id] = delivery_pos;
      best_cost[request_id] = cost_increase;
    }

    std::vector<int> sorted_unassigned(out.request_bank.begin(),
                                       out.request_bank.end());
    std::sort(sorted_unassigned.begin(), sorted_unassigned.end(),
              [&](int a, int b) { return best_cost.at(a) < best_cost.at(b); });

    for (int request_id : sorted_unassigned) {
      if (best_route[request_id] != -1) {
        insert_inplace(out, request_id, best_route[request_id],
                       best_pickup[request_id], best_delivery[request_id]);
      }
    }

    out.update_info();
    return out;
  }

  Solution regret2_repair(const Solution &solution, std::mt19937 &rng) const {
    Solution out = solution;
    std::vector<int> to_insert(out.request_bank.begin(),
                               out.request_bank.end());
    std::unordered_map<int, double> regret_score;
    for (int req_id : to_insert) {
      regret_score[req_id] = out.regret_value(req_id, 2, rng);
    }

    std::sort(to_insert.begin(), to_insert.end(), [&](int a, int b) {
      return regret_score.at(a) > regret_score.at(b);
    });

    for (int request_id : to_insert) {
      auto [route_idx, pickup_pos, delivery_pos, cost_increase] =
          out.greedy_insert_cost_increase(request_id, rng);
      (void)cost_increase;
      if (route_idx != -1) {
        insert_inplace(out, request_id, route_idx, pickup_pos, delivery_pos);
      }
    }

    out.update_info();
    return out;
  }

  Solution regret3_repair(const Solution &solution, std::mt19937 &rng) const {
    Solution out = solution;
    std::vector<int> to_insert(out.request_bank.begin(),
                               out.request_bank.end());
    std::unordered_map<int, double> regret_score;
    for (int req_id : to_insert) {
      regret_score[req_id] = out.regret_value(req_id, 3, rng);
    }

    std::sort(to_insert.begin(), to_insert.end(), [&](int a, int b) {
      return regret_score.at(a) > regret_score.at(b);
    });

    for (int request_id : to_insert) {
      auto [route_idx, pickup_pos, delivery_pos, cost_increase] =
          out.greedy_insert_cost_increase(request_id, rng);
      (void)cost_increase;
      if (route_idx != -1) {
        insert_inplace(out, request_id, route_idx, pickup_pos, delivery_pos);
      }
    }

    out.update_info();
    return out;
  }

  Solution regret4_repair(const Solution &solution, std::mt19937 &rng) const {
    Solution out = solution;
    std::vector<int> to_insert(out.request_bank.begin(),
                               out.request_bank.end());
    std::unordered_map<int, double> regret_score;
    for (int req_id : to_insert) {
      regret_score[req_id] = out.regret_value(req_id, 4, rng);
    }

    std::sort(to_insert.begin(), to_insert.end(), [&](int a, int b) {
      return regret_score.at(a) > regret_score.at(b);
    });

    for (int request_id : to_insert) {
      auto [route_idx, pickup_pos, delivery_pos, cost_increase] =
          out.greedy_insert_cost_increase(request_id, rng);
      (void)cost_increase;
      if (route_idx != -1) {
        insert_inplace(out, request_id, route_idx, pickup_pos, delivery_pos);
      }
    }

    out.update_info();
    return out;
  }
};

class ALNS {
public:
  double eps = 1e-6;
  const ProblemInstance &instance;

  double vehicle_coef = 1e3;
  double distance_coef = 0.0;
  double time_coef = 0.0;
  double capacity_coef = 0.0;
  double unassigned_coef = 1e3;

  int sigma1 = 8;
  int sigma2 = 4;
  int sigma3 = 1;

  double rho = 0.2;
  double alpha = 0.98;

  int segment_length = 100;
  int segment_counter = 0;

  struct Stats {
    int iterations = 0;
    int infeasible_rejected = 0;
    int better_accepted = 0;
    int worse_candidates = 0;
    int worse_accepted = 0;
  };

  Stats stats;

  Solution best_feasible_solution;
  double best_feasible_cost = std::numeric_limits<double>::infinity();
  double temperature = 0.0;
  double min_temperature = 0.001;

  DestroyOperator destroy_operators;
  RepairOperator repair_operators;

  std::vector<std::function<Solution(const Solution &, std::mt19937 &)>>
      destroy_pool;
  std::vector<std::function<Solution(const Solution &, std::mt19937 &)>>
      repair_pool;

  std::vector<double> destroy_weights;
  std::vector<double> repair_weights;
  std::vector<double> destroy_scores;
  std::vector<double> repair_scores;
  std::vector<int> destroy_uses;
  std::vector<int> repair_uses;

  std::mt19937 rng;

  explicit ALNS(const ProblemInstance &ins,
                int seed = static_cast<int>(std::random_device{}()))
      : instance(ins), distance_coef(0.4 * vehicle_coef / ins.max_distance),
        time_coef(0.9 * vehicle_coef / ins.average_time_window_width),
        capacity_coef(0.9 * vehicle_coef / ins.half_capacity),
        best_feasible_solution(ins),
        rng(static_cast<std::mt19937::result_type>(seed)) {
    destroy_pool = {
        [this](const Solution &s, std::mt19937 &g) {
          return destroy_operators.shaw_remove(s, g, distance_coef, time_coef);
        },
        [this](const Solution &s, std::mt19937 &g) {
          return destroy_operators.worst_random_remove(s, g);
        },
        [this](const Solution &s, std::mt19937 &g) {
          return destroy_operators.random_remove(s, g);
        },
        [this](const Solution &s, std::mt19937 &g) {
          return destroy_operators.route_remove(s, g);
        },
    };

    repair_pool = {
        [](const Solution &s, std::mt19937 &g) {
          return RepairOperator::greedy_repair(s, g);
        },
        [this](const Solution &s, std::mt19937 &g) {
          return repair_operators.regret2_repair(s, g);
        },
        [this](const Solution &s, std::mt19937 &g) {
          return repair_operators.regret3_repair(s, g);
        },
        [this](const Solution &s, std::mt19937 &g) {
          return repair_operators.regret4_repair(s, g);
        },
    };

    destroy_weights.assign(destroy_pool.size(), 1.0);
    repair_weights.assign(repair_pool.size(), 1.0);
    destroy_scores.assign(destroy_pool.size(), 0.0);
    repair_scores.assign(repair_pool.size(), 0.0);
    destroy_uses.assign(destroy_pool.size(), 0);
    repair_uses.assign(repair_pool.size(), 0);

    best_feasible_solution = generate_initial_solution();
    best_feasible_cost = calculate_obj(best_feasible_solution);
    temperature = 0.01 * best_feasible_cost;
  }

  Solution generate_initial_solution() {
    Solution solution(instance);

    std::vector<int> request_ids(solution.request_bank.begin(),
                                 solution.request_bank.end());
    std::sort(request_ids.begin(), request_ids.end());

    for (int request_id : request_ids) {
      const auto &req = instance.requests.at(request_id);
      int pickup_id = req.first;
      int delivery_id = req.second;

      int to_insert_route_idx = 0;
      for (int i = 1; i < static_cast<int>(solution.routes.size()); ++i) {
        if (solution.routes[i].size() <
            solution.routes[to_insert_route_idx].size()) {
          to_insert_route_idx = i;
        }
      }

      const auto &route = solution.routes[to_insert_route_idx];
      std::vector<int> new_route = route;
      new_route.pop_back();
      new_route.push_back(pickup_id);
      new_route.push_back(delivery_id);
      new_route.push_back(0);

      solution.task_to_route[pickup_id] = to_insert_route_idx;
      solution.task_to_route[delivery_id] = to_insert_route_idx;

      if (FeasibilityChecker::check_route(new_route, instance)) {
        solution.routes[to_insert_route_idx] = std::move(new_route);
        solution.request_bank.erase(request_id);
        solution.assigned_requests.insert(request_id);
      }
    }

    solution.update_info();

    if (FeasibilityChecker::check_solution(solution)) {
      best_feasible_solution = solution;
      best_feasible_cost = calculate_obj(solution);
    }

    return solution;
  }

  double calculate_obj(const Solution &solution) const {
    return vehicle_coef * static_cast<double>(solution.vehicle_count) +
           distance_coef * solution.distance_cost +
           time_coef *
               CostEvaluator::calculate_time_window_violation(solution) +
           capacity_coef *
               CostEvaluator::calculate_capacity_violation(solution) +
           unassigned_coef * static_cast<double>(solution.request_bank.size());
  }

  void segment_update() {
    if (segment_counter < segment_length) {
      return;
    }

    for (size_t i = 0; i < destroy_pool.size(); ++i) {
      if (destroy_uses[i] > 0) {
        destroy_weights[i] =
            (1.0 - rho) * destroy_weights[i] +
            rho * destroy_scores[i] / static_cast<double>(destroy_uses[i]);
      }
      destroy_scores[i] = 0.0;
      destroy_uses[i] = 0;
    }

    for (size_t i = 0; i < repair_pool.size(); ++i) {
      if (repair_uses[i] > 0) {
        repair_weights[i] =
            (1.0 - rho) * repair_weights[i] +
            rho * repair_scores[i] / static_cast<double>(repair_uses[i]);
      }
      repair_scores[i] = 0.0;
      repair_uses[i] = 0;
    }

    segment_counter = 0;
  }

  std::pair<int, std::function<Solution(const Solution &, std::mt19937 &)>>
  select_destroy_operator() {
    std::discrete_distribution<int> dist(destroy_weights.begin(),
                                         destroy_weights.end());
    int idx = dist(rng);
    return {idx, destroy_pool[idx]};
  }

  std::pair<int, std::function<Solution(const Solution &, std::mt19937 &)>>
  select_repair_operator() {
    std::discrete_distribution<int> dist(repair_weights.begin(),
                                         repair_weights.end());
    int idx = dist(rng);
    return {idx, repair_pool[idx]};
  }

  Solution iterate(const Solution &solution) {
    auto [destroy_idx, destroy_func] = select_destroy_operator();
    auto [repair_idx, repair_func] = select_repair_operator();

    Solution new_solution = destroy_func(solution, rng);
    new_solution = repair_func(new_solution, rng);

    ++destroy_uses[destroy_idx];
    ++repair_uses[repair_idx];
    ++segment_counter;
    temperature = std::max(temperature * alpha, min_temperature);

    ++stats.iterations;

    Solution result_solution = solution;

    if (!FeasibilityChecker::check_pickup_before_delivery_for_solution(
            new_solution)) {
      ++stats.infeasible_rejected;
    } else {
      new_solution = RepairOperator::swap_fix(new_solution);
      const double new_cost = calculate_obj(new_solution);
      const double old_cost = calculate_obj(solution);

      if (FeasibilityChecker::check_solution(new_solution)) {
        if (new_cost < best_feasible_cost - eps) {
          best_feasible_solution = new_solution;
          best_feasible_cost = new_cost;
          destroy_scores[destroy_idx] += sigma1;
          repair_scores[repair_idx] += sigma1;
        }
      }

      if (new_cost < old_cost - eps) {
        ++stats.better_accepted;
        destroy_scores[destroy_idx] += sigma2 + sigma3;
        repair_scores[repair_idx] += sigma2 + sigma3;
        result_solution = new_solution;
      } else if (new_cost > old_cost + eps) {
        ++stats.worse_candidates;
        const double acceptance =
            std::exp(-(new_cost - old_cost) / temperature);
        std::uniform_real_distribution<double> u01(0.0, 1.0);
        if (u01(rng) < acceptance) {
          ++stats.worse_accepted;
          destroy_scores[destroy_idx] += sigma3;
          repair_scores[repair_idx] += sigma3;
          result_solution = new_solution;
        }
      } else {
        result_solution = new_solution;
      }
    }

    segment_update();
    return result_solution;
  }
};
