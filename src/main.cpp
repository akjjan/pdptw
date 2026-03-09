#include <chrono>
#include <clocale>
#include <exception>
#include <iostream>
#include <string>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "problem.hpp"
#include "solver.hpp"

int main(int argc, char *argv[]) {
#ifdef _WIN32
  SetConsoleCP(CP_UTF8);
  SetConsoleOutputCP(CP_UTF8);
#endif
  std::setlocale(LC_ALL, ".UTF-8");

  if (argc < 2) {
    std::cerr << "Usage: pdptw <instance_path> [iterations] [seed]\n";
    return 1;
  }

  const std::string instance_path = argv[1];
  int iterations = 1000; // 默认迭代次数
  if (argc >= 3) {
    iterations = std::stoi(argv[2]);
  }
  int seed = static_cast<int>(std::random_device{}()); // 默认随机种子
  if (argc >= 4) {
    seed = std::stoi(argv[3]);
  }

  try {
    auto instance = LiLimParser::parse(instance_path);
    ALNS alns(instance, seed);

    auto current = alns.generate_initial_solution();
    // std::cout << "初始解:\n";
    // std::cout << current.to_string() << "\n";
    // std::cout << "-----------------------------\n";

    const auto t1 = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < iterations; ++i) {
      current = alns.iterate(current);
    }
    const auto t2 = std::chrono::high_resolution_clock::now();

    const double elapsed_seconds =
        std::chrono::duration<double>(t2 - t1).count();
    std::cout << "ALNS 迭代次数: " << iterations
              << ", 总共耗时: " << elapsed_seconds << " s, 平均每次迭代时间: "
              << (elapsed_seconds / static_cast<double>(iterations)) << " s\n";

    const auto &st = alns.stats;
    std::cout << "Stats: 迭代次数=" << st.iterations
              << ", 不可行解拒绝=" << st.infeasible_rejected
              << ", 更好解接受=" << st.better_accepted
              << ", 较差候选解=" << st.worse_candidates
              << ", 较差解接受=" << st.worse_accepted << "\n";

    std::cout << "最佳可行解是否有效: "
              << (FeasibilityChecker::check_solution(
                      alns.best_feasible_solution)
                      ? "有效"
                      : "无效")
              << "\n";
    std::cout << alns.best_feasible_solution.to_string() << "\n";
  } catch (const std::exception &ex) {
    std::cerr << "Error: " << ex.what() << "\n";
    return 2;
  }

  return 0;
}
