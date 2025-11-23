#include "solution.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

using namespace std;

namespace {

constexpr int kNeighborOffsets[8][2] = {
    {0, 1},  {0, -1}, {1, 0},  {-1, 0},
    {1, 1},  {1, -1}, {-1, 1}, {-1, -1},
};

int ChebyshevDistance(const Coord &a, const Coord &b) {
  return max(abs(a.row - b.row), abs(a.col - b.col));
}

vector<Coord> GetValidMoves(const Instance &inst, const Coord &current) {
  vector<Coord> moves;
  moves.push_back(current);  // opción de permanecer

  for (const auto &offset : kNeighborOffsets) {
    Coord candidate{current.row + offset[0], current.col + offset[1]};
    if (!inst.InBounds(candidate)) continue;
    if (inst.grid[candidate.row][candidate.col].type == CellType::kObstacle) {
      continue;
    }
    moves.push_back(candidate);
  }

  return moves;
}

Coord StepTowards(const Coord &from, const Coord &target) {
  Coord next = from;
  if (from.row < target.row) ++next.row;
  if (from.row > target.row) --next.row;
  if (from.col < target.col) ++next.col;
  if (from.col > target.col) --next.col;
  return next;
}

void AdjustSuffixDeterministic(DroneRoute &route, const Instance &inst,
                               const DroneRoute &reference, int start_tick) {
  const int horizon = static_cast<int>(route.timeline.size()) - 1;
  for (int t = start_tick + 1; t <= horizon; ++t) {
    const Coord &prev = route.timeline[t - 1].coord;
    Coord desired = reference.timeline[t].coord;
    Coord candidate = StepTowards(prev, desired);
    if (!inst.InBounds(candidate) ||
        inst.grid[candidate.row][candidate.col].type == CellType::kObstacle) {
      auto moves = GetValidMoves(inst, prev);
      if (!moves.empty()) {
        candidate = moves.front();  // quedarse o primer vecino válido
      } else {
        candidate = prev;
      }
    }
    route.timeline[t].coord = candidate;
  }
}

}  // namespace

void Solution::Initialise(const Instance &inst, int max_drones, int horizon_T) {
  instance = &inst;
  drones.clear();

  const int active_drones = min<int>(max_drones, inst.bases.size());
  drones.resize(active_drones);
  for (int i = 0; i < active_drones; ++i) {
    drones[i].drone_id = i;
    drones[i].base_id = inst.bases[i].id;
    drones[i].timeline.assign(horizon_T + 1, {});
    drones[i].active = true;
  }
}

Evaluation Solution::Evaluate() const {
  if (instance == nullptr) {
    throw runtime_error("La solución no está inicializada");
  }

  Evaluation eval{};
  const Instance &inst = *instance;

  unordered_map<Coord, double, CoordHash> current_urg = inst.urgency_map;

  const int horizon_T = drones.empty() ? 0 : drones.front().timeline.size() - 1;

  for (int t = 0; t < horizon_T; ++t) {
    unordered_map<Coord, int, CoordHash> occupancy_tick;

    for (const auto &route : drones) {
      if (!route.active) continue;

      const TickState &state = route.timeline[t];
      const TickState &next_state = route.timeline[t + 1];

      if (!inst.InBounds(state.coord)) {
        eval.penalty_component += penalties.illegal_move;
        continue;
      }

      if (inst.grid[state.coord.row][state.coord.col].type == CellType::kObstacle) {
        eval.penalty_component += penalties.obstacle;
      }

      if (ChebyshevDistance(state.coord, next_state.coord) > 1) {
        eval.penalty_component += penalties.illegal_move;
      }

      if (t == 0) {
        const BaseInfo &base = inst.bases[route.base_id];
        if (!(state.coord == base.coord)) {
          eval.penalty_component += penalties.base_mismatch;
        }
      }

      if (++occupancy_tick[state.coord] > 1) {
        eval.penalty_component += penalties.collision;
      }
    }

    for (auto &kv : current_urg) {
      const Coord &coord = kv.first;
      double &urg = kv.second;
      eval.urgency_component += urg;
      urg += inst.urgency_map.at(coord);
    }

    for (const auto &route : drones) {
      if (!route.active) continue;
      const Coord &pos = route.timeline[t].coord;
      if (inst.urgency_map.count(pos)) {
        current_urg[pos] = 0.0;
      }
    }
  }

  eval.cost = eval.urgency_component + eval.penalty_component;
  return eval;
}

bool Solution::IsFeasible() const {
  if (instance == nullptr) return false;
  const Instance &inst = *instance;
  if (drones.empty()) return false;

  const int horizon_T = drones.front().timeline.size() - 1;
  for (const auto &route : drones) {
    if (!route.active) continue;
    if (route.timeline.size() != static_cast<size_t>(horizon_T + 1)) {
      return false;
    }
    const Coord base_coord = inst.bases[route.base_id].coord;
    if (!(route.timeline.front().coord == base_coord)) {
      return false;
    }
    for (int t = 0; t < horizon_T; ++t) {
      const Coord &cur = route.timeline[t].coord;
      const Coord &nxt = route.timeline[t + 1].coord;
      if (!inst.InBounds(cur) || !inst.InBounds(nxt)) return false;
      if (inst.grid[cur.row][cur.col].type == CellType::kObstacle) return false;
      if (ChebyshevDistance(cur, nxt) > 1) return false;
    }
  }

  for (int t = 0; t < horizon_T; ++t) {
    unordered_map<Coord, int, CoordHash> occ;
    for (const auto &route : drones) {
      if (!route.active) continue;
      const Coord &cur = route.timeline[t].coord;
      if (++occ[cur] > 1) return false;
    }
  }

  return true;
}

string Solution::Summary(const Evaluation &evaluation) const {
  (void)evaluation;
  ostringstream oss;
  for (const auto &route : drones) {
    if (!route.active) continue;
    oss << "D" << route.drone_id << ": B" << route.base_id << " -> ";
    for (size_t t = 0; t < route.timeline.size(); ++t) {
      const auto &state = route.timeline[t];
      oss << "(" << state.coord.row << "," << state.coord.col << ")";
      if (t + 1 < route.timeline.size()) oss << " - ";
    }
    oss << '\n';
  }
  return oss.str();
}

Solution BuildRandomInitialSolution(const Instance &inst, int max_drones,
                                    int horizon_T, unsigned seed) {
  Solution sol;
  sol.Initialise(inst, max_drones, horizon_T);
  if (sol.drones.empty()) return sol;

  mt19937 rng(seed);

  for (auto &route : sol.drones) {
    if (!route.active) continue;
    const Coord base = inst.bases[route.base_id].coord;
    route.timeline[0].coord = base;
    for (int t = 1; t <= horizon_T; ++t) {
      const Coord &prev = route.timeline[t - 1].coord;
      auto moves = GetValidMoves(inst, prev);
      uniform_int_distribution<size_t> dist(0, moves.size() - 1);
      route.timeline[t].coord = moves[dist(rng)];
    }
  }

  return sol;
}

Solution HillClimbingBestImprovement(const Instance &inst, Solution initial,
                                     int max_iters) {
  Solution current = move(initial);
  if (current.drones.empty()) return current;

  Evaluation current_eval = current.Evaluate();
  const int horizon_T = current.drones.front().timeline.size() - 1;

  for (int iter = 0; iter < max_iters; ++iter) {
    bool improved = false;
    Solution iteration_best_solution;
    Evaluation iteration_best_eval{};
    iteration_best_eval.cost = numeric_limits<double>::infinity();

    for (size_t drone_idx = 0; drone_idx < current.drones.size(); ++drone_idx) {
      const auto &route = current.drones[drone_idx];
      if (!route.active) continue;
      for (int t = 1; t < horizon_T; ++t) {
        const Coord &prev = route.timeline[t - 1].coord;
        const Coord &original = route.timeline[t].coord;
        auto moves = GetValidMoves(inst, prev);
        for (const auto &candidate : moves) {
          if (candidate == original) continue;
          Solution neighbor = current;
          auto &neighbor_route = neighbor.drones[drone_idx];
          neighbor_route.timeline[t].coord = candidate;
          AdjustSuffixDeterministic(neighbor_route, inst, route, t);
          Evaluation eval = neighbor.Evaluate();
          if (eval.cost + 1e-6 < current_eval.cost &&
              eval.cost + 1e-6 < iteration_best_eval.cost) {
            improved = true;
            iteration_best_eval = eval;
            iteration_best_solution = move(neighbor);
          }
        }
      }
    }

    if (!improved) {
      break;
    }
    current = move(iteration_best_solution);
    current_eval = iteration_best_eval;
  }

  return current;
}
