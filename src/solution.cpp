#include "solution.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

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

void RebuildPathSegment(DroneRoute &route, const Instance &inst, int start_tick,
                        int end_tick, const Coord &target) {
  if (start_tick >= end_tick || start_tick < 0) return;
  const int horizon = static_cast<int>(route.timeline.size()) - 1;
  if (end_tick > horizon) end_tick = horizon;

  Coord current = route.timeline[start_tick].coord;
  for (int t = start_tick + 1; t <= end_tick; ++t) {
    Coord next = StepTowards(current, target);
    if (!inst.InBounds(next) ||
        inst.grid[next.row][next.col].type == CellType::kObstacle) {
      auto moves = GetValidMoves(inst, current);
      if (!moves.empty()) {
        next = moves.front();
      } else {
        next = current;
      }
    }
    route.timeline[t].coord = next;
    current = next;
  }
}

bool SwapSegmentBetweenDrones(Solution &sol, const Instance &inst, size_t d1_idx,
                               size_t d2_idx, int t1_start, int t1_end, int t2_start,
                               int t2_end) {
  if (d1_idx >= sol.drones.size() || d2_idx >= sol.drones.size() ||
      d1_idx == d2_idx || !sol.drones[d1_idx].active ||
      !sol.drones[d2_idx].active) {
    return false;
  }

  const int horizon = static_cast<int>(sol.drones[d1_idx].timeline.size()) - 1;
  if (t1_start < 1 || t1_end > horizon || t1_start >= t1_end ||
      t2_start < 1 || t2_end > horizon || t2_start >= t2_end) {
    return false;
  }

  const int len1 = t1_end - t1_start + 1;
  const int len2 = t2_end - t2_start + 1;

  auto &route1 = sol.drones[d1_idx];
  auto &route2 = sol.drones[d2_idx];

  vector<Coord> seg1, seg2;
  for (int t = t1_start; t <= t1_end; ++t) {
    seg1.push_back(route1.timeline[t].coord);
  }
  for (int t = t2_start; t <= t2_end; ++t) {
    seg2.push_back(route2.timeline[t].coord);
  }

  for (int i = 0; i < len2 && (t1_start + i) <= horizon; ++i) {
    route1.timeline[t1_start + i].coord = seg2[i];
  }
  for (int i = 0; i < len1 && (t2_start + i) <= horizon; ++i) {
    route2.timeline[t2_start + i].coord = seg1[i];
  }

  if (t1_start > 0) {
    RebuildPathSegment(route1, inst, t1_start - 1, t1_end + 1,
                       route1.timeline[t1_end + 1].coord);
  }
  if (t2_start > 0) {
    RebuildPathSegment(route2, inst, t2_start - 1, t2_end + 1,
                       route2.timeline[t2_end + 1].coord);
  }

  AdjustSuffixDeterministic(route1, inst, route1, t1_end);
  AdjustSuffixDeterministic(route2, inst, route2, t2_end);

  return true;
}

bool ReverseSegment(DroneRoute &route, const Instance &inst, int start_tick,
                    int end_tick) {
  if (start_tick >= end_tick || start_tick < 1) return false;
  const int horizon = static_cast<int>(route.timeline.size()) - 1;
  if (end_tick > horizon) return false;

  int left = start_tick;
  int right = end_tick;
  while (left < right) {
    swap(route.timeline[left].coord, route.timeline[right].coord);
    ++left;
    --right;
  }

  if (start_tick > 0) {
    RebuildPathSegment(route, inst, start_tick - 1, start_tick + 1,
                       route.timeline[start_tick].coord);
  }
  AdjustSuffixDeterministic(route, inst, route, end_tick);

  return true;
}

bool InsertUrgentVisit(DroneRoute &route, const Instance &inst, int target_tick,
                       const Coord &urgent_cell) {
  if (target_tick < 1) return false;
  const int horizon = static_cast<int>(route.timeline.size()) - 1;
  if (target_tick > horizon) return false;
  if (!inst.InBounds(urgent_cell) ||
      inst.grid[urgent_cell.row][urgent_cell.col].type == CellType::kObstacle) {
    return false;
  }

  route.timeline[target_tick].coord = urgent_cell;

  if (target_tick > 0) {
    RebuildPathSegment(route, inst, target_tick - 1, target_tick + 1,
                       urgent_cell);
  }
  AdjustSuffixDeterministic(route, inst, route, target_tick);

  return true;
}

}  // namespace

void Solution::Initialise(const Instance &inst, int max_drones, int horizon_T) {
  instance = &inst;
  drones.clear();

  // Usar exactamente max_drones drones (pueden compartir bases)
  drones.resize(max_drones);
  for (int i = 0; i < max_drones; ++i) {
    drones[i].drone_id = i;
    // Asignar base de forma circular (permite múltiples drones por base)
    drones[i].base_id = inst.bases.empty() ? 0 : inst.bases[i % inst.bases.size()].id;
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

      // Validar que los drones partan de sus bases asignadas
      if (t == 0) {
        if (route.base_id >= 0 &&
            route.base_id < static_cast<int>(inst.bases.size())) {
          const BaseInfo &base = inst.bases[route.base_id];
          if (!(state.coord == base.coord)) {
            eval.penalty_component += penalties.base_mismatch;
          }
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
    // Validar que el dron parte de su base asignada
    if (route.base_id >= 0 &&
        route.base_id < static_cast<int>(inst.bases.size())) {
      const BaseInfo &base = inst.bases[route.base_id];
      if (!(route.timeline[0].coord == base.coord)) {
        return false;
      }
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
    
    // Los drones deben partir de su base asignada
    // Múltiples drones pueden compartir la misma base
    if (route.base_id >= 0 && route.base_id < static_cast<int>(inst.bases.size())) {
      const BaseInfo &base = inst.bases[route.base_id];
      route.timeline[0].coord = base.coord;
    } else {
      // Fallback: si no hay base válida, usar la primera base disponible
      if (!inst.bases.empty()) {
        route.timeline[0].coord = inst.bases[0].coord;
      }
    }
    
    // Generar ruta aleatoria desde la base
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

    // Movimiento 1: Cambio de posición en un tick (movimiento original)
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

    // Movimiento 2: Intercambio de segmentos entre drones
    for (size_t d1 = 0; d1 < current.drones.size(); ++d1) {
      if (!current.drones[d1].active) continue;
      for (size_t d2 = d1 + 1; d2 < current.drones.size(); ++d2) {
        if (!current.drones[d2].active) continue;
        const int seg_len = max(3, horizon_T / 10);
        for (int t1 = 1; t1 <= horizon_T - seg_len; t1 += seg_len) {
          for (int t2 = 1; t2 <= horizon_T - seg_len; t2 += seg_len) {
            Solution neighbor = current;
            if (SwapSegmentBetweenDrones(neighbor, inst, d1, d2, t1, t1 + seg_len - 1,
                                         t2, t2 + seg_len - 1)) {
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
      }
    }

    // Movimiento 3: Reversión de segmento
    for (size_t drone_idx = 0; drone_idx < current.drones.size(); ++drone_idx) {
      if (!current.drones[drone_idx].active) continue;
      const int seg_len = max(5, horizon_T / 8);
      for (int t = 1; t <= horizon_T - seg_len; t += seg_len / 2) {
        Solution neighbor = current;
        auto &neighbor_route = neighbor.drones[drone_idx];
        if (ReverseSegment(neighbor_route, inst, t, t + seg_len - 1)) {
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

    // Movimiento 4: Inserción de visita urgente
    if (!inst.urgency_map.empty()) {
      vector<pair<Coord, double>> urgent_cells;
      for (const auto &kv : inst.urgency_map) {
        urgent_cells.push_back({kv.first, kv.second});
      }
      sort(urgent_cells.begin(), urgent_cells.end(),
           [](const pair<Coord, double> &a, const pair<Coord, double> &b) {
             return a.second > b.second;
           });

      const int top_urgent = min(5, static_cast<int>(urgent_cells.size()));
      for (size_t drone_idx = 0; drone_idx < current.drones.size(); ++drone_idx) {
        if (!current.drones[drone_idx].active) continue;
        for (int i = 0; i < top_urgent; ++i) {
          const Coord &urgent = urgent_cells[i].first;
          for (int t = max(1, horizon_T / 4); t < horizon_T; t += horizon_T / 8) {
            Solution neighbor = current;
            auto &neighbor_route = neighbor.drones[drone_idx];
            if (InsertUrgentVisit(neighbor_route, inst, t, urgent)) {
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
