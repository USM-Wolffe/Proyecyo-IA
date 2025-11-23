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

void RebuildPathBetween(DroneRoute &route, const Instance &inst, int start_tick,
                        int end_tick, const Coord &target) {
  if (start_tick >= end_tick) return;
  Coord current = route.timeline[start_tick].coord;
  for (int t = start_tick + 1; t <= end_tick; ++t) {
    Coord next = StepTowards(current, target);
    if (!inst.InBounds(next) ||
        inst.grid[next.row][next.col].type == CellType::kObstacle) {
      auto moves = GetValidMoves(inst, current);
      next = moves.empty() ? current : moves.front();
    }
    route.timeline[t].coord = next;
    current = next;
  }
}

bool SwapSegmentBetweenDrones(Solution &sol, const Instance &inst,
                               size_t drone1_idx, size_t drone2_idx, int t1,
                               int t2, int segment_len) {
  if (drone1_idx >= sol.drones.size() || drone2_idx >= sol.drones.size())
    return false;
  if (drone1_idx == drone2_idx) return false;
  auto &route1 = sol.drones[drone1_idx];
  auto &route2 = sol.drones[drone2_idx];
  if (!route1.active || !route2.active) return false;

  const int horizon = static_cast<int>(route1.timeline.size()) - 1;
  if (t1 < 1 || t2 < 1 || t1 + segment_len > horizon || t2 + segment_len > horizon)
    return false;

  // Intercambiar segmentos
  for (int i = 0; i < segment_len; ++i) {
    swap(route1.timeline[t1 + i].coord, route2.timeline[t2 + i].coord);
  }

  // Ajustar transiciones para mantener adyacencia
  if (t1 > 0) {
    RebuildPathBetween(route1, inst, t1 - 1, t1, route1.timeline[t1].coord);
  }
  if (t1 + segment_len <= horizon) {
    RebuildPathBetween(route1, inst, t1 + segment_len - 1, t1 + segment_len,
                       route1.timeline[t1 + segment_len].coord);
  }
  if (t2 > 0) {
    RebuildPathBetween(route2, inst, t2 - 1, t2, route2.timeline[t2].coord);
  }
  if (t2 + segment_len <= horizon) {
    RebuildPathBetween(route2, inst, t2 + segment_len - 1, t2 + segment_len,
                       route2.timeline[t2 + segment_len].coord);
  }

  return true;
}

bool InsertUrgentVisit(DroneRoute &route, const Instance &inst, int target_tick,
                       const Coord &urgent_cell) {
  if (target_tick < 1 || target_tick >= static_cast<int>(route.timeline.size()) - 1)
    return false;
  if (!inst.InBounds(urgent_cell) ||
      inst.grid[urgent_cell.row][urgent_cell.col].type == CellType::kObstacle)
    return false;

  // Guardar posición original después de target_tick para reconstruir el sufijo
  const Coord original_after = route.timeline[target_tick + 1].coord;

  // Reconstruir ruta para llegar a la celda urgente en target_tick
  RebuildPathBetween(route, inst, 0, target_tick, urgent_cell);
  route.timeline[target_tick].coord = urgent_cell;

  // Ajustar sufijo desde target_tick hacia la posición original
  RebuildPathBetween(route, inst, target_tick, static_cast<int>(route.timeline.size()) - 1,
                     original_after);

  return true;
}

bool ReverseSegment(DroneRoute &route, const Instance &inst, int start_tick,
                    int end_tick) {
  if (start_tick < 1 || end_tick < 1 || start_tick >= end_tick)
    return false;
  if (end_tick >= static_cast<int>(route.timeline.size())) return false;

  // Invertir el segmento
  int len = end_tick - start_tick + 1;
  for (int i = 0; i < len / 2; ++i) {
    swap(route.timeline[start_tick + i].coord,
         route.timeline[end_tick - i].coord);
  }

  // Ajustar transiciones para mantener adyacencia
  if (start_tick > 0) {
    RebuildPathBetween(route, inst, start_tick - 1, start_tick,
                       route.timeline[start_tick].coord);
  }
  if (end_tick < static_cast<int>(route.timeline.size()) - 1) {
    RebuildPathBetween(route, inst, end_tick, end_tick + 1,
                       route.timeline[end_tick + 1].coord);
  }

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

      // Nota: Los drones no necesariamente parten de las bases según especificación
      // Se eliminó la validación base_mismatch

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

  // Generar lista de celdas válidas para inicio (no obstáculos)
  vector<Coord> valid_start_cells;
  for (int r = 0; r < inst.rows; ++r) {
    for (int c = 0; c < inst.cols; ++c) {
      if (inst.grid[r][c].type != CellType::kObstacle) {
        valid_start_cells.push_back({r, c});
      }
    }
  }

  if (valid_start_cells.empty()) return sol;

  uniform_int_distribution<size_t> start_dist(0, valid_start_cells.size() - 1);

  for (auto &route : sol.drones) {
    if (!route.active) continue;
    // Partir de una celda válida aleatoria (no necesariamente la base)
    route.timeline[0].coord = valid_start_cells[start_dist(rng)];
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

  // Identificar celdas urgentes para el movimiento de inserción
  vector<Coord> urgent_cells;
  for (const auto &kv : inst.urgency_map) {
    if (kv.second > 0.0) {
      urgent_cells.push_back(kv.first);
    }
  }

  for (int iter = 0; iter < max_iters; ++iter) {
    bool improved = false;
    Solution iteration_best_solution;
    Evaluation iteration_best_eval{};
    iteration_best_eval.cost = numeric_limits<double>::infinity();

    // Movimiento 1: Cambio de posición básico (original)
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
        for (int t1 = 1; t1 < horizon_T - 2; t1 += 3) {
          for (int t2 = 1; t2 < horizon_T - 2; t2 += 3) {
            const int seg_len = min(3, horizon_T - max(t1, t2));
            if (seg_len < 2) continue;
            Solution neighbor = current;
            if (SwapSegmentBetweenDrones(neighbor, inst, d1, d2, t1, t2, seg_len)) {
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

    // Movimiento 3: Inserción de visita urgente
    for (size_t drone_idx = 0; drone_idx < current.drones.size(); ++drone_idx) {
      if (!current.drones[drone_idx].active) continue;
      for (const auto &urgent : urgent_cells) {
        for (int t = 5; t < horizon_T - 5; t += 5) {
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

    // Movimiento 4: Reversión de segmento
    for (size_t drone_idx = 0; drone_idx < current.drones.size(); ++drone_idx) {
      if (!current.drones[drone_idx].active) continue;
      for (int start = 1; start < horizon_T - 5; start += 3) {
        for (int len = 3; len <= 8 && start + len < horizon_T; len += 2) {
          Solution neighbor = current;
          auto &neighbor_route = neighbor.drones[drone_idx];
          if (ReverseSegment(neighbor_route, inst, start, start + len - 1)) {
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

    if (!improved) {
      break;
    }
    current = move(iteration_best_solution);
    current_eval = iteration_best_eval;
  }

  return current;
}
