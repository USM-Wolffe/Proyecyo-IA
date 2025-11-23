 #pragma once
 
 #include <string>
 #include <vector>
 
 #include "instance.h"
 
 struct PenaltyWeights {
   double obstacle = 1'000'000.0;
   double collision = 1'000'000.0;
   double illegal_move = 500'000.0;
   double base_mismatch = 500'000.0;
 };
 
 struct TickState {
   Coord coord{};
   double urgency_before{0.0};
 };
 
 struct DroneRoute {
   int drone_id{0};
   int base_id{0};
   std::vector<TickState> timeline;
   bool active{false};
 };
 
 struct Evaluation {
   double cost{0.0};
   double urgency_component{0.0};
   double penalty_component{0.0};
 };
 
 struct Solution {
   const Instance *instance{nullptr};
   std::vector<DroneRoute> drones;
  PenaltyWeights penalties{};
 
   void Initialise(const Instance &inst, int max_drones, int horizon_T);
   Evaluation Evaluate() const;
   bool IsFeasible() const;
  std::string Summary(const Evaluation &evaluation) const;
 };
 
 Solution BuildRandomInitialSolution(const Instance &inst, int max_drones,
                                    int horizon_T, unsigned seed);
Solution HillClimbingBestImprovement(const Instance &inst, Solution initial,
                                     int max_iters);
