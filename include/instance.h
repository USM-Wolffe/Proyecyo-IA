 #pragma once
 
 #include <string>
 #include <unordered_map>
 #include <vector>
 
 #include "util.h"
 
 enum class CellType { kFree, kObstacle, kBase };
 
 struct BaseInfo {
   int id{0};
   Coord coord{};
 };
 
 struct CellInfo {
   CellType type{CellType::kFree};
   double initial_urgency{0.0};
 };
 
 struct Instance {
   std::string name;
   int rows{0};
   int cols{0};
   int max_drones{0};
   int horizon_T{0};
 
   std::vector<BaseInfo> bases;
   std::unordered_map<Coord, double, CoordHash> urgency_map;
   std::vector<std::vector<CellInfo>> grid;
 
   bool InBounds(const Coord &c) const noexcept;
 };
 
 Instance LoadInstanceFromFile(const std::string &path);
