 #pragma once
 
 #include <cstddef>
 #include <functional>
 
 struct Coord {
   int row{0};
   int col{0};
 
   bool operator==(const Coord &other) const noexcept {
     return row == other.row && col == other.col;
   }
 };
 
 struct CoordHash {
   std::size_t operator()(const Coord &c) const noexcept {
     std::size_t seed = 0;
     seed ^= static_cast<std::size_t>(c.row) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
     seed ^= static_cast<std::size_t>(c.col) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
     return seed;
   }
 };
