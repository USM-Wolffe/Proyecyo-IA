#include "instance.h"

#include <fstream>
#include <sstream>
#include <stdexcept>

using namespace std;
 
 namespace {
 
void ExpectKeyword(istringstream &iss, const string &expected) {
  string keyword;
   iss >> keyword;
   if (keyword != expected) {
    throw runtime_error("Se esperaba la palabra clave '" + expected +
                              "' y se obtuvo '" + keyword + "'");
   }
  iss >> ws;
 }
 
vector<string> ReadLines(const string &path) {
  ifstream in(path);
   if (!in) {
    throw runtime_error("No se pudo abrir el archivo: " + path);
   }
  vector<string> lines;
  string line;
  while (getline(in, line)) {
     if (!line.empty() && line.back() == '\r') {
       line.pop_back();
     }
     if (!line.empty()) {
       lines.push_back(line);
     }
   }
   return lines;
 }
 
 }  // namespace
 
 bool Instance::InBounds(const Coord &c) const noexcept {
   return c.row >= 0 && c.row < rows && c.col >= 0 && c.col < cols;
 }
 
Instance LoadInstanceFromFile(const string &path) {
   Instance inst;
   inst.name = path;
 
  auto lines = ReadLines(path);
  size_t cursor = 0;
 
  auto next_line = [&]() -> string {
     if (cursor >= lines.size()) {
       throw runtime_error("Formato inválido: líneas insuficientes");
     }
     return lines[cursor++];
   };
 
   // GRID_ROWS m
   {
    istringstream iss(next_line());
     ExpectKeyword(iss, "GRID_ROWS");
     iss >> inst.rows;
   }
 
   // GRID_COLS n
   {
    istringstream iss(next_line());
     ExpectKeyword(iss, "GRID_COLS");
     iss >> inst.cols;
   }
 
  inst.grid.assign(inst.rows, vector<CellInfo>(inst.cols));
 
  auto mark_obstacle = [&](const Coord &c) {
     if (!inst.InBounds(c)) {
       throw runtime_error("Obstáculo fuera de rango");
     }
     inst.grid[c.row][c.col].type = CellType::kObstacle;
   };
 
   // N_OBSTACLES o
  int obstacles = 0;
  {
    istringstream iss(next_line());
     ExpectKeyword(iss, "N_OBSTACLES");
     iss >> obstacles;
   }
   for (int i = 0; i < obstacles; ++i) {
    istringstream iss(next_line());
     Coord c{};
     iss >> c.row >> c.col;
     mark_obstacle(c);
   }
 
   // N_URGENCIES u
  int urgencies = 0;
  {
    istringstream iss(next_line());
     ExpectKeyword(iss, "N_URGENCIES");
     iss >> urgencies;
   }
   for (int i = 0; i < urgencies; ++i) {
    istringstream iss(next_line());
     Coord c{};
     double weight = 0.0;
     iss >> c.row >> c.col >> weight;
     if (!inst.InBounds(c)) {
       throw runtime_error("Urgencia fuera de rango");
     }
     inst.urgency_map[c] = weight;
     inst.grid[c.row][c.col].initial_urgency = weight;
   }
 
   // N_BASES b
   int bases = 0;
   {
    istringstream iss(next_line());
     ExpectKeyword(iss, "N_BASES");
     iss >> bases;
   }
   inst.bases.reserve(bases);
   for (int i = 0; i < bases; ++i) {
    istringstream iss(next_line());
     BaseInfo base{};
     iss >> base.id >> base.coord.row >> base.coord.col;
     if (!inst.InBounds(base.coord)) {
       throw runtime_error("Base fuera de rango");
     }
     inst.bases.push_back(base);
     inst.grid[base.coord.row][base.coord.col].type = CellType::kBase;
     // Las bases tienen urgencia 0 por estándar
     inst.grid[base.coord.row][base.coord.col].initial_urgency = 0.0;
     inst.urgency_map.erase(base.coord);  // Asegurar que no esté en el mapa de urgencias
   }

   // Inicializar urgencia para todas las celdas (excepto obstáculos y bases)
   // Si una celda no tiene peso especificado, se le asigna un peso mínimo de 1.0
   for (int r = 0; r < inst.rows; ++r) {
     for (int c = 0; c < inst.cols; ++c) {
       Coord cell{r, c};
       if (inst.grid[r][c].type == CellType::kObstacle) {
         continue;  // Los obstáculos no tienen urgencia
       }
       if (inst.grid[r][c].type == CellType::kBase) {
         continue;  // Las bases ya están manejadas
       }
       // Si la celda no tiene urgencia especificada, asignar peso mínimo de 1.0
       if (inst.urgency_map.find(cell) == inst.urgency_map.end()) {
         inst.urgency_map[cell] = 1.0;
         inst.grid[r][c].initial_urgency = 1.0;
       }
     }
   }

   return inst;
 }
