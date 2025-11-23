#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

#include "instance.h"
#include "solution.h"

using namespace std;

int main(int argc, char* argv[]) {
  if (argc < 5) {
    cerr << "Uso: " << argv[0]
         << " <instancia> <max_drones> <K_iteraciones> <T_horizonte>\n";
    return 1;
  }

  try {
    const string instance_path = argv[1];
    const int max_drones = stoi(argv[2]);
    const int iterations = stoi(argv[3]);
    const int horizon_T = stoi(argv[4]);

    Instance inst = LoadInstanceFromFile(instance_path);

    auto start = chrono::high_resolution_clock::now();
    const unsigned seed = static_cast<unsigned>(
        chrono::high_resolution_clock::now().time_since_epoch().count());
    Solution initial = BuildRandomInitialSolution(inst, max_drones, horizon_T, seed);
    Solution current =
        HillClimbingBestImprovement(inst, move(initial), iterations);

    auto end = chrono::high_resolution_clock::now();
    const chrono::duration<double> elapsed = end - start;

    auto eval = current.Evaluate();
    const int active_drones = count_if(
        current.drones.begin(), current.drones.end(),
        [](const DroneRoute &d) { return d.active; });
    cout << "Urgencia acumulada: " << eval.urgency_component << "\n";
    cout << "Ventana de operación T: " << horizon_T << "\n";
    cout << "Drones utilizados: " << active_drones << "\n";
    cout << "Tiempo de ejecución: " << elapsed.count() << "s\n";
    cout << "Rutas:\n" << current.Summary(eval);

  } catch (const exception &ex) {
    cerr << "Error: " << ex.what() << "\n";
    return 1;
  }
  return 0;
}
