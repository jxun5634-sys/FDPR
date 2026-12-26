// Native HSA reproduction with explicitly documented industrial adapters.
#include "hsa_routes.hpp"
#include <iostream>
#include <iomanip>
#include <sstream>

int main(int argc, char** argv) {
    using namespace hsa;
    const auto started = unified_combo::start();
    auto elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count(); };
    try {
        if (argc < 3) {
            std::cerr << "usage: hsa_zhang_2018 orders.csv distances.csv [--seconds 30] [--seed 42] "
                         "[--iterations N] [--packing-m 100] [--temperature 0.5] [--cooling 0.93] "
                         "[--initial-alpha 1000] [--initial-beta 1000] [--legacy-split] [--fixed-orientation]\n";
            return 2;
        }
        double seconds = 30, temperature = .5, cooling = .93, alpha = 1000, beta = 1000;
        std::uint64_t iterations = 0; unsigned int seed = 42; int M = 100;
        bool fixed = true, rotate = true;
        for (int i = 3; i < argc; ++i) {
            std::string option = argv[i];
            if (option == "--legacy-split") fixed = false;
            else if (option == "--fixed-orientation") rotate = false;
            else {
                if (++i == argc) throw std::runtime_error("missing option value");
                std::string value = argv[i];
                if (option == "--seconds") seconds = number(value);
                else if (option == "--seed") seed = unsigned(std::stoul(value));
                else if (option == "--iterations") iterations = std::stoull(value);
                else if (option == "--packing-m") M = std::stoi(value);
                else if (option == "--temperature") temperature = number(value);
                else if (option == "--cooling") cooling = number(value);
                else if (option == "--initial-alpha") alpha = number(value);
                else if (option == "--initial-beta") beta = number(value);
                else throw std::runtime_error("unknown argument: " + option);
            }
        }
        if (seconds <= 0) throw std::runtime_error("seconds must be positive");
        Stop stop = [&] { return elapsed() >= seconds; };
        if(!fixed||!rotate) throw std::runtime_error("requires fixed orders and rotation");
        auto data = load_industrial(argv[1],argv[2],fixed,stop);
        std::mt19937 rng(seed);
        RouteSearch routes(data,rng,PackingParameters(temperature,cooling,M),stop,rotate);
        SwarmParameters parameters(data.orders.size());
        if (iterations) parameters.iterations = iterations;
        std::cout << std::setprecision(17);
        std::cout << "{\"event\":\"configuration\",\"algorithm\":\"HSA\",\"customers\":" << data.orders.size()
                  << ",\"seed\":" << seed << ",\"seconds\":" << seconds << ",\"population\":20,\"introduced\":6,\"limit\":"
                  << parameters.limit << ",\"iterations\":" << parameters.iterations << ",\"packing\":\"FDPR_COMBO\""
                  << ",\"initial_alpha\":" << alpha << ",\"initial_beta\":" << beta
                  << ",\"fixed_input\":" << (fixed?"true":"false") << ",\"rotation\":" << (rotate?"true":"false") << "}\n" << std::flush;
        SwarmOperations<Routes> operations;
        operations.stop = stop;
        operations.feasible_initial = [&] { return routes.feasible_initial(); };
        operations.random_solution = [&] { return routes.random_solution(); };
        operations.neighbor = [&](const Routes& s) { return routes.neighbor(s); };
        std::size_t evaluated = 0, evaluated_feasible = 0;
        operations.evaluate = [&](const Routes& s) {
            auto result = routes.evaluate(s);
            if (result) { ++evaluated; evaluated_feasible += result->feasible; }
            return result;
        };
        operations.similarity = RouteSearch::similarity;
        operations.penalty_changed = [&](const Penalties& p) { routes.penalties = p; };
        std::optional<double> observed_best;
        operations.incumbent = [&](const FoodSource<Routes>& source) {
            observed_best = source.evaluation.cost;
            std::ostringstream out; out << std::setprecision(17);
            out << "{\"event\":\"incumbent\",\"phase\":\"hsa_native\",\"customers\":" << data.orders.size()
                << ",\"cost\":" << source.evaluation.cost << ",\"routes\":[";
            bool first_route = true;
            for (const auto& r : source.solution) {
                if(!r.layout->complete)throw std::logic_error("uncertified incumbent");
                if (!first_route) out << ',';
                first_route = false;
                out << "{\"vehicle_index\":" << r.vehicle << ",\"customers\":[";
                for (std::size_t i = 0; i < r.customers.size(); ++i) { if (i) out << ','; out << r.customers[i]; }
                out << "],\"rectangles\":[";
                for (std::size_t i = 0; i < r.layout->placements.size(); ++i) {
                    if (i) out << ',';
                    const auto& p = r.layout->placements[i];
                    out << '[' << p.x << ',' << p.y << ',' << p.width << ',' << p.length << ']';
                }
                out << "]}";
            }
            out << "],\"seconds\":" << elapsed() << '}';
            if (!stop()) std::cout << out.str() << '\n' << std::flush;
        };
        double last_progress_seconds = -5.0;
        operations.progress = [&](std::uint64_t completed, std::size_t initialized) {
            const double now = elapsed();
            if (now - last_progress_seconds < 5.0) return;
            last_progress_seconds = now;
            std::cout << "{\"event\":\"progress\",\"completed_iterations\":" << completed
                      << ",\"target_iterations\":" << parameters.iterations
                      << ",\"initialized_sources\":" << initialized
                      << ",\"population\":" << parameters.population
                      << ",\"best_cost\":";
            if (observed_best) std::cout << *observed_best;
            else std::cout << "null";
            std::cout << ",\"seconds\":" << now << "}\n" << std::flush;
        };
        operations.diagnostics = [&](std::uint64_t completed, const std::vector<FoodSource<Routes>>& population,
                                     const Penalties& p) {
            if (!(completed <= 2 || completed == 5 || completed == 10 || completed == 20 || completed % 50 == 0)) return;
            std::size_t feasible_population = 0;
            double best_fitness = std::numeric_limits<double>::infinity();
            const FoodSource<Routes>* best_penalized = nullptr;
            for (const auto& source : population) {
                feasible_population += source.evaluation.feasible;
                const double fitness = p.fitness(source.evaluation);
                if (fitness < best_fitness) { best_fitness = fitness; best_penalized = &source; }
            }
            std::cout << "{\"event\":\"diagnostic\",\"completed_iterations\":" << completed
                      << ",\"evaluated\":" << evaluated << ",\"evaluated_feasible\":" << evaluated_feasible
                      << ",\"population_feasible\":" << feasible_population
                      << ",\"population\":" << population.size()
                      << ",\"penalty_area\":" << p.area << ",\"penalty_capacity\":" << p.capacity
                      << ",\"best_fitness\":" << best_fitness;
            if (best_penalized)
                std::cout << ",\"best_fitness_cost\":" << best_penalized->evaluation.cost
                          << ",\"best_fitness_area_violation\":" << best_penalized->evaluation.area_violation
                          << ",\"best_fitness_capacity_violation\":" << best_penalized->evaluation.capacity_violation;
            std::cout << ",\"best_feasible_cost\":";
            if (observed_best) std::cout << *observed_best;
            else std::cout << "null";
            std::cout << ",\"packing_calls\":" << routes.packing_calls
                      << ",\"cache_hits\":" << routes.cache.hits
                      << ",\"cache_resets\":" << routes.cache.resets
                      << ",\"seconds\":" << elapsed() << "}\n" << std::flush;
        };
        auto result = run_swarm(parameters,Penalties(alpha,beta),operations,rng);
        std::cout << "{\"event\":\"summary\",\"completed_iterations\":" << result.completed_iterations
                  << ",\"interrupted\":" << (result.interrupted?"true":"false") << ",\"packing_calls\":" << routes.packing_calls
                  << ",\"constructions\":" << routes.constructions << ",\"cache_hits\":" << routes.cache.hits
                  << ",\"cache_resets\":" << routes.cache.resets << ",\"seconds\":" << elapsed()
                  << ",\"has_feasible\":" << (result.best_feasible?"true":"false") << "}\n";
        return result.best_feasible ? 0 : 4;
    } catch (const std::exception& error) {
        std::cerr << "HSA error: " << error.what() << '\n'; return 3;
    }
}
