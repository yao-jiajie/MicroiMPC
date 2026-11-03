#include "hpipm_initialization_variants.h"
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <numeric>

#include "hpipm_replay_json.h"

using namespace microi_mpc;
using Json = nlohmann::json;
int main(int argc, char** argv)
{
    try
    {
        if (argc != 3) throw std::runtime_error("usage: hpipm_replay request.json output.json");
        Json request;
        std::ifstream(argv[1]) >> request;
        std::ifstream input(request.at("dataset").get<std::string>(), std::ios::binary);
        const auto data = Json::from_msgpack(input);
        if (data.at("schema") != "microimpc-hpipm-replay-v1") throw std::runtime_error("unknown replay schema");
        Json results = Json::array();
        const auto variants = request.at("variants").get<std::vector<std::string>>();
        if (variants.empty() || variants.front() != "baseline")
            throw std::runtime_error("baseline must be the first replay variant");
        for (const auto& record : data.at("cases"))
        {
            std::vector<mpc::HpipmReplayProblem> problems;
            for (const auto& j : record.at("problems")) problems.push_back(experiment::replayProblem(j));
            std::vector<Result<mpc::MpcOutput>> baseline;
            for (int repeat = 0; repeat < request.value("repeats", 3); ++repeat)
                for (std::size_t order = 0; order < variants.size(); ++order)
                {
                    const auto& label = variants[repeat % 2 ? variants.size() - order - 1 : order];
                    const bool initialization = label.rfind("init_", 0) == 0;
                    const auto variant = initialization ? std::string("lqr") : label;
                    auto config = problems.at(0).config;
                    const auto settings = initialization ? experiment::initializationVariant(label)
                                                         : std::pair<double, int>{0, -1};
                    config.hpipm_mu0 = settings.first;
                    config.hpipm_split_step = settings.second;
                    config.hpipm_dual_warm_start = variant == "dual" || variant == "hot" || variant == "combined";
                    config.hpipm_hot_start = variant == "hot" || variant == "combined";
                    config.hpipm_state_scaling = variant == "scaled" || variant == "combined";
                    config.hpipm_reachable_screening = variant == "reachable" || variant == "combined" ||
                                                       variant == "working" || variant == "optimal" ||
                                                       variant == "working_optimal" || variant == "reference" || variant == "lqr";
                    config.hpipm_constraint_generation = variant == "working" || variant == "working_optimal" ||
                                                         variant == "reference" || variant == "lqr";
                    config.hpipm_reference_row_hint = variant == "reference";
                    config.hpipm_lqr_row_hint = variant == "lqr";
                    config.hpipm_optimality_screening = variant == "optimal" || variant == "working_optimal";
                    config.hpipm_constraint_margin_m = request.value("constraint_margin_m", .005);
                    config.hpipm_constraint_max_refinements = request.value("constraint_max_refinements", 1);
                    if (variant != "baseline" && variant != "dual" && variant != "hot" && variant != "scaled" &&
                        variant != "reachable" && variant != "combined" && variant != "working" &&
                        variant != "optimal" && variant != "working_optimal" && variant != "reference" && variant != "lqr")
                        throw std::runtime_error("unknown variant");
                    auto valid = mpc::HpipmSolver::validate(config, problems.front().cbf);
                    if (!valid)
                    {
                        results.push_back({{"variant", label}, {"unsupported", valid.message}});
                        continue;
                    }
                    mpc::HpipmSolver solver(config, problems.front().limits, problems.front().cbf);
                    Json trace = Json::array();
                    for (std::size_t i = 0; i < problems.size(); ++i)
                    {
                        const auto& p = problems[i];
                        const auto before = mpc::hpipmDiagnostics();
                        const auto begin = std::chrono::steady_clock::now();
                        auto result = solver.replay(p);
                        const auto elapsed =
                            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
                        const auto after = mpc::hpipmDiagnostics();
                        double jerk_difference = 0, state_difference = 0, objective_difference = 0;
                        if (variant == "baseline" && repeat == 0) baseline.push_back(result);
                        if (baseline.size() > i && result && baseline[i])
                        {
                            const auto& b = baseline[i].value;
                            objective_difference = result.value.objective_value - b.objective_value;
                            for (int k = 0; k < config.horizon; ++k)
                                for (std::size_t j = 0; j < p.limits.dof; ++j)
                                {
                                    jerk_difference = std::max(
                                        jerk_difference,
                                        std::abs(result.value.predicted_jerks[k][j] - b.predicted_jerks[k][j]));
                                    state_difference = std::max(
                                        state_difference,
                                        std::abs(result.value.predicted_knots[k][j] - b.predicted_knots[k][j]));
                                }
                        }
                        trace.push_back(
                            {{"problem", i},
                             {"success", result.ok()},
                             {"error", result.message},
                             {"elapsed_ms", elapsed},
                             {"assembly_ms", after.assembly_ms - before.assembly_ms},
                             {"ipm_ms", after.ipm_ms - before.ipm_ms},
                             {"iterations", result.value.solver_iterations},
                             {"rows", after.row_slots},
                             {"warm_level", after.warm_start_level},
                             {"removed", after.reachable_rows_removed - before.reachable_rows_removed},
                             {"ipm_calls", after.ipm_calls - before.ipm_calls},
                             {"refinements", after.constraint_refinements - before.constraint_refinements},
                             {"full_fallbacks", after.constraint_full_fallbacks - before.constraint_full_fallbacks},
                             {"optimality_removed", after.optimality_rows_removed - before.optimality_rows_removed},
                             {"optimality_seeds", after.optimality_feasible_seeds - before.optimality_feasible_seeds},
                             {"scan_ms", after.constraint_scan_ms - before.constraint_scan_ms},
                             {"selection_ms", after.constraint_selection_ms - before.constraint_selection_ms},
                             {"objective", result.value.objective_value},
                             {"max_box_violation", result.value.max_box_violation},
                             {"objective_delta", objective_difference},
                             {"q_delta", state_difference},
                             {"jerk_delta", jerk_difference},
                             {"first_jerk", result.value.next_jerk}});
                    }
                    results.push_back({{"case", record.at("name")},
                                       {"horizon", config.horizon},
                                       {"variant", label},
                                       {"repeat", repeat},
                                       {"trace", trace}});
                    std::ofstream(argv[2])
                        << Json{{"hot_start_supported", mpc::hpipmSupportsHotStart()}, {"runs", results}}.dump(2)
                        << '\n';
                    std::cout << record.at("name") << " N=" << config.horizon << ' ' << label << " repeat=" << repeat
                              << '\n'
                              << std::flush;
                }
        }
        // The final variant can be unsupported on the old dependency. Flush
        // after the loop too, so that rejection is included in the report.
        std::ofstream(argv[2]) << Json{{"hot_start_supported", mpc::hpipmSupportsHotStart()}, {"runs", results}}.dump(2)
                               << '\n';
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
