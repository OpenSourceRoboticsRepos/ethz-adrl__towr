// Headless replication demo for TOWR (Winkler et al., RA-L 2018).
// Solves a set of phase-based trajectory optimization problems (one-legged
// hopper, biped, HyQ and ANYmal quadrupeds; flat ground, block, stairs, gap,
// slope) with IPOPT, optionally optimizing the gait/step durations (as in the
// paper), and checks each solution:
//   * IPOPT returned Solve_Succeeded / Solved_To_Acceptable_Level
//   * max constraint violation of the final solution < 1e-3
//   * final base x,y reaches the goal (within 1 cm; z is left free by towr)
//   * every foot is above terrain whenever it is in contact (within 2 cm)
// Prints one line per scenario and "[demo] RESULT: PASS|FAIL".
#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>

#include <towr/nlp_formulation.h>
#include <towr/terrain/height_map.h>
#include <towr/initialization/gait_generator.h>
#include <ifopt/ipopt_solver.h>

using namespace towr;

struct Scenario {
  std::string name;
  RobotModel::Robot robot;
  HeightMap::TerrainID terrain;
  GaitGenerator::Combos gait;
  double T;          // total duration [s]
  double goal_x;     // goal base x [m]
  bool optimize_timings;
};

static bool RunScenario(const Scenario& s, double& wall, int& iters, int& status)
{
  NlpFormulation f;
  f.terrain_ = HeightMap::MakeTerrain(s.terrain);
  f.model_   = RobotModel(s.robot);

  // same initial state as towr_ros_app.cc
  auto nominal = f.model_.kinematic_model_->GetNominalStanceInBase();
  f.initial_ee_W_ = nominal;
  for (auto& p : f.initial_ee_W_) p.z() = 0.0;
  f.initial_base_.lin.at(kPos).z() = -nominal.front().z();

  // goal: base at nominal height above the terrain at goal_x
  f.final_base_.lin.at(kPos) << s.goal_x, 0.0,
      -nominal.front().z() + f.terrain_->GetHeight(s.goal_x, 0.0);

  int n_ee = f.model_.kinematic_model_->GetNumberOfEndeffectors();
  auto gait_gen = GaitGenerator::MakeGaitGenerator(n_ee);
  gait_gen->SetCombo(s.gait);
  for (int ee = 0; ee < n_ee; ++ee) {
    f.params_.ee_phase_durations_.push_back(gait_gen->GetPhaseDurations(s.T, ee));
    f.params_.ee_in_contact_at_start_.push_back(gait_gen->IsInContactAtStart(ee));
  }
  if (s.optimize_timings) f.params_.OptimizePhaseDurations();

  ifopt::Problem nlp;
  SplineHolder sol;
  for (auto c : f.GetVariableSets(sol)) nlp.AddVariableSet(c);
  for (auto c : f.GetConstraints(sol))  nlp.AddConstraintSet(c);
  for (auto c : f.GetCosts())           nlp.AddCostSet(c);

  auto solver = std::make_shared<ifopt::IpoptSolver>();
  solver->SetOption("linear_solver", "mumps");
  solver->SetOption("jacobian_approximation", "exact");
  solver->SetOption("max_cpu_time", 60.0);
  solver->SetOption("max_iter", 3000);
  solver->SetOption("print_level", 0);
  solver->Solve(nlp);
  status = solver->GetReturnStatus();
  wall = solver->GetTotalWallclockTime();
  iters = nlp.GetIterationCount();

  // constraint violation at final solution
  Eigen::VectorXd x = nlp.GetVariableValues();
  Eigen::VectorXd g = nlp.EvaluateConstraints(x.data());
  auto b = nlp.GetBoundsOnConstraints();
  double viol = 0.0;
  for (int i = 0; i < g.size(); ++i) {
    viol = std::max(viol, b.at(i).lower_ - g(i));
    viol = std::max(viol, g(i) - b.at(i).upper_);
  }

  double Ttot = sol.base_linear_->GetTotalTime();
  Eigen::Vector3d pend = sol.base_linear_->GetPoint(Ttot).p();
  // towr constrains only final base x,y (bounds_final_lin_pos_ = {X,Y}); z is free
  double goal_err = (pend - f.final_base_.lin.at(kPos)).head<2>().norm();

  // feet on terrain during contact
  double max_pen = 0.0, max_lift = 0.0;
  int n_steps = 0;
  for (int ee = 0; ee < n_ee; ++ee) {
    int switches = 0;
    bool prev = sol.phase_durations_.at(ee)->IsContactPhase(0.0);
    for (double t = 0.0; t <= Ttot + 1e-6; t += 0.01) {
      bool c = sol.phase_durations_.at(ee)->IsContactPhase(t);
      if (c != prev) { ++switches; prev = c; }
      if (!c) continue;
      Eigen::Vector3d p = sol.ee_motion_.at(ee)->GetPoint(t).p();
      double h = f.terrain_->GetHeight(p.x(), p.y());
      max_pen  = std::max(max_pen,  h - p.z());
      max_lift = std::max(max_lift, p.z() - h);
    }
    n_steps += switches;
  }

  bool ok = (status == 0 || status == 1) && viol < 1e-3 && goal_err < 0.01
            && max_pen < 0.02 && max_lift < 0.02;

  // final phase durations of first foot
  std::string durs;
  auto pd = sol.phase_durations_.at(0)->GetPhaseDurations();
  for (double d : pd) { char buf[16]; snprintf(buf, sizeof buf, "%.2f ", d); durs += buf; }

  printf("[demo] %-28s robot=%-7s ee=%d vars=%4d cons=%5d | ipopt_status=%d iters=%3d time=%6.3fs "
         "| max_viol=%.1e goal_xy_err=%.3fm base_end=(%.2f,%.2f,%.2f) contact_err=%.3fm switches=%d "
         "| ee0 phases[s]: %s| %s\n",
         s.name.c_str(), robot_names.at(s.robot).c_str(), n_ee,
         nlp.GetNumberOfOptimizationVariables(), nlp.GetNumberOfConstraints(),
         status, iters, wall, viol, goal_err, pend.x(), pend.y(), pend.z(),
         std::max(max_pen, max_lift), n_steps, durs.c_str(), ok ? "OK" : "FAILED");
  fflush(stdout);
  return ok;
}

int main()
{
  std::vector<Scenario> scen = {
    {"monoped_hop_flat",          RobotModel::Monoped, HeightMap::FlatID,   GaitGenerator::C0, 2.4, 1.0, false},
    {"monoped_hop_flat_optT",     RobotModel::Monoped, HeightMap::FlatID,   GaitGenerator::C0, 2.4, 1.0, true},
    {"biped_walk_flat",           RobotModel::Biped,   HeightMap::FlatID,   GaitGenerator::C0, 2.4, 1.0, false},
    {"biped_walk_flat_optT",      RobotModel::Biped,   HeightMap::FlatID,   GaitGenerator::C0, 2.4, 1.0, true},
    {"hyq_walk_flat",             RobotModel::Hyq,     HeightMap::FlatID,   GaitGenerator::C0, 2.4, 1.0, false},
    {"hyq_trot_flat_optT",        RobotModel::Hyq,     HeightMap::FlatID,   GaitGenerator::C1, 2.4, 1.0, true},
    {"anymal_walk_flat",          RobotModel::Anymal,  HeightMap::FlatID,   GaitGenerator::C0, 2.4, 1.0, false},
    {"hyq_block_C0",              RobotModel::Hyq,     HeightMap::BlockID,  GaitGenerator::C0, 2.4, 1.5, false},
    {"hyq_stairs_C0",             RobotModel::Hyq,     HeightMap::StairsID, GaitGenerator::C0, 3.0, 2.0, false},
    {"hyq_gap_C0_optT",           RobotModel::Hyq,     HeightMap::GapID,    GaitGenerator::C0, 2.4, 2.0, true},
    {"biped_slope_C0",            RobotModel::Biped,   HeightMap::SlopeID,  GaitGenerator::C0, 3.0, 2.0, false},
  };

  int passed = 0;
  for (const auto& s : scen) {
    double wall; int iters, status;
    if (RunScenario(s, wall, iters, status)) ++passed;
  }
  printf("[demo] %d/%zu scenarios solved and verified\n", passed, scen.size());
  bool pass = passed == (int)scen.size();
  printf("[demo] RESULT: %s\n", pass ? "PASS" : "FAIL");
  return pass ? 0 : 1;
}
