#pragma once

#include <Eigen/Core>
#include <functional>
#include <random>
#include <vector>

namespace quad_manipulator_planning {

/* Bidirectional RRT*: grows one tree from the start and one from the goal, alternating between them. Each new node
 * is connected to the cheapest of its nearest neighbours and then used to rewire them, as in RRT*. The best
 * connection between the trees found within the sample budget is returned, so the path keeps improving after the
 * first connection. The state space can have any dimension. */
class BiRRTStar {
 public:
  using State = Eigen::VectorXd;
  // True if moving in a straight line between the states is allowed.
  using EdgeCheck = std::function<bool(const State &, const State &)>;
  // Returns a random state.
  using Sampler = std::function<State(std::mt19937 &)>;

  struct Params {
    // Number of samples, shared by both trees.
    int max_samples = 1500;
    // Largest distance between a new node and its nearest neighbour (delta t).
    double step = 0.6;
    // Number of nearest neighbours considered as parents, for rewiring and for connecting the trees.
    int rewire_count = 6;
    // Probability of sampling the root of the other tree instead of a random state.
    double goal_bias = 0.05;
  };

  BiRRTStar(const Params &params, EdgeCheck edge_check, Sampler sampler);

  // Returns the states from start to goal, or nothing if no path was found.
  std::vector<State> plan(const State &start, const State &goal, std::mt19937 &rng) const;

 private:
  Params params_;
  EdgeCheck edge_check_;
  Sampler sampler_;
};

}  // namespace quad_manipulator_planning
