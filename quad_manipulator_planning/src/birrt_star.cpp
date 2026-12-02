#include <quad_manipulator_planning/birrt_star.h>

#include <algorithm>
#include <limits>
#include <numeric>
#include <utility>

namespace quad_manipulator_planning {

namespace {

using State = BiRRTStar::State;

struct Node {
  State state;
  int parent;
  // Path length from the root.
  double cost;
  std::vector<int> children;
};

class Tree {
 public:
  explicit Tree(const State &root) { nodes_.push_back({root, -1, 0.0, {}}); }

  const Node &node(int index) const { return nodes_[index]; }
  int size() const { return static_cast<int>(nodes_.size()); }

  int add(const State &state, int parent) {
    const double cost = nodes_[parent].cost + (state - nodes_[parent].state).norm();
    nodes_.push_back({state, parent, cost, {}});
    nodes_[parent].children.push_back(size() - 1);
    return size() - 1;
  }

  // Makes parent the parent of index and updates the costs of index and its descendants.
  void reparent(int index, int parent) {
    auto &siblings = nodes_[nodes_[index].parent].children;
    siblings.erase(std::find(siblings.begin(), siblings.end(), index));
    nodes_[index].parent = parent;
    nodes_[parent].children.push_back(index);
    std::vector<int> stack{index};
    while (!stack.empty()) {
      const int current = stack.back();
      stack.pop_back();
      const Node &up = nodes_[nodes_[current].parent];
      nodes_[current].cost = up.cost + (nodes_[current].state - up.state).norm();
      stack.insert(stack.end(), nodes_[current].children.begin(), nodes_[current].children.end());
    }
  }

  // Indices of the k nodes nearest to the state, nearest first.
  std::vector<int> nearest(const State &state, int k) const {
    std::vector<std::pair<double, int>> distances(nodes_.size());
    for (int i = 0; i < size(); ++i) {
      distances[i] = {(nodes_[i].state - state).squaredNorm(), i};
    }
    k = std::min(k, size());
    std::partial_sort(distances.begin(), distances.begin() + k, distances.end());
    std::vector<int> indices(k);
    for (int i = 0; i < k; ++i) {
      indices[i] = distances[i].second;
    }
    return indices;
  }

  // States from the root to the node.
  std::vector<State> branch(int index) const {
    std::vector<State> states;
    for (int i = index; i >= 0; i = nodes_[i].parent) {
      states.push_back(nodes_[i].state);
    }
    std::reverse(states.begin(), states.end());
    return states;
  }

 private:
  std::vector<Node> nodes_;
};

}  // namespace

BiRRTStar::BiRRTStar(const Params &params, EdgeCheck edge_check, Sampler sampler)
    : params_(params), edge_check_(std::move(edge_check)), sampler_(std::move(sampler)) {}

std::vector<BiRRTStar::State> BiRRTStar::plan(const State &start, const State &goal, std::mt19937 &rng) const {
  if (!edge_check_(start, start) || !edge_check_(goal, goal)) {
    return {};
  }
  // A straight line is the shortest path.
  if (edge_check_(start, goal)) {
    return {start, goal};
  }
  Tree trees[2] = {Tree(start), Tree(goal)};
  // Connections found between the trees, as node indices in the start tree and the goal tree.
  std::vector<std::pair<int, int>> connections;
  std::uniform_real_distribution<double> unit(0.0, 1.0);

  for (int sample = 0; sample < params_.max_samples; ++sample) {
    const int a = sample % 2;
    Tree &tree = trees[a];
    const Tree &other = trees[1 - a];
    const State target = unit(rng) < params_.goal_bias ? other.node(0).state : sampler_(rng);
    const int nearest = tree.nearest(target, 1)[0];
    State state = target;
    const State delta = target - tree.node(nearest).state;
    const double distance = delta.norm();
    if (distance < 1e-9) {
      continue;
    }
    if (distance > params_.step) {
      state = tree.node(nearest).state + delta * (params_.step / distance);
    }
    if (!edge_check_(tree.node(nearest).state, state)) {
      continue;
    }
    // Choose the parent that gives the cheapest path among the nearest neighbours.
    const std::vector<int> neighbours = tree.nearest(state, params_.rewire_count);
    int parent = nearest;
    double best_cost = tree.node(nearest).cost + (state - tree.node(nearest).state).norm();
    for (const int neighbour : neighbours) {
      const double cost = tree.node(neighbour).cost + (state - tree.node(neighbour).state).norm();
      if (cost < best_cost && edge_check_(tree.node(neighbour).state, state)) {
        parent = neighbour;
        best_cost = cost;
      }
    }
    const int added = tree.add(state, parent);
    // Rewire the neighbours through the new node where that is cheaper.
    for (const int neighbour : neighbours) {
      if (neighbour == parent) {
        continue;
      }
      const double cost = best_cost + (tree.node(neighbour).state - state).norm();
      if (cost < tree.node(neighbour).cost && edge_check_(state, tree.node(neighbour).state)) {
        tree.reparent(neighbour, added);
      }
    }
    // Try to connect to the other tree through the cheapest reachable neighbour.
    std::vector<int> candidates = other.nearest(state, params_.rewire_count);
    std::sort(candidates.begin(), candidates.end(), [&](int i, int j) {
      return other.node(i).cost + (other.node(i).state - state).norm() <
             other.node(j).cost + (other.node(j).state - state).norm();
    });
    for (const int candidate : candidates) {
      if (edge_check_(state, other.node(candidate).state)) {
        connections.push_back(a == 0 ? std::make_pair(added, candidate) : std::make_pair(candidate, added));
        break;
      }
    }
  }
  if (connections.empty()) {
    return {};
  }
  // Rewiring may have lowered costs since a connection was found, so compare them now.
  double best = std::numeric_limits<double>::infinity();
  std::pair<int, int> best_connection;
  for (const auto &[from_start, from_goal] : connections) {
    const double cost = trees[0].node(from_start).cost + trees[1].node(from_goal).cost +
                        (trees[0].node(from_start).state - trees[1].node(from_goal).state).norm();
    if (cost < best) {
      best = cost;
      best_connection = {from_start, from_goal};
    }
  }
  std::vector<State> path = trees[0].branch(best_connection.first);
  std::vector<State> to_goal = trees[1].branch(best_connection.second);
  path.insert(path.end(), to_goal.rbegin(), to_goal.rend());
  return path;
}

}  // namespace quad_manipulator_planning
