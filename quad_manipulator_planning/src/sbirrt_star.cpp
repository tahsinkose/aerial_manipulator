#include <quad_manipulator_planning/sbirrt_star.h>

#include <algorithm>
#include <limits>
#include <memory>
#include <random>

namespace quad_manipulator_planning {

namespace {

// A configuration of the whole team, one point per robot.
using Joint = std::vector<Point>;
using JointPath = std::vector<Joint>;

// A node of the forward-growing tree T_f.
struct ForwardNode {
  Joint configuration;
  int parent;
  // Robots that collide when following the policy from this node (C_k).
  std::vector<bool> collision_set;
  // The joint path this node lies on and its index there. The next configuration on it is the policy phi(q_k).
  std::shared_ptr<const JointPath> policy;
  size_t index;
};

// Combines paths of each robot into a joint path. Robots that arrive early wait at their goal.
JointPath to_joint(const std::vector<Polyline> &paths) {
  size_t length = 0;
  for (const Polyline &path : paths) {
    length = std::max(length, path.size());
  }
  JointPath joint(length, Joint(paths.size()));
  for (size_t k = 0; k < length; ++k) {
    for (size_t i = 0; i < paths.size(); ++i) {
      joint[k][i] = paths[i][std::min(k, paths[i].size() - 1)];
    }
  }
  return joint;
}

// The path of one robot along a joint path from the given index, without repeated points.
Polyline robot_path(const JointPath &joint, size_t robot, size_t from = 0) {
  Polyline path;
  for (size_t k = from; k < joint.size(); ++k) {
    append(path, {joint[k][robot]});
  }
  return path;
}

Polyline to_polyline(const std::vector<BiRRTStar::State> &states) {
  Polyline polyline;
  for (const auto &state : states) {
    append(polyline, {Point(state)});
  }
  return polyline;
}

double joint_distance(const Joint &a, const Joint &b) {
  double sum = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    sum += (a[i] - b[i]).squaredNorm();
  }
  return sum;
}

}  // namespace

SBiRRTStar::SBiRRTStar(const Params &params, const OrchardWorld &world) : params_(params), world_(world) {}

Polyline SBiRRTStar::occupied(const RobotTask &task, const Polyline &path) {
  Polyline full = task.before_start;
  append(full, path);
  append(full, task.after_goal);
  return full;
}

SBiRRTStar::Result SBiRRTStar::plan(const std::vector<RobotTask> &tasks, unsigned seed) const {
  Result result;
  const size_t n = tasks.size();
  std::mt19937 rng(seed);
  auto sample_point = [this](std::mt19937 &generator) {
    Point point;
    for (int axis = 0; axis < 3; ++axis) {
      point[axis] = std::uniform_real_distribution<double>(world_.lower()[axis], world_.upper()[axis])(generator);
    }
    return point;
  };
  const auto edge_check = [this](const BiRRTStar::State &a, const BiRRTStar::State &b) {
    return world_.is_free(Point(a), Point(b));
  };
  const auto sampler = [&sample_point](std::mt19937 &generator) { return BiRRTStar::State(sample_point(generator)); };
  const BiRRTStar single(params_.single, edge_check, sampler);

  // The space each robot uses before its start and after its goal must not overlap, since no plan can change it.
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      Polyline start_i = tasks[i].before_start;
      Polyline start_j = tasks[j].before_start;
      Polyline goal_i{tasks[i].goal};
      Polyline goal_j{tasks[j].goal};
      append(start_i, {tasks[i].start});
      append(start_j, {tasks[j].start});
      append(goal_i, tasks[i].after_goal);
      append(goal_j, tasks[j].after_goal);
      if (polyline_distance(start_i, start_j) < params_.separation ||
          polyline_distance(goal_i, goal_j) < params_.separation ||
          polyline_distance(start_i, goal_j) < params_.separation ||
          polyline_distance(goal_i, start_j) < params_.separation) {
        result.message = "Robots " + std::to_string(i) + " and " + std::to_string(j) +
                         " start or end closer than the separation";
        return result;
      }
    }
  }

  // Lines 17-20: each robot's own path, the policy tree T^i.
  for (size_t i = 0; i < n; ++i) {
    const Polyline path = to_polyline(single.plan(tasks[i].start, tasks[i].goal, rng));
    if (path.empty()) {
      result.message = "Robot " + std::to_string(i) + " has no path to its goal";
      return result;
    }
    result.individual_paths.push_back(path);
  }
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      if (polyline_distance(occupied(tasks[i], result.individual_paths[i]),
                            occupied(tasks[j], result.individual_paths[j])) < params_.separation) {
        result.initial_conflicts.emplace_back(i, j);
      }
    }
  }

  // Lines 21-22: the forward-growing tree, starting at the joint start.
  Joint goal(n);
  for (size_t i = 0; i < n; ++i) {
    goal[i] = tasks[i].goal;
  }
  std::vector<ForwardNode> tree;
  tree.push_back({to_joint(result.individual_paths)[0], -1, std::vector<bool>(n, false),
                  std::make_shared<const JointPath>(to_joint(result.individual_paths)), 0});

  // Algorithm 1: adds the collision set of a node to its ancestors until one already contains it.
  auto backpropagate = [&tree](int index) {
    for (int child = index, parent = tree[index].parent; parent >= 0; child = parent, parent = tree[parent].parent) {
      bool grew = false;
      for (size_t i = 0; i < tree[child].collision_set.size(); ++i) {
        if (tree[child].collision_set[i] && !tree[parent].collision_set[i]) {
          tree[parent].collision_set[i] = true;
          grew = true;
        }
      }
      if (!grew) {
        return;
      }
    }
  };

  int reached = -1;
  for (int iteration = 0; iteration < params_.max_iterations && reached < 0; ++iteration) {
    result.iterations = iteration + 1;
    // Lines 25-26: a random joint sample and its nearest node.
    Joint sample(n);
    for (size_t i = 0; i < n; ++i) {
      sample[i] = sample_point(rng);
    }
    int nearest = 0;
    double nearest_distance = std::numeric_limits<double>::infinity();
    for (size_t k = 0; k < tree.size(); ++k) {
      const double distance = joint_distance(tree[k].configuration, sample);
      if (distance < nearest_distance) {
        nearest = static_cast<int>(k);
        nearest_distance = distance;
      }
    }
    const ForwardNode node = tree[nearest];
    const int set_size = static_cast<int>(std::count(node.collision_set.begin(), node.collision_set.end(), true));
    result.largest_collision_set = std::max(result.largest_collision_set, set_size);

    // The path of each robot from its start through the tree to this node, including the space it uses before the
    // start (sigma_sk).
    std::vector<Polyline> to_node(n);
    {
      std::vector<int> branch;
      for (int k = nearest; k >= 0; k = tree[k].parent) {
        branch.push_back(k);
      }
      for (size_t i = 0; i < n; ++i) {
        to_node[i] = tasks[i].before_start;
        for (auto k = branch.rbegin(); k != branch.rend(); ++k) {
          append(to_node[i], {tree[*k].configuration[i]});
        }
      }
    }

    // Lines 27-39: robots in the collision set are replanned through their part of the sample (pass-by planning),
    // in a coupled way: one at a time in a random order, each keeping clear of the parts of the other robots' paths
    // that are fixed and of the robots already replanned. The others follow their policy.
    std::vector<size_t> order;
    for (size_t i = 0; i < n; ++i) {
      if (node.collision_set[i]) {
        order.push_back(i);
      }
    }
    std::shuffle(order.begin(), order.end(), rng);
    std::vector<Polyline> to_goal(n);
    std::vector<bool> replanned(n, false);
    for (size_t i = 0; i < n; ++i) {
      if (!node.collision_set[i]) {
        to_goal[i] = robot_path(*node.policy, i, node.index);
      }
    }
    bool planned = true;
    for (const size_t i : order) {
      std::vector<Polyline> keep_clear;
      for (const size_t j : order) {
        if (j == i) {
          continue;
        }
        if (replanned[j]) {
          Polyline path = to_node[j];
          append(path, to_goal[j]);
          append(path, tasks[j].after_goal);
          keep_clear.push_back(path);
        } else {
          keep_clear.push_back(to_node[j]);
          keep_clear.push_back(Polyline{tasks[j].goal});
          append(keep_clear.back(), tasks[j].after_goal);
        }
      }
      const auto clear_check = [this, &keep_clear](const BiRRTStar::State &a, const BiRRTStar::State &b) {
        if (!world_.is_free(Point(a), Point(b))) {
          return false;
        }
        for (const Polyline &other : keep_clear) {
          if (segment_polyline_distance(Point(a), Point(b), other) < params_.separation) {
            return false;
          }
        }
        return true;
      };
      // Pass through a free configuration, as RRTs sample free space.
      constexpr int kSampleAttempts = 100;
      for (int attempt = 0; attempt < kSampleAttempts && !clear_check(sample[i], sample[i]); ++attempt) {
        sample[i] = sample_point(rng);
      }
      const BiRRTStar expanded(params_.expanded, clear_check, sampler);
      const Polyline first = to_polyline(expanded.plan(node.configuration[i], sample[i], rng));
      const Polyline second = first.empty() ? Polyline() : to_polyline(expanded.plan(sample[i], goal[i], rng));
      if (second.empty()) {
        planned = false;
        break;
      }
      to_goal[i] = first;
      append(to_goal[i], second);
      replanned[i] = true;
    }
    if (!planned) {
      continue;
    }
    const auto plan_from_node = std::make_shared<const JointPath>(to_joint(to_goal));

    // Line 40: the full paths, from the joint start through the tree to this node and on to the goal.
    std::vector<Polyline> full(n);
    for (size_t i = 0; i < n; ++i) {
      full[i] = to_node[i];
      append(full[i], to_goal[i]);
      append(full[i], tasks[i].after_goal);
    }

    // Lines 41-44: robots whose full paths collide join the collision set, which is propagated to the ancestors.
    for (size_t i = 0; i < n; ++i) {
      for (size_t j = i + 1; j < n; ++j) {
        if (polyline_distance(full[i], full[j]) < params_.separation) {
          tree[nearest].collision_set[i] = true;
          tree[nearest].collision_set[j] = true;
        }
      }
    }
    backpropagate(nearest);

    // Lines 45-49: add the new plan's nodes while their edges keep clear of the other robots' full paths.
    int parent = nearest;
    for (size_t k = 1; k < plan_from_node->size(); ++k) {
      const Joint &from = (*plan_from_node)[k - 1];
      const Joint &to = (*plan_from_node)[k];
      bool clear = true;
      for (size_t i = 0; i < n && clear; ++i) {
        for (size_t j = 0; j < n && clear; ++j) {
          clear = i == j || segment_polyline_distance(from[i], to[i], full[j]) >= params_.separation;
        }
      }
      if (!clear) {
        break;
      }
      tree.push_back({to, parent, std::vector<bool>(n, false), plan_from_node, k});
      parent = static_cast<int>(tree.size()) - 1;
      if (k + 1 == plan_from_node->size()) {
        reached = parent;
      }
    }
  }
  result.tree_size = static_cast<int>(tree.size());
  if (reached < 0) {
    result.message = "No collision-free plan for the team within " + std::to_string(params_.max_iterations) +
                     " iterations";
    return result;
  }

  // The paths through the tree to the joint goal.
  result.paths.assign(n, Polyline());
  std::vector<int> branch;
  for (int k = reached; k >= 0; k = tree[k].parent) {
    branch.push_back(k);
  }
  for (size_t i = 0; i < n; ++i) {
    for (auto k = branch.rbegin(); k != branch.rend(); ++k) {
      append(result.paths[i], {tree[*k].configuration[i]});
    }
  }

  // Shorten the paths by skipping waypoints where that stays clear of obstacles and of the other robots (the
  // heuristic of BiRRT* with heuristic, applied to the team).
  std::uniform_int_distribution<size_t> pick_robot(0, n - 1);
  for (int attempt = 0; attempt < params_.shortcut_attempts * static_cast<int>(n); ++attempt) {
    const size_t i = pick_robot(rng);
    Polyline &path = result.paths[i];
    if (path.size() < 3) {
      continue;
    }
    std::uniform_int_distribution<size_t> pick(0, path.size() - 1);
    size_t a = pick(rng);
    size_t b = pick(rng);
    if (a > b) {
      std::swap(a, b);
    }
    if (b < a + 2 || !world_.is_free(path[a], path[b])) {
      continue;
    }
    bool clear = true;
    for (size_t j = 0; j < n && clear; ++j) {
      clear = j == i || segment_polyline_distance(path[a], path[b], occupied(tasks[j], result.paths[j])) >=
                            params_.separation;
    }
    if (clear) {
      path.erase(path.begin() + a + 1, path.begin() + b);
    }
  }
  result.success = true;
  return result;
}

}  // namespace quad_manipulator_planning
