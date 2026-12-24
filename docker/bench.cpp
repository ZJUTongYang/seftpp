// Runs one cell of Table I of arXiv 2308.15931 with the authors' planner (replication harness, not part of the paper's code).
// The upstream main.cpp is included so that its own planner_wrapper() is used; its main() is renamed and not called.
// The case definitions are those of main.cpp.
#define main upstream_main
#include "main.cpp"
#undef main

#include <cstdio>

int main(int argc, char** argv)
{
	if (argc != 6)
	{
		std::cerr << "usage: bench MAP CASE(1-3) PRIMITIVE_LENGTH RESOLUTION PATH_OUT.csv" << std::endl;
		return 2;
	}
	const int case_num = std::atoi(argv[2]);
	Map the_map(argv[1]);
	the_map.primitive_path_length_ = std::atof(argv[3]);
	the_map.validity_checking_resolution_ = std::atof(argv[4]);
	the_map.robot_radius_ = 3;
	the_map.max_cable_length = 80;
	the_map.ran_base_point = {80.5, 44.5};
	the_map.ran_start_pose = {88.5, 9.5};
	the_map.ran_goal_pose = {41.5, 71.5};

	std::vector<std::pair<double, double> > footprint;
	switch (case_num)
	{
	case 1: footprint = { {-1, 0}, {-2, -1}, {2, -1}, {2, 1}, {-2, 1} }; break;
	case 2: footprint = { {0, 0}, {1, -1}, {2, -1}, {2, 1}, {-2, 1}, {-2, -1}, {-1, -1} }; break;
	case 3: footprint = { {0, 0}, {0.5, 1}, {-2, 1}, {-2, -1}, {2, -1}, {2, 1} }; break;
	default: return 2;
	}

	// As in main.cpp: admissible interval with a 0.05 margin, and the footprint sampled three times per edge
	the_map.phi_1 = normalize_angle_positive(atan2(footprint.back().second - footprint[0].second,
		footprint.back().first - footprint[0].first)) + 0.05;
	the_map.phi_2 = normalize_angle_positive(atan2(footprint[1].second - footprint[0].second,
		footprint[1].first - footprint[0].first)) - 0.05;
	const int subdivision = 3;
	for (size_t i = 0; i + 1 < footprint.size(); ++i)
	{
		for (int j = 0; j < subdivision; ++j)
		{
			the_map.footprint_.emplace_back(
				footprint[i].first + 1.0 * j / subdivision * (footprint[i + 1].first - footprint[i].first),
				footprint[i].second + 1.0 * j / subdivision * (footprint[i + 1].second - footprint[i].second));
		}
	}
	the_map.init_footprint();

	double run_time = -1, nodes = -1;
	std::vector<Conf> path = planner_wrapper(&the_map, run_time, nodes);

	std::ofstream out(argv[5]);
	out.precision(12);
	for (const Conf& c : path)
	{
		out << c.x << "," << c.y << "," << c.theta << "," << c.phi << "," << c.s.first << "," << c.s.second << ",";
		for (double v : c.obs_vertices) out << v << " ";
		out << ",";
		for (size_t i = 0; i < c.mid_poses_x.size(); ++i)
			out << c.mid_poses_x[i] << " " << c.mid_poses_y[i] << " " << c.mid_poses_theta[i] << " ";
		out << "\n";
	}
	out.close();
	std::printf("BENCH found=%d time=%.4f nodes=%.0f dense=%d sparse=%d all=%d length=%.6f phi1=%.6f phi2=%.6f\n",
		path.empty() ? 0 : 1, run_time, nodes, the_map.dense_checking_num_, the_map.sparse_checking_num_,
		the_map.all_checking_num_, path.empty() ? -1.0 : pathLength(path), the_map.phi_1, the_map.phi_2);
	return 0;
}
