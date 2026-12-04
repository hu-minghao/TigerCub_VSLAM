#include <iostream>
#include <stdexcept>
#include <string>

#include "01_parallax_observation_characteristics/01_scene.h"

using namespace parallax_observation;

int main(int argc, char** argv) {
  try {
    fs::path output = "data/01_simulation";
    bool no_gui = false;
    bool with_pair = false;
    int point_count = kDefaultPointCount;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--no-gui")
        no_gui = true;
      else if (arg == "--with-pair")
        with_pair = true;
      else if (arg == "--point-count") {
        if (i + 1 >= argc)
          throw std::invalid_argument("--point-count needs a value");
        const std::string value = argv[++i];
        size_t parsed = 0;
        point_count = std::stoi(value, &parsed);
        if (parsed != value.size())
          throw std::invalid_argument("--point-count needs an integer");
        validate_point_count(point_count);
      } else if (arg == "--help") {
        std::cout
            << "Usage: 01_parallax_observation_characteristics [output_dir] "
               "[--point-count N] [--no-gui] [--with-pair]\n"
               "Point count: [1,10000]; default: 100.\n";
        return 0;
      } else if (arg.rfind("--", 0) == 0)
        throw std::runtime_error("Unknown option: " + arg);
      else
        output = arg;
    }
    fs::create_directories(output);
    const Intrinsics k;
    std::vector<Pose> poses = initial_poses();
    std::vector<Camera> cameras;
    std::vector<Frame> frames;
    for (const auto& pose : poses) cameras.push_back(make_camera(pose));
    auto points = generate_points(point_count, cameras, k);
    for (int i = 0; i < 5; ++i)
      frames.push_back(render_frame(i, cameras[i], points, k));
    const Pose initial_relative{.5, 0, 0, 0, 0, 0};
    int pair_source = -1;
    if (with_pair) {
      pair_source = 0;
      cameras.push_back(make_paired_camera(cameras[0], initial_relative));
      frames.push_back(render_frame(5, cameras[5], points, k));
    }
    write_all(output, points, cameras, frames, pair_source, initial_relative);
    for (size_t i = 0; i < frames.size(); ++i) {
      std::cout << "Camera " << i << ": " << frames[i].features.size() << "/"
                << points.size() << " points visible\n";
    }
    std::cout << "Saved PNG images and TXT coordinates to "
              << fs::absolute(output) << std::endl;
    const std::vector<Pose> initial_poses = poses;
    if (!no_gui)
      show_pangolin(output, k, points, initial_poses, poses, cameras, frames,
                    pair_source, initial_relative);
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
  }
}
