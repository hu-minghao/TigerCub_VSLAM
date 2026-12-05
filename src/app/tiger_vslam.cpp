#include <iostream>
#include <stdexcept>
#include <string>

#include "tiger_vslam/euroc.h"

#ifdef VSLAM_WITH_LEGACY
#include "tiger_vslam/legacy.h"

void validate_config(const Config& config) {
  if (config.local_ba_window < 2 || config.local_ba_window > 20)
    throw std::runtime_error("local BA window must be from 2 to 20");
  if (config.local_ba_iterations < 1 || config.local_ba_iterations > 100)
    throw std::runtime_error("local BA iterations must be from 1 to 100");
  if (!(config.keyframe_tracking_ratio > 0 &&
        config.keyframe_tracking_ratio <= 1))
    throw std::runtime_error("keyframe tracking ratio must be in (0, 1]");
  if (config.keyframe_translation < 0 || config.keyframe_rotation_deg < 0 ||
      config.keyframe_parallax_deg < 0 || config.max_keyframe_gap < 1)
    throw std::runtime_error(
        "keyframe thresholds must be non-negative and max gap must be "
        "positive");
}

#endif

int main(int argc, char** argv) {
  try {
    for (int i = 1; i < argc; ++i)
      if (const std::string arg = argv[i];
          arg == "--euroc-dir" || arg == "--left-dir" || arg == "--right-dir" ||
          arg == "--calibration")
        return keyframe::RunEuroc(argc, argv);
#ifndef VSLAM_WITH_LEGACY
    if (argc == 2 && std::string(argv[1]) == "--help")
      return keyframe::RunEuroc(argc, argv);
    throw std::invalid_argument(
        "Expected --euroc-dir or stereo folder options. See --help.");
#else
    fs::path input = "data/01_simulation",
             output = "results/extras/tiger_vslam";
    Config config;
    bool no_gui = false, ros_mode = false, euroc_mh01 = false;
    std::string image_topic = "/camera/image_raw",
                camera_info_topic = "/camera/camera_info";
    fs::path camera_calibration_path;
    int paths = 0, frame_stride = 1;
    for (int i = 1; i < argc; ++i) {
      const std::string argument = argv[i];
      if (argument == "--no-gui")
        no_gui = true;
      else if (argument == "--ros")
        ros_mode = true;
      else if (argument == "--euroc-mh01" || argument == "--euroc")
        euroc_mh01 = true;
      else if (argument == "--output" && i + 1 < argc)
        output = argv[++i];
      else if (argument == "--image-topic" && i + 1 < argc)
        image_topic = argv[++i];
      else if (argument == "--camera-info-topic" && i + 1 < argc)
        camera_info_topic = argv[++i];
      else if (argument == "--camera-calibration" && i + 1 < argc)
        camera_calibration_path = argv[++i];
      else if (argument == "--frame-stride" && i + 1 < argc)
        frame_stride = std::stoi(argv[++i]);
      else if (argument == "--local-ba-window" && i + 1 < argc)
        config.local_ba_window = std::stoi(argv[++i]);
      else if (argument == "--local-ba-iterations" && i + 1 < argc)
        config.local_ba_iterations = std::stoi(argv[++i]);
      else if (argument == "--keyframe-translation" && i + 1 < argc)
        config.keyframe_translation = std::stod(argv[++i]);
      else if (argument == "--keyframe-rotation" && i + 1 < argc)
        config.keyframe_rotation_deg = std::stod(argv[++i]);
      else if (argument == "--keyframe-parallax" && i + 1 < argc)
        config.keyframe_parallax_deg = std::stod(argv[++i]);
      else if (argument == "--keyframe-tracking-ratio" && i + 1 < argc)
        config.keyframe_tracking_ratio = std::stod(argv[++i]);
      else if (argument == "--max-keyframe-gap" && i + 1 < argc)
        config.max_keyframe_gap = std::stoi(argv[++i]);
      else if (argument == "--help") {
        std::cout << "TigerVSLAM\nUsage:\n  tiger_vslam [simulation_dir] "
                     "[output_dir] [--no-gui] [keyframe/local-BA options]\n"
                  << "  tiger_vslam --ros --output DIR "
                     "[--image-topic TOPIC] [--camera-info-topic TOPIC]\n"
                  << "  tiger_vslam --ros --euroc-mh01 "
                     "[--frame-stride N] [--no-gui]\n"
                  << "  tiger_vslam --euroc-dir MAV0_DIR "
                     "--output DIR [--gui [--autoplay] | --no-gui]\n"
                  << "  tiger_vslam --calibration FILE --left-dir DIR "
                     "--right-dir DIR "
                     "(--timestamps CSV | --fps FPS) [--gui | --no-gui]\n"
                  << "EuRoC offline stereo: --features N --keyframe-gap N "
                     "--ba-window N --ba-iterations N --global-iterations N "
                     "--no-ba --max-frames N --pose-every N\n"
                  << "ROS calibration: --camera-calibration sensor.yaml "
                     "(pinhole + radial-tangential)\n"
                  << "Options: --local-ba-window N --local-ba-iterations N "
                     "--keyframe-translation D "
                     "--keyframe-rotation DEG --keyframe-parallax DEG "
                     "--keyframe-tracking-ratio R --max-keyframe-gap N\n";
        return 0;
      } else if (argument.find(":=") != std::string::npos)
        continue;  // ROS remapping.
      else if (argument.rfind("--", 0) == 0)
        throw std::runtime_error("Unknown option: " + argument);
      else if (paths++ == 0)
        input = argument;
      else if (paths == 2)
        output = argument;
      else
        throw std::runtime_error("Too many paths");
    }
    validate_config(config);
    if (frame_stride < 1)
      throw std::runtime_error("frame stride must be positive");
    CameraCalibration calibration;
    if (euroc_mh01) {
      calibration = fs::exists(camera_calibration_path)
                        ? load_camera_calibration(camera_calibration_path)
                        : euroc_mh01_cam0_calibration();
      if (image_topic == "/camera/image_raw") image_topic = "/cam0/image_raw";
      camera_info_topic.clear();
    } else if (!camera_calibration_path.empty())
      calibration = load_camera_calibration(camera_calibration_path);
    KeyframeVslam slam(output, config);
    if (ros_mode) {
      return run_ros_mode(argc, argv, slam, image_topic, camera_info_topic,
                          calibration, frame_stride, no_gui);
    }
    const auto frames = load_offline_frames(input);
    if (!no_gui)
      show_offline_viewer(slam, frames);
    else {
      for (const auto& frame : frames) {
        const auto result = slam.process(frame);
        std::cout << "Frame " << frame.id << ": " << result.record.status
                  << ", inliers " << result.record.inliers << ", new "
                  << result.record.new_points << ", map "
                  << result.record.map_size << '\n';
      }
      std::cout << "Finished " << slam.records().size() << " frames, "
                << slam.keyframes().size() << " keyframes and "
                << slam.map_points().size() << " map points; output "
                << fs::absolute(output) << '\n';
    }
#endif
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << '\n';
    return 1;
  }
}
