#include <cstddef>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

#include "tiger_vslam/stereo.h"
#include "tiger_vslam/stereo_input.h"

int main(int argc, char* argv[]) {
  if (argc != 7) {
    std::cerr << "Usage: minimal_stereo CALIBRATION LEFT RIGHT FPS OUTPUT "
                 "VOCABULARY\n";
    return 2;
  }

  try {
    const std::string fps_text = argv[4];
    std::size_t parsed = 0;
    const double fps = std::stod(fps_text, &parsed);
    if (parsed != fps_text.size())
      throw std::invalid_argument("FPS must be a number");

    const auto calibration = keyframe::LoadStereoCalibration(argv[1]);
    const keyframe::StereoFolderInput input{argv[2], argv[3], {}, fps};
    const auto sequence = keyframe::OpenStereoFolders(input, calibration);

    keyframe::StereoConfig config;
    config.image_mode = sequence.imageMode();
    config.loop_vocabulary = argv[6];
    config.stereo_temporal_cycle = true;

    keyframe::PipelineHooks hooks;
    hooks.tracking = [](const keyframe::TrackingResult& result) {
      if (result.pose_valid && result.frame.id % 20 == 0) {
        const auto center = result.frame.pose.Center();
        std::cout << "frame=" << result.frame.id
                  << " timestamp_ns=" << result.frame.timestamp
                  << " left_camera_xyz_m=" << center.transpose() << std::endl;
      }
    };

    keyframe::RunStereo(sequence, argv[5], config, hooks);
  } catch (const std::exception& error) {
    std::cerr << "minimal_stereo: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
