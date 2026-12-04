#ifndef VSLAM_EXTRAS_STEREO_DIRECT_H_
#define VSLAM_EXTRAS_STEREO_DIRECT_H_
#include "extras/vslam_keyframe_localization/euroc.h"
namespace keyframe {
// Joint keyframe poses, host inverse depths and per-frame affine brightness.
// Stereo geometric observations retain metric scale. Ordinary frames are
// subsequently re-estimated against the updated map by the pipeline.
class PhotometricBundle {
 public:
  explicit PhotometricBundle(Camera camera) : camera_(camera) {}
  bool Optimize(std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
                const std::vector<int>& keyframes,
                const std::function<StereoImages(int)>& read, int iterations,
                const std::function<void()>& checkpoint = {}) const;

 private:
  Camera camera_;
};
}  // namespace keyframe
#endif
