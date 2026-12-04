#ifndef VSLAM_EXTRAS_RUNTIME_WINDOW_H_
#define VSLAM_EXTRAS_RUNTIME_WINDOW_H_
#include <QElapsedTimer>
#include <QWidget>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "extras/vslam_keyframe_localization/runtime_controller.h"
#include "extras/vslam_keyframe_localization/runtime_resources.h"
class QLabel;
class QProgressBar;
class QPushButton;
namespace keyframe {
struct MapSaveState;
struct RuntimeSnapshot;
class FeatureView;
class TrajectoryView;
class MetricPlot;
class MetricBar;
class LoopView;
class LoopMatchView;
class RuntimeWindow : public QWidget {
 public:
  explicit RuntimeWindow(RuntimeController& controller);
  ~RuntimeWindow() override;
  void Refresh();

 private:
  RuntimeController& controller_;
  FeatureView *features_, *stereo_;
  TrajectoryView* trajectory_;
  MetricPlot *translation_, *times_, *ate_;
  MetricBar *speed_bar_, *displacement_bar_, *rotation_bar_;
  LoopView* loop_view_;
  LoopMatchView* loop_match_view_;
  QLabel *status_, *accuracy_, *statistics_, *performance_, *phase_;
  QLabel *pose_, *orientation_, *motion_, *localization_, *tracking_;
  QLabel *frame_, *map_counts_, *resources_;
  QLabel *translation_rmse_, *final_loop_comparison_;
  QLabel *pose_support_, *pose_residuals_, *backend_tasks_, *backend_wait_;
  ProcessResourceSampler resource_sampler_;
  QProgressBar* progress_;
  QPushButton *run_, *pause_, *step_, *save_poses_, *save_map_;
  QLabel* save_status_;
  std::string save_directory_;
  std::shared_ptr<MapSaveState> save_state_;
  std::thread save_thread_;
  void UpdateSaveState();
  void UpdateDiagnostics(const RuntimeSnapshot* snapshot);
  bool ChooseSaveDirectory();
  void SavePosesCloud();
  void SaveDescriptorMap();
  std::shared_ptr<const RuntimeSnapshot> displayed_;
  QElapsedTimer render_clock_;
  int renders_ = 0;
  double render_fps_ = 0;
};
int RunStereoWindow(int argc, char** argv, const std::filesystem::path& dataset,
                    const std::filesystem::path& output,
                    const StereoConfig& config);
}  // namespace keyframe
#endif
