#include "extras/vslam_keyframe_localization/legacy.h"

cv::Mat render_status(const KeyframeVslam& slam) {
  cv::Mat canvas(600, 900, CV_8UC3, cv::Scalar(29, 33, 42));
  std::vector<std::string> lines = {"KEYFRAME VSLAM PIPELINE", ""};
  if (slam.records().empty()) {
    lines.push_back(
        "Next_frame: buffer first image, then initialize from two views.");
  } else {
    const auto& result = slam.last_result();
    lines.push_back("Frame " + std::to_string(result.record.frame_id) + " | " +
                    result.record.status);
    lines.push_back(result.record.keyframe
                        ? "Type: KEYFRAME (mapping + local BA)"
                        : "Type: NORMAL (PnP tracking only)");
    lines.push_back("Map points: " + std::to_string(slam.map_points().size()) +
                    " | keyframes: " + std::to_string(slam.keyframes().size()));
    lines.push_back("PnP inliers: " + std::to_string(result.record.inliers) +
                    " | RMSE: " + std::to_string(result.record.pnp_rmse) +
                    " px");
    lines.push_back("");
    lines.insert(lines.end(), result.stages.begin(), result.stages.end());
  }
  lines.push_back("");
  lines.push_back("Yellow cameras: keyframes retained for mapping");
  lines.push_back("Blue cameras: normal tracking frames");
  lines.push_back("Local_BA_window controls continuously optimized keyframes");
  int y = 38;
  for (const auto& line : lines) {
    cv::putText(canvas, line, {24, y}, cv::FONT_HERSHEY_SIMPLEX,
                line.rfind("KEYFRAME", 0) == 0 ? .78 : .52,
                line.rfind("KEYFRAME", 0) == 0 ? cv::Scalar(60, 220, 255)
                                               : cv::Scalar(225, 228, 235),
                line.rfind("KEYFRAME", 0) == 0 ? 2 : 1, cv::LINE_AA);
    y += line.empty() ? 16 : 31;
    if (y > canvas.rows - 15) break;
  }
  return canvas;
}

void gl_vertex(const Vec3& point) {
  glVertex3d(point.x(), point.y(), point.z());
}
void draw_camera(const Pose& pose, const std::array<float, 3>& color,
                 double size) {
  const Vec3 origin = center(pose);
  const Mat3 rwc = pose.R.transpose();
  const std::array<Vec3, 4> corners = {
      origin + rwc * Vec3(-.7 * size, -.52 * size, size),
      origin + rwc * Vec3(.7 * size, -.52 * size, size),
      origin + rwc * Vec3(.7 * size, .52 * size, size),
      origin + rwc * Vec3(-.7 * size, .52 * size, size)};
  glColor3f(color[0], color[1], color[2]);
  glBegin(GL_LINES);
  for (size_t i = 0; i < 4; ++i) {
    gl_vertex(origin);
    gl_vertex(corners[i]);
    gl_vertex(corners[i]);
    gl_vertex(corners[(i + 1) % 4]);
  }
  glEnd();
}

void draw_vslam_scene(const KeyframeVslam& slam) {
  glPointSize(4);
  glColor3f(1, .72f, .15f);
  glBegin(GL_POINTS);
  for (const auto& point : slam.map_points()) gl_vertex(point.xyz);
  glEnd();
  glLineWidth(2);
  glColor3f(.45f, .55f, .8f);
  glBegin(GL_LINE_STRIP);
  for (const auto& record : slam.records())
    if (record.pose_valid) gl_vertex(center(record.pose));
  glEnd();
  for (const auto& record : slam.records())
    if (record.pose_valid)
      draw_camera(record.pose,
                  record.keyframe ? std::array<float, 3>{1, .75f, .15f}
                                  : std::array<float, 3>{.25f, .65f, 1},
                  record.keyframe ? .22 : .13);
}

void show_offline_viewer(KeyframeVslam& slam,
                         const std::vector<FrameData>& frames) {
  pangolin::CreateWindowAndBind(
      "Keyframe VSLAM | initialization, PnP, mapping and local BA", 1600, 950);
  glEnable(GL_DEPTH_TEST);
  glClearColor(.04f, .05f, .08f, 1);
  auto& panel = pangolin::CreatePanel("ui").SetBounds(
      0, 1, 0, pangolin::Attach::Pix(250));
  (void)panel;
  pangolin::Var<bool> next("ui.Next_frame", false, false);
  pangolin::Var<bool> run_all("ui.Run_all", false, false);
  pangolin::Var<bool> reset("ui.Reset", false, false);
  pangolin::Var<int> ba_window("ui.Local_BA_window",
                               slam.config().local_ba_window, 2, 10);
  pangolin::Var<double> translation(
      "ui.Keyframe_translation", slam.config().keyframe_translation, .1, 5.0);
  pangolin::Var<double> rotation("ui.Keyframe_rotation_deg",
                                 slam.config().keyframe_rotation_deg, 1.0,
                                 45.0);
  pangolin::Var<double> parallax("ui.Keyframe_parallax_deg",
                                 slam.config().keyframe_parallax_deg, .1, 10.0);
  pangolin::Var<double> tracking_ratio("ui.Keyframe_tracking_ratio",
                                       slam.config().keyframe_tracking_ratio,
                                       .1, .95);
  pangolin::Var<int> max_gap("ui.Max_keyframe_gap",
                             slam.config().max_keyframe_gap, 1, 20);
  pangolin::OpenGlRenderState view(
      pangolin::ProjectionMatrix(900, 600, 650, 650, 450, 300, .05, 500),
      pangolin::ModelViewLookAt(8, -8, -8, 0, 0, 5, 0, -1, 0));
  auto& scene = pangolin::Display("kf_scene")
                    .SetBounds(.34, 1, 0, .62)
                    .SetHandler(new pangolin::Handler3D(view));
  auto& status_view =
      pangolin::Display("kf_status").SetBounds(.5, 1, .63, 1).SetAspect(1.5);
  auto& image_view = pangolin::Display("kf_image")
                         .SetBounds(0, .48, .63, 1)
                         .SetAspect(4.0 / 3.0);
  auto& content = pangolin::Display("kf_content")
                      .SetBounds(0, 1, pangolin::Attach::Pix(258), 1)
                      .AddDisplay(scene)
                      .AddDisplay(status_view)
                      .AddDisplay(image_view);
  (void)content;
  pangolin::GlTexture image_texture(640, 480, GL_RGB, false, 0, GL_RGB,
                                    GL_UNSIGNED_BYTE);
  pangolin::GlTexture status_texture(900, 600, GL_RGB, false, 0, GL_RGB,
                                     GL_UNSIGNED_BYTE);
  size_t next_frame = 0;
  cv::Mat shown_image = frames.front().image.clone();
  auto upload = [&]() {
    cv::Mat image = shown_image.empty()
                        ? cv::Mat(480, 640, CV_8UC3, cv::Scalar(20, 20, 20))
                        : shown_image;
    cv::Mat resized, rgb;
    cv::resize(image, resized, {640, 480});
    cv::cvtColor(resized, rgb, cv::COLOR_BGR2RGB);
    image_texture.Upload(rgb.data, GL_RGB, GL_UNSIGNED_BYTE);
    cv::Mat status = render_status(slam);
    cv::cvtColor(status, rgb, cv::COLOR_BGR2RGB);
    status_texture.Upload(rgb.data, GL_RGB, GL_UNSIGNED_BYTE);
  };
  auto process_one = [&]() {
    if (next_frame >= frames.size()) return;
    slam.config().local_ba_window = ba_window.Get();
    slam.config().keyframe_translation = translation.Get();
    slam.config().keyframe_rotation_deg = rotation.Get();
    slam.config().keyframe_parallax_deg = parallax.Get();
    slam.config().keyframe_tracking_ratio = tracking_ratio.Get();
    slam.config().max_keyframe_gap = max_gap.Get();
    shown_image = slam.process(frames[next_frame++]).debug_image;
    upload();
  };
  upload();
  while (!pangolin::ShouldQuit()) {
    if (pangolin::Pushed(next)) process_one();
    if (pangolin::Pushed(run_all))
      while (next_frame < frames.size()) process_one();
    if (pangolin::Pushed(reset)) {
      slam.reset();
      next_frame = 0;
      shown_image = frames.front().image.clone();
      upload();
    }
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    scene.ActivateScissorAndClear(view);
    draw_vslam_scene(slam);
    glDisable(GL_DEPTH_TEST);
    image_view.ActivateScissorAndClear();
    glColor3f(1, 1, 1);
    image_texture.RenderToViewportFlipY();
    status_view.ActivateScissorAndClear();
    glColor3f(1, 1, 1);
    status_texture.RenderToViewportFlipY();
    pangolin::FinishFrame();
  }
}
