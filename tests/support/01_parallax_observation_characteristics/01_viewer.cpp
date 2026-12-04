#include <pangolin/pangolin.h>

#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <utility>

#include "01_parallax_observation_characteristics/01_scene.h"

namespace parallax_observation {
void gl_line(const Vec3& a, const Vec3& b) {
  glVertex3d(a.x(), a.y(), a.z());
  glVertex3d(b.x(), b.y(), b.z());
}
void draw_scene(const std::vector<Vec3>& points,
                const std::vector<Camera>& cameras, int selected,
                int pair_source, const std::vector<CommonFeature>& common,
                bool show_common, bool show_rays, int chosen_point) {
  glLineWidth(2);
  glBegin(GL_LINES);
  glColor3f(1, .25f, .25f);
  gl_line({0, 0, 0}, {1, 0, 0});
  glColor3f(.25f, 1, .35f);
  gl_line({0, 0, 0}, {0, 1, 0});
  glColor3f(.35f, .55f, 1);
  gl_line({0, 0, 0}, {0, 0, 1});
  glEnd();
  glPointSize(5);
  glBegin(GL_POINTS);
  for (const auto& p : points) {
    const double t = (p.z() - 4) / 5;
    glColor3d(.2 + .8 * t, .4, 1 - .7 * t);
    glVertex3d(p.x(), p.y(), p.z());
  }
  glEnd();
  const std::array<std::array<float, 3>, 6> colors = {{{1, .8f, .2f},
                                                       {.2f, .9f, .9f},
                                                       {.9f, .4f, 1},
                                                       {.6f, 1, .3f},
                                                       {1, .5f, .3f},
                                                       {1, 1, 1}}};
  for (size_t i = 0; i < cameras.size(); ++i) {
    const auto& c = cameras[i];
    constexpr double d = .55, hx = .35, hy = .26;
    const std::array<Vec3, 4> corners = {
        camera_to_world(c, {-hx, -hy, d}), camera_to_world(c, {hx, -hy, d}),
        camera_to_world(c, {hx, hy, d}), camera_to_world(c, {-hx, hy, d})};
    glLineWidth(static_cast<int>(i) == selected ? 4 : 2);
    glColor3f(colors[i][0], colors[i][1], colors[i][2]);
    glBegin(GL_LINES);
    for (size_t j = 0; j < 4; ++j) {
      gl_line(c.center, corners[j]);
      gl_line(corners[j], corners[(j + 1) % 4]);
    }
    glEnd();
    glPointSize(static_cast<int>(i) == selected ? 14 : 9);
    glBegin(GL_POINTS);
    glVertex3d(c.center.x(), c.center.y(), c.center.z());
    glEnd();
  }
  if (pair_source < 0) return;
  glLineWidth(2);
  glColor3f(.8f, .8f, .8f);
  glBegin(GL_LINES);
  gl_line(cameras[pair_source].center, cameras[5].center);
  glEnd();
  if (show_common) {
    glPointSize(8);
    glColor3f(0, 1, 1);
    glBegin(GL_POINTS);
    for (const auto& f : common) {
      const auto& p = points[f.point];
      glVertex3d(p.x(), p.y(), p.z());
    }
    glEnd();
  }
  if (show_rays) {
    const auto found = std::find_if(common.begin(), common.end(),
                                    [chosen_point](const CommonFeature& f) {
                                      return f.point == chosen_point;
                                    });
    if (found != common.end()) {
      const Vec3& p = points[chosen_point];
      glLineWidth(3);
      glBegin(GL_LINES);
      glColor3f(1, .85f, .1f);
      gl_line(cameras[pair_source].center, p);
      glColor3f(.1f, 1, 1);
      gl_line(cameras[5].center, p);
      glEnd();
      glPointSize(13);
      glColor3f(1, 1, 1);
      glBegin(GL_POINTS);
      glVertex3d(p.x(), p.y(), p.z());
      glEnd();
    }
  }
}
void upload_frame(pangolin::GlTexture& texture, const Frame& frame,
                  bool selected, bool paired_view, bool is_pair,
                  bool show_common, const std::vector<CommonFeature>& common,
                  int chosen_point) {
  cv::Mat marked;
  if (paired_view && show_common) {
    marked = cv::Mat(frame.image.size(), CV_8UC3, cv::Scalar(29, 24, 19));
    for (const auto& f : common) {
      const Observation& o = is_pair ? f.paired : f.reference;
      const cv::Point pixel(cvRound(o.u), cvRound(o.v));
      cv::circle(marked, pixel, 3, point_color(o.depth), cv::FILLED,
                 cv::LINE_AA);
      cv::circle(marked, pixel, 6, cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
    }
    cv::putText(marked, "COMMON: " + std::to_string(common.size()), {12, 28},
                cv::FONT_HERSHEY_SIMPLEX, .65, cv::Scalar(255, 255, 255), 2,
                cv::LINE_AA);
  } else
    marked = frame.marked.clone();
  if (paired_view) {
    const auto found = std::find_if(common.begin(), common.end(),
                                    [chosen_point](const CommonFeature& f) {
                                      return f.point == chosen_point;
                                    });
    if (found != common.end()) {
      const Observation& o = is_pair ? found->paired : found->reference;
      cv::circle(marked, {cvRound(o.u), cvRound(o.v)}, 11,
                 cv::Scalar(0, 90, 255), 2, cv::LINE_AA);
    }
  }
  if (selected) {
    cv::rectangle(marked, {1, 1}, {marked.cols - 2, marked.rows - 2},
                  cv::Scalar(0, 220, 255), 5);
    cv::putText(marked, "SELECTED", {marked.cols - 130, 28},
                cv::FONT_HERSHEY_SIMPLEX, .58, cv::Scalar(0, 220, 255), 2,
                cv::LINE_AA);
  }
  cv::Mat rgb;
  cv::cvtColor(marked, rgb, cv::COLOR_BGR2RGB);
  texture.Upload(rgb.data, GL_RGB, GL_UNSIGNED_BYTE);
}
void show_pangolin(const fs::path& output, const Intrinsics& k,
                   std::vector<Vec3>& points, const std::vector<Pose>& initial,
                   std::vector<Pose>& poses, std::vector<Camera>& cameras,
                   std::vector<Frame>& frames, int pair_source, Pose relative) {
  pangolin::CreateWindowAndBind("[01] Parallax Observation Characteristics",
                                1440, 900);
  glEnable(GL_DEPTH_TEST);
  glClearColor(.06f, .08f, .13f, 1);
  auto& panel = pangolin::CreatePanel("ui").SetBounds(
      0, 1, 0, pangolin::Attach::Pix(310));
  pangolin::Var<int> point_count(
      "ui.Point_count", static_cast<int>(points.size()), 1, kMaxPointCount);
  pangolin::Var<bool> regenerate("ui.Regenerate_points", false, false);
  pangolin::Var<int> generated_count("ui.Generated_points",
                                     static_cast<int>(points.size()),
                                     pangolin::META_FLAG_READONLY);
  std::vector<Camera> sampling_cameras;
  for (const auto& pose : initial)
    sampling_cameras.push_back(make_camera(pose));
  pangolin::Var<int> camera_index("ui.Camera_ID", 0, 0, 4);
  pangolin::Var<double> tx("ui.Tx_m", poses[0].tx, -2, 2);
  pangolin::Var<double> ty("ui.Ty_m", poses[0].ty, -2, 2);
  pangolin::Var<double> tz("ui.Tz_m", poses[0].tz, -1.5, 2);
  pangolin::Var<double> roll("ui.Roll_Z_deg", poses[0].roll, -45, 45);
  pangolin::Var<double> pitch("ui.Pitch_X_deg", poses[0].pitch, -45, 45);
  pangolin::Var<double> yaw("ui.Yaw_Y_deg", poses[0].yaw, -45, 45);
  pangolin::Var<bool> reset("ui.Reset_selected", false, false);
  pangolin::Var<double> pair_tx("ui.Pair_Tx_m", relative.tx, -3, 3);
  pangolin::Var<double> pair_ty("ui.Pair_Ty_m", relative.ty, -3, 3);
  pangolin::Var<double> pair_tz("ui.Pair_Tz_m", relative.tz, -3, 3);
  pangolin::Var<double> pair_roll("ui.Pair_Roll_Z_deg", relative.roll, -60, 60);
  pangolin::Var<double> pair_pitch("ui.Pair_Pitch_X_deg", relative.pitch, -60,
                                   60);
  pangolin::Var<double> pair_yaw("ui.Pair_Yaw_Y_deg", relative.yaw, -60, 60);
  pangolin::Var<bool> add_pair("ui.Add_or_rebind_pair", false, false);
  pangolin::Var<int> pair_parent("ui.Pair_source", pair_source,
                                 pangolin::META_FLAG_READONLY);
  pangolin::Var<bool> show_common("ui.Show_common", true, true);
  pangolin::Var<bool> show_rays("ui.Show_rays", true, true);
  pangolin::Var<int> point_id(
      "ui.Point_ID", std::min(50, static_cast<int>(points.size()) - 1), 0,
      std::max(1, static_cast<int>(points.size()) - 1));
  pangolin::Var<int> shared_count("ui.Shared_count", 0,
                                  pangolin::META_FLAG_READONLY);
  pangolin::Var<std::string> angle_status("ui.Triangulation_angle",
                                          std::string("Add a pair"),
                                          pangolin::META_FLAG_READONLY);
  pangolin::Var<bool> save_all("ui.Save_All_Current", false, false);
  pangolin::Var<std::string> save_status("ui.Save_status", std::string("Ready"),
                                         pangolin::META_FLAG_READONLY);
  pangolin::OpenGlRenderState view_state(
      pangolin::ProjectionMatrix(700, 1000, 700, 700, 350, 500, .1, 100),
      pangolin::ModelViewLookAt(9, -10, -9, 0, 0, 4.5, 0, -1, 0));
  pangolin::View& scene = pangolin::Display("scene")
                              .SetBounds(0, 1, 0, .47)
                              .SetHandler(new pangolin::Handler3D(view_state));
  auto& content = pangolin::Display("content")
                      .SetBounds(0, 1, pangolin::Attach::Pix(320), 1)
                      .AddDisplay(scene);
  std::vector<pangolin::View*> views;
  std::vector<pangolin::GlTexture> textures;
  textures.reserve(6);
  for (int i = 0; i < 6; ++i) {
    const double left = .49 + (i % 2) * .255;
    const double bottom = 1.0 - (i / 2 + 1) / 3.0;
    views.push_back(
        &pangolin::Display("image_" + std::to_string(i))
             .SetBounds(bottom, bottom + 1.0 / 3.0, left, left + .255)
             .SetAspect(4.0 / 3.0));
    content.AddDisplay(*views.back());
    textures.emplace_back(k.width, k.height, GL_RGB, false, 0, GL_RGB,
                          GL_UNSIGNED_BYTE);
  }
  cv::Mat placeholder(k.height, k.width, CV_8UC3, cv::Scalar(29, 24, 19));
  cv::putText(placeholder, "Add a paired camera", {135, 240},
              cv::FONT_HERSHEY_SIMPLEX, .75, cv::Scalar(230, 230, 230), 2,
              cv::LINE_AA);
  cv::Mat placeholder_rgb;
  cv::cvtColor(placeholder, placeholder_rgb, cv::COLOR_BGR2RGB);
  std::vector<CommonFeature> common =
      find_common(points, cameras, frames, pair_source);
  shared_count = static_cast<int>(common.size());
  int active = 0;
  auto upload_views = [&]() {
    for (int i = 0; i < 6; ++i) {
      if (i >= static_cast<int>(frames.size())) {
        textures[i].Upload(placeholder_rgb.data, GL_RGB, GL_UNSIGNED_BYTE);
      } else {
        const bool paired_view =
            pair_source >= 0 && (i == pair_source || i == 5);
        upload_frame(textures[i], frames[i], i == active, paired_view, i == 5,
                     show_common.Get(), common, point_id.Get());
      }
    }
  };
  upload_views();
  bool last_show_common = show_common.Get();
  int last_point = point_id.Get();
  while (!pangolin::ShouldQuit()) {
    bool scene_changed = false;
    bool points_changed = false;
    bool original_changed = false;
    bool pair_changed = false;
    bool display_changed = false;
    const int requested = std::max(0, std::min(4, camera_index.Get()));
    if (requested != active) {
      active = requested;
      const Pose& p = poses[active];
      tx = p.tx;
      ty = p.ty;
      tz = p.tz;
      roll = p.roll;
      pitch = p.pitch;
      yaw = p.yaw;
      display_changed = true;
    } else {
      if (pangolin::Pushed(reset)) {
        const Pose& p = initial[active];
        tx = p.tx;
        ty = p.ty;
        tz = p.tz;
        roll = p.roll;
        pitch = p.pitch;
        yaw = p.yaw;
      }
      const Pose edited = {tx.Get(),   ty.Get(),    tz.Get(),
                           roll.Get(), pitch.Get(), yaw.Get()};
      const Pose& old = poses[active];
      if (edited.tx != old.tx || edited.ty != old.ty || edited.tz != old.tz ||
          edited.roll != old.roll || edited.pitch != old.pitch ||
          edited.yaw != old.yaw) {
        poses[active] = edited;
        cameras[active] = make_camera(edited);
        frames[active] = render_frame(active, cameras[active], points, k);
        original_changed = true;
        scene_changed = true;
      }
    }
    const Pose edited_relative = {pair_tx.Get(),    pair_ty.Get(),
                                  pair_tz.Get(),    pair_roll.Get(),
                                  pair_pitch.Get(), pair_yaw.Get()};
    if (edited_relative.tx != relative.tx ||
        edited_relative.ty != relative.ty ||
        edited_relative.tz != relative.tz ||
        edited_relative.roll != relative.roll ||
        edited_relative.pitch != relative.pitch ||
        edited_relative.yaw != relative.yaw) {
      relative = edited_relative;
      if (pair_source >= 0) pair_changed = true;
    }
    if (pangolin::Pushed(add_pair)) {
      pair_source = active;
      pair_parent = active;
      pair_changed = true;
    }
    if (pair_source >= 0 &&
        (pair_changed || (original_changed && active == pair_source))) {
      const Camera paired = make_paired_camera(cameras[pair_source], relative);
      if (cameras.size() == 5)
        cameras.push_back(paired);
      else
        cameras[5] = paired;
      Frame rendered = render_frame(5, paired, points, k);
      if (frames.size() == 5)
        frames.push_back(std::move(rendered));
      else
        frames[5] = std::move(rendered);
      pair_changed = true;
      scene_changed = true;
    }
    if (pangolin::Pushed(regenerate)) {
      try {
        regenerate_points(point_count.Get(), sampling_cameras, k, cameras,
                          points, frames);
        generated_count = static_cast<int>(points.size());
        point_id.Meta().range[1] =
            std::max(1, static_cast<int>(points.size()) - 1);
        scene_changed = true;
        points_changed = true;
        save_status = std::string("Generated ") +
                      std::to_string(points.size()) + " points";
      } catch (const std::exception& error) {
        save_status = std::string("Generation failed - see terminal");
        std::cerr << "Generation failed: " << error.what() << '\n';
      }
    }
    // Keep the slider non-degenerate for a single point and clamp typed IDs.
    point_id =
        std::clamp(point_id.Get(), 0, static_cast<int>(points.size()) - 1);
    if (scene_changed) {
      common = find_common(points, cameras, frames, pair_source);
      shared_count = static_cast<int>(common.size());
      if (points_changed) {
        write_all(output, points, cameras, frames, pair_source, relative);
      } else {
        if (original_changed) write_camera(output, frames[active], active);
        if (pair_changed) write_camera(output, frames[5], 5);
        write_pose_and_observations(output, cameras, frames);
        if (pair_source >= 0)
          write_pair_results(output, pair_source, relative, common);
      }
      display_changed = true;
    }
    if (show_common.Get() != last_show_common || point_id.Get() != last_point) {
      last_show_common = show_common.Get();
      last_point = point_id.Get();
      display_changed = true;
    }
    if (display_changed) upload_views();
    if (pair_source < 0)
      angle_status = std::string("Add a pair");
    else {
      const auto found = std::find_if(
          common.begin(), common.end(),
          [&](const CommonFeature& f) { return f.point == point_id.Get(); });
      if (found == common.end())
        angle_status = std::string("Point not shared");
      else {
        std::ostringstream label;
        label << std::fixed << std::setprecision(3) << found->angle_deg
              << " deg";
        angle_status = label.str();
      }
    }
    if (pangolin::Pushed(save_all)) {
      try {
        write_all(output, points, cameras, frames, pair_source, relative);
        save_status =
            std::string("Saved ") + std::to_string(cameras.size()) + " cameras";
        std::cout
            << "Saved all camera poses, images, features and pair results to "
            << fs::absolute(output) << std::endl;
      } catch (const std::exception& e) {
        save_status = std::string("Save failed - see terminal");
        std::cerr << "Save failed: " << e.what() << '\n';
      }
    }
    const int panel_width =
        std::min(310, std::max(1, pangolin::DisplayBase().v.w / 3));
    panel.SetBounds(0, 1, 0, pangolin::Attach::Pix(panel_width));
    content.SetBounds(0, 1, pangolin::Attach::Pix(panel_width + 8), 1);
    glDisable(GL_SCISSOR_TEST);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    view_state.SetProjectionMatrix(pangolin::ProjectionMatrix(
        scene.v.w, scene.v.h, scene.v.h * .7, scene.v.h * .7, scene.v.w / 2.,
        scene.v.h / 2., .1, 100));
    scene.ActivateScissorAndClear(view_state);
    draw_scene(points, cameras, active, pair_source, common, show_common.Get(),
               show_rays.Get(), point_id.Get());
    glDisable(GL_DEPTH_TEST);
    for (size_t i = 0; i < views.size(); ++i) {
      views[i]->ActivateScissorAndClear();
      glColor3f(1, 1, 1);
      textures[i].RenderToViewportFlipY();
    }
    glDisable(GL_SCISSOR_TEST);
    pangolin::FinishFrame();
  }
}
}  // namespace parallax_observation
