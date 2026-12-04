#include "extras/vslam_keyframe_localization/legacy.h"

#ifdef VSLAM_WITH_ROS
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <image_transport/image_transport.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_ros/transform_broadcaster.h>
#endif
#ifdef VSLAM_WITH_ROS
class RosVslamNode {
 public:
  RosVslamNode(ros::NodeHandle& node, ros::NodeHandle& private_node,
               KeyframeVslam& slam, std::string image_topic,
               std::string camera_info_topic,
               const CameraCalibration& calibration, int frame_stride)
      : node_(node),
        private_(private_node),
        transport_(node_),
        private_transport_(private_),
        slam_(slam),
        calibration_(calibration),
        frame_stride_(frame_stride) {
    private_.param<std::string>("image_topic", image_topic, image_topic);
    private_.param<std::string>("camera_info_topic", camera_info_topic,
                                camera_info_topic);
    private_.param<std::string>("map_frame", map_frame_, "vslam_map");
    private_.param("frame_stride", frame_stride_, frame_stride_);
    if (frame_stride_ < 1)
      throw std::runtime_error("frame stride must be positive");
    if (calibration_.fixed) {
      slam_.set_intrinsics(calibration_.intrinsics);
      camera_matrix_ = calibration_.intrinsics.matrix();
      intrinsics_ready_ = true;
    }
    image_subscriber_ = transport_.subscribe(
        image_topic, 2, &RosVslamNode::image_callback, this);
    if (!intrinsics_ready_)
      camera_subscriber_ = node_.subscribe(
          camera_info_topic, 2, &RosVslamNode::camera_callback, this);
    odometry_publisher_ = private_.advertise<nav_msgs::Odometry>("odometry", 5);
    path_publisher_ = private_.advertise<nav_msgs::Path>("path", 2, true);
    cloud_publisher_ =
        private_.advertise<sensor_msgs::PointCloud2>("map_points", 2, true);
    debug_publisher_ = private_transport_.advertise("debug_image", 2);
    path_.header.frame_id = map_frame_;
    if (calibration_.fixed)
      ROS_INFO_STREAM("Keyframe VSLAM listening to "
                      << image_topic << " with " << calibration_.name
                      << " calibration, undistort="
                      << (calibration_.undistort ? "true" : "false")
                      << ", frame_stride=" << frame_stride_);
    else
      ROS_INFO_STREAM("Keyframe VSLAM listening to "
                      << image_topic << " and " << camera_info_topic
                      << ", frame_stride=" << frame_stride_);
  }
  void reset() {
    slam_.reset();
    path_.poses.clear();
    frame_id_ = 0;
    received_images_ = 0;
  }

 private:
  ros::NodeHandle node_, private_;
  image_transport::ImageTransport transport_, private_transport_;
  KeyframeVslam& slam_;
  image_transport::Subscriber image_subscriber_;
  ros::Subscriber camera_subscriber_;
  ros::Publisher odometry_publisher_, path_publisher_, cloud_publisher_;
  image_transport::Publisher debug_publisher_;
  tf2_ros::TransformBroadcaster transform_broadcaster_;
  nav_msgs::Path path_;
  std::string map_frame_ = "vslam_map";
  CameraCalibration calibration_;
  cv::Mat camera_matrix_;
  bool intrinsics_ready_ = false;
  int frame_stride_ = 1;
  int received_images_ = 0;
  int frame_id_ = 0;

  void camera_callback(const sensor_msgs::CameraInfoConstPtr& message) {
    if (intrinsics_ready_ || message->K[0] <= 0 || message->K[4] <= 0) return;
    Intrinsics intrinsics;
    intrinsics.fx = message->K[0];
    intrinsics.fy = message->K[4];
    intrinsics.cx = message->K[2];
    intrinsics.cy = message->K[5];
    intrinsics.width = message->width;
    intrinsics.height = message->height;
    try {
      slam_.set_intrinsics(intrinsics);
      camera_matrix_ = intrinsics.matrix();
      intrinsics_ready_ = true;
      ROS_INFO_STREAM("Received camera intrinsics: "
                      << intrinsics.width << "x" << intrinsics.height
                      << ", fx=" << intrinsics.fx << ", fy=" << intrinsics.fy);
    } catch (const std::exception& error) {
      ROS_ERROR_STREAM(error.what());
    }
  }
  void image_callback(const sensor_msgs::ImageConstPtr& message) {
    if (!intrinsics_ready_) {
      ROS_WARN_THROTTLE(2, "Waiting for CameraInfo before processing images");
      return;
    }
    const int received = received_images_++;
    if (received % frame_stride_ != 0) return;
    try {
      const cv::Mat source =
          cv_bridge::toCvShare(message, sensor_msgs::image_encodings::BGR8)
              ->image;
      cv::Mat image;
      if (calibration_.fixed && calibration_.undistort)
        cv::undistort(source, image, camera_matrix_, calibration_.distortion,
                      camera_matrix_);
      else
        image = source;
      const FrameData frame = slam_.extract_ros_frame(
          frame_id_++, message->header.stamp.toSec(), image);
      const ProcessResult result = slam_.process(frame);
      if (result.record.pose_valid)
        publish_pose_and_map(result.record, message->header.stamp);
      debug_publisher_.publish(
          cv_bridge::CvImage(message->header, "bgr8", result.debug_image)
              .toImageMsg());
      ROS_INFO_STREAM("frame " << result.record.frame_id << " "
                               << result.record.status
                               << " inliers=" << result.record.inliers
                               << " map=" << result.record.map_size);
    } catch (const std::exception& error) {
      ROS_ERROR_STREAM("VSLAM frame failed: " << error.what());
    }
  }
  void publish_pose_and_map(const FrameRecord& record, const ros::Time& stamp) {
    const Vec3 position = center(record.pose);
    const Eigen::Quaterniond q(record.pose.R.transpose());
    geometry_msgs::Pose pose;
    pose.position.x = position.x();
    pose.position.y = position.y();
    pose.position.z = position.z();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    nav_msgs::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = map_frame_;
    odometry.child_frame_id = "vslam_camera";
    odometry.pose.pose = pose;
    odometry_publisher_.publish(odometry);
    geometry_msgs::PoseStamped stamped;
    stamped.header = odometry.header;
    stamped.pose = pose;
    path_.header.stamp = stamp;
    path_.poses.push_back(stamped);
    path_publisher_.publish(path_);
    geometry_msgs::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = odometry.child_frame_id;
    transform.transform.translation.x = position.x();
    transform.transform.translation.y = position.y();
    transform.transform.translation.z = position.z();
    transform.transform.rotation = pose.orientation;
    transform_broadcaster_.sendTransform(transform);
    sensor_msgs::PointCloud2 cloud;
    cloud.header = odometry.header;
    cloud.height = 1;
    cloud.width = slam_.map_points().size();
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(slam_.map_points().size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"),
        z(cloud, "z");
    for (const auto& point : slam_.map_points()) {
      *x = point.xyz.x();
      *y = point.xyz.y();
      *z = point.xyz.z();
      ++x;
      ++y;
      ++z;
    }
    cloud_publisher_.publish(cloud);
  }
};

void show_ros_viewer(KeyframeVslam& slam, RosVslamNode& adapter) {
  pangolin::CreateWindowAndBind("Keyframe VSLAM | live ROS tracking", 1600,
                                950);
  glEnable(GL_DEPTH_TEST);
  glClearColor(.04f, .05f, .08f, 1);
  auto& panel = pangolin::CreatePanel("ui").SetBounds(
      0, 1, 0, pangolin::Attach::Pix(250));
  (void)panel;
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
  auto& scene = pangolin::Display("ros_scene")
                    .SetBounds(.34, 1, 0, .62)
                    .SetHandler(new pangolin::Handler3D(view));
  auto& status_view =
      pangolin::Display("ros_status").SetBounds(.5, 1, .63, 1).SetAspect(1.5);
  auto& image_view = pangolin::Display("ros_image")
                         .SetBounds(0, .48, .63, 1)
                         .SetAspect(752.0 / 480.0);
  auto& content = pangolin::Display("ros_content")
                      .SetBounds(0, 1, pangolin::Attach::Pix(258), 1)
                      .AddDisplay(scene)
                      .AddDisplay(status_view)
                      .AddDisplay(image_view);
  (void)content;
  pangolin::GlTexture image_texture(940, 600, GL_RGB, false, 0, GL_RGB,
                                    GL_UNSIGNED_BYTE);
  pangolin::GlTexture status_texture(900, 600, GL_RGB, false, 0, GL_RGB,
                                     GL_UNSIGNED_BYTE);
  size_t displayed_records = std::numeric_limits<size_t>::max();
  auto upload = [&]() {
    cv::Mat image(600, 940, CV_8UC3, cv::Scalar(20, 20, 20));
    if (!slam.records().empty() && !slam.last_result().debug_image.empty())
      cv::resize(slam.last_result().debug_image, image, image.size());
    cv::Mat rgb;
    cv::cvtColor(image, rgb, cv::COLOR_BGR2RGB);
    image_texture.Upload(rgb.data, GL_RGB, GL_UNSIGNED_BYTE);
    cv::Mat status = render_status(slam);
    cv::cvtColor(status, rgb, cv::COLOR_BGR2RGB);
    status_texture.Upload(rgb.data, GL_RGB, GL_UNSIGNED_BYTE);
    displayed_records = slam.records().size();
  };
  upload();
  while (ros::ok() && !pangolin::ShouldQuit()) {
    slam.config().local_ba_window = ba_window.Get();
    slam.config().keyframe_translation = translation.Get();
    slam.config().keyframe_rotation_deg = rotation.Get();
    slam.config().keyframe_parallax_deg = parallax.Get();
    slam.config().keyframe_tracking_ratio = tracking_ratio.Get();
    slam.config().max_keyframe_gap = max_gap.Get();
    if (pangolin::Pushed(reset)) {
      adapter.reset();
      displayed_records = std::numeric_limits<size_t>::max();
    }
    ros::spinOnce();
    if (displayed_records != slam.records().size()) upload();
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
#endif

int run_ros_mode(int argc, char** argv, KeyframeVslam& slam,
                 const std::string& image_topic,
                 const std::string& camera_info_topic,
                 const CameraCalibration& calibration, int frame_stride,
                 bool no_gui) {
#ifdef VSLAM_WITH_ROS
  ros::init(argc, argv, "vslam_keyframe_localization");
  ros::NodeHandle node, private_node("~");
  private_node.param("local_ba_window", slam.config().local_ba_window,
                     slam.config().local_ba_window);
  private_node.param("local_ba_iterations", slam.config().local_ba_iterations,
                     slam.config().local_ba_iterations);
  private_node.param("keyframe_translation", slam.config().keyframe_translation,
                     slam.config().keyframe_translation);
  private_node.param("keyframe_rotation_deg",
                     slam.config().keyframe_rotation_deg,
                     slam.config().keyframe_rotation_deg);
  private_node.param("keyframe_parallax_deg",
                     slam.config().keyframe_parallax_deg,
                     slam.config().keyframe_parallax_deg);
  private_node.param("keyframe_tracking_ratio",
                     slam.config().keyframe_tracking_ratio,
                     slam.config().keyframe_tracking_ratio);
  private_node.param("max_keyframe_gap", slam.config().max_keyframe_gap,
                     slam.config().max_keyframe_gap);
  bool gui = !no_gui;
  private_node.param("gui", gui, gui);
  validate_config(slam.config());
  RosVslamNode adapter(node, private_node, slam, image_topic, camera_info_topic,
                       calibration, frame_stride);
  if (gui)
    show_ros_viewer(slam, adapter);
  else
    ros::spin();
  return 0;
#else
  (void)argc;
  (void)argv;
  (void)slam;
  (void)image_topic;
  (void)camera_info_topic;
  (void)calibration;
  (void)frame_stride;
  (void)no_gui;
  throw std::runtime_error(
      "This build has no ROS1 support; install/source ROS and rebuild");
#endif
}
