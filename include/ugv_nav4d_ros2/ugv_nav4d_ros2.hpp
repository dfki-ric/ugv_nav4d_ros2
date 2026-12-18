#pragma once

#include <memory>
#include <Eigen/Dense>
#include <functional>
#include <atomic>
#include <mutex>
#include <unordered_set>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/float32.hpp>

#include "ugv_nav4d_ros2/msg/mls_map.hpp"
#include "ugv_nav4d_ros2/msg/mls_patch.hpp"
#include "ugv_nav4d_ros2/action/save_mls_map.hpp"
#include "ugv_nav4d_ros2/msg/labeled_path_array.hpp"
#include "ugv_nav4d_ros2/msg/forbidden_zone.hpp"
#include "ugv_nav4d_ros2/msg/mission_status.hpp"
#include "ugv_nav4d_ros2/msg/route_risk.hpp"
#include "ugv_nav4d_ros2/msg/operational_zone_array.hpp"
#include "ugv_nav4d_ros2/srv/edit_waypoint.hpp"
#include "ugv_nav4d_ros2/srv/delete_forbidden_zone.hpp"
#include "ugv_nav4d_ros2/srv/inspect_traversability.hpp"
#include "ugv_nav4d_ros2/srv/mission_file.hpp"
#include "ugv_nav4d_ros2/srv/get_trav_map.hpp"
#include "ugv_nav4d_ros2/srv/announce_goal.hpp"
#include "ugv_nav4d_ros2/srv/set_fill_plane.hpp"
#include "ugv_nav4d_ros2/srv/delete_mls_patches.hpp"
#include <set>

#include "ugv_nav4d_ros2/msg/trav_map.hpp"
#include "ugv_nav4d_ros2/msg/trav_patch.hpp"

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>

#include <ugv_nav4d/Planner.hpp>
#include <traversability_generator3d/TraversabilityGenerator3d.hpp>
#include <maps/grid/MLSMap.hpp>
#include <limits>


namespace ugv_nav4d_ros2{

class PathPlannerNode: public rclcpp::Node
{
public:
    PathPlannerNode();
    using SaveMLSMap = ugv_nav4d_ros2::action::SaveMLSMap;

    // Getters and callback registration for standalone GUI integration
    std::shared_ptr<maps::grid::MLSMapSloped> getMLSMap() const { return mls_map_ptr; }
    std::shared_ptr<const traversability_generator3d::TravMap3d> getTraversabilityMap() const {
        return planner_ptr ? planner_ptr->getTraversabilityMap() : nullptr;
    }
    ugv_nav4d::Planner* getPlanner() const { return planner_ptr.get(); }

    // Load configuration from parameters (populate structs from YAML)
    void loadConfigsFromParameters() { updateParameters(); }

    // Push configs (e.g. edited in the GUI) into the ROS 2 parameter server.
    // This triggers parametersCallback -> timer -> configurePlanner(), rebuilding the planner.
    void updateParametersFromConfigs(
        const sbpl_spline_primitives::SplinePrimitivesConfig& spline,
        const ugv_nav4d::Mobility& mobility,
        const traversability_generator3d::TraversabilityConfig& trav,
        const ugv_nav4d::PlannerConfig& planner);

    // Get planner configurations (for GUI to read parameters from node)
    const sbpl_spline_primitives::SplinePrimitivesConfig& getSplineConfig() const { return spline_primitive_config; }
    const ugv_nav4d::Mobility& getMobilityConfig() const { return mobility_config; }
    const traversability_generator3d::TraversabilityConfig& getTraversabilityConfig() const { return traversability_config; }
    const ugv_nav4d::PlannerConfig& getPlannerConfig() const { return planner_config; }
    // Register a callback that receives short status messages (e.g. "Loading map...", "Ready")
    // for display in a GUI.
    void registerStatusCallback(std::function<void(const std::string&)> cb) {
        status_callback = cb;
    }
    // Register a callback that receives the robot start pose at a fixed rate (from TF or the
    // /start_pose topic), so a GUI can continuously track the robot pose.
    void registerPoseUpdateCallback(std::function<void(const base::Pose&)> cb) {
        pose_update_callback = cb;
    }
    void registerMapUpdateCallback(std::function<void()> cb) {
        map_update_callback = cb;
        if (got_map && map_update_callback) {
            map_update_callback();
        }
    }
    void triggerPlanningFromGUI(const base::Pose& start, const base::Pose& goal);
    // Robot start pose as known to the node (from TF or the /start_pose topic), for GUI display.
    base::Pose getStartPose() const {
        return base::Pose(
            Eigen::Vector3d(start_pose.pose.position.x, start_pose.pose.position.y, start_pose.pose.position.z),
            Eigen::Quaterniond(start_pose.pose.orientation.w, start_pose.pose.orientation.x,
                               start_pose.pose.orientation.y, start_pose.pose.orientation.z));
    }
    const std::vector<trajectory_follower::SubTrajectory>& getLatestTrajectory2D() const { return latest_trajectory2D; }
    const std::vector<trajectory_follower::SubTrajectory>& getLatestTrajectory3D() const { return latest_trajectory3D; }
    ugv_nav4d::Planner::PLANNING_RESULT getLatestPlanningResult() const { return latest_planning_result; }

private:
    void setupSubscriptions();
    bool updatePoseFromTF();
    /// a drivable traversability node under the robot (ground_position: where it stands)
    bool groundUnderRobot(const Eigen::Vector3d& ground_position) const;
    void mapPublishCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void regenerateMapsCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    void processGoalRequest(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    // Moves a clicked goal/waypoint (body pose) onto the drivable trav patch of
    // its grid cell; clicks on RViz overlays (costmap, lidar points) carry the
    // overlay's height, not the ground's. With goal_snap_radius > 0, a pose
    // whose cell has no drivable patch is moved in XY to the nearest drivable
    // cell (same level, goal heading allowed) within that radius. Returns a
    // human-readable note when the pose was moved in XY, empty otherwise.
    std::string snapToDrivableSurface(geometry_msgs::msg::Pose& pose, const std::string& what);
    void readStartPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    //waypoints
    void addWaypointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void clearWaypointsCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void reverseWaypointsCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                  std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void removeLastWaypointCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    // queue_changed false: only the done count and the markers changed
    void publishWaypointMarkers(bool queue_changed = true);
    void editWaypointCallback(const std::shared_ptr<ugv_nav4d_ros2::srv::EditWaypoint::Request> request,
                              std::shared_ptr<ugv_nav4d_ros2::srv::EditWaypoint::Response> response);
    void planThroughWaypoints(bool record_mission = true);
    void publishStatus(const std::string& status);
    void publishPreviewPending();
    void publishMissionStatus(uint8_t state, const std::string& summary,
                              const std::string& failure_reason = "");
    void publishRouteRisk(const nav_msgs::msg::Path& path,
                          const ugv_nav4d_ros2::msg::LabeledPathArray& labeled);
    /** @p live_overlay: re-validation after a live obstacle overlay change.
     *  For an executing route only the not-yet-driven part within
     *  live_map_route_horizon is checked, and invalidations are rate-limited
     *  by live_map_invalidate_period (a blocked route is re-checked on later
     *  ticks). Without it the whole route is checked, except
     *  @p skip_driven: on an executing route the part already driven (before
     *  the robot's progress along it) is not checked. Used for a new map: a
     *  SLAM correction or a changed cell behind the robot must not stop it. */
    bool validatePendingPath(bool live_overlay = false, bool skip_driven = false);
    /** The robot's cell is no drivable node (it stands in an obstacle, e.g. the inflated ring
     *  next to a wall): grow the trav map also from points just outside the ring around it. */
    void growAroundRobotIfStuck(const Eigen::Vector3d& ground_position);
    //Orientation inspection: render allowed-orientation wedges for all
    //partially traversable cells inside an operator-drawn region.
    void inspectOrientationsCallback(const geometry_msgs::msg::PolygonStamped::SharedPtr msg);
    /** Clears the executing-route displays (combined path + mission markers). */
    void clearExecutingPathDisplay();
    void inspectTraversabilityCallback(
        const std::shared_ptr<ugv_nav4d_ros2::srv::InspectTraversability::Request> request,
        std::shared_ptr<ugv_nav4d_ros2::srv::InspectTraversability::Response> response);
    void replanCurrentMissionCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void recoverOutOfObstacleCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void saveMissionCallback(const std::shared_ptr<ugv_nav4d_ros2::srv::MissionFile::Request> request,
                             std::shared_ptr<ugv_nav4d_ros2::srv::MissionFile::Response> response);
    void loadMissionCallback(const std::shared_ptr<ugv_nav4d_ros2::srv::MissionFile::Request> request,
                             std::shared_ptr<ugv_nav4d_ros2::srv::MissionFile::Response> response);
    void saveMapCallback(const std::shared_ptr<ugv_nav4d_ros2::srv::MissionFile::Request> request,
                         std::shared_ptr<ugv_nav4d_ros2::srv::MissionFile::Response> response);
    void executePathCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void discardPathCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    //forbidden zones
    void addForbiddenZoneCallback(const ugv_nav4d_ros2::msg::ForbiddenZone::SharedPtr msg);
    void clearForbiddenZonesCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                     std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void removeLastForbiddenZoneCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                         std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void publishForbiddenZoneMarkers();
    void applyForbiddenZones();
    void applyMlsEditZones();
    void autoPlanIfEnabled();
    void groomUnderRobotTick();
    void autoPlanQueueChanged();
    void regenerateTravMapCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void applyMlsEditZone(const ugv_nav4d_ros2::msg::ForbiddenZone& zone);
    /** Least-squares plane through the MLS ground in a ring just outside the
     *  zone polygon (inside is the grass being replaced). Outputs use the fill
     *  convention: z relative to mean clicked-vertex z, tilt about world X/Y. */
    bool fitFillPlaneToSurroundingGround(const ugv_nav4d_ros2::msg::ForbiddenZone& zone,
                                         double& roll_rad, double& pitch_rad,
                                         double& z_offset_m, std::string& err);
    static std::string traversableZoneKey(const ugv_nav4d_ros2::msg::ForbiddenZone& zone);
    ugv_nav4d_ros2::msg::ForbiddenZone* lastTraversableZone();
    /** Flood-fill one zone onto the (already expanded) traversability map.
     *  KEEP_OUT nodes marked OBSTACLE are appended to @p keep_out_nodes so the
     *  caller can inflate a safety margin around them. Returns marked count. */
    size_t applyZoneToTravMap(const ugv_nav4d_ros2::msg::ForbiddenZone& zone,
                              std::vector<traversability_generator3d::TravGenNode*>* keep_out_nodes);
    /** Hard safety margin around zone obstacle cells, mirroring the radius logic
     *  of TraversabilityGenerator3d::inflateObstacles(). Returns inflated count. */
    size_t inflateZoneObstacles(const std::vector<traversability_generator3d::TravGenNode*>& seeds);

    // Live obstacle updates on top of a file-loaded MLS (live_map_updates).
    // Scans are processed at live_map_rate; mode "overlay" (default) marks
    // persistent obstacle evidence directly on the existing trav map (no
    // re-expansion), mode "merge" merges the scans into the MLS and re-runs
    // the full traversability expansion.
    void setupLiveMapUpdates();
    void liveCloudCallback(size_t slot, const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void liveMapTick();
    /** Points of live_map_ground_topics go to @p ground, all others to @p points. */
    size_t collectLivePoints(std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& ground);
    /** Returns true if it re-validated the route (overlay changed). */
    bool liveOverlayUpdate(const std::vector<Eigen::Vector3d>& points,
                           const std::vector<Eigen::Vector3d>& ground);
    /** Advance the robot's progress index on the executing route (monotonic,
     *  so loop routes do not jump). */
    void updateLiveRouteProgress();
    void liveMergeUpdate(const std::vector<Eigen::Vector3d>& points);
    void liveMergeRegenerate();
    // Restore all trav nodes the overlay changed to their original state.
    void restoreLiveOverlay();
    // Paint the confirmed live obstacles (+ footprint rim) onto the current
    // trav map; returns the number of changed nodes.
    size_t applyLiveOverlay();
    // Forget the overlay snapshot without restoring (the nodes are about to be
    // deleted by a trav map rebuild).
    void dropLiveOverlaySnapshot();
    void publishLiveMapStatus(const std::string& text);
    struct LiveCell {
        int ix = 0;
        int iy = 0;
        double ground_z = 0.0;   // height of the a-priori trav patch
        int hits = 0;            // consecutive updates with obstacle evidence
        int free = 0;            // consecutive updates observed free (confirmed cells)
        bool confirmed = false;
        double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;  // obstacle points (world XY)
    };
    struct LiveNodeSnapshot {
        maps::grid::TraversabilityNodeBase::TYPE type;
        traversability_generator3d::NodeType node_type;
        traversability_generator3d::ObstacleCause cause;
        std::vector<base::AngleSegment> allowed;
    };
    std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> live_cloud_subscriptions_;
    std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> live_clouds_;
    std::vector<bool> live_cloud_fresh_;
    std::vector<bool> live_cloud_is_ground_;
    // Executing route: flat pose index the robot has reached, and the time of
    // the last live-overlay-triggered invalidation (rate limit).
    size_t live_route_progress_ = 0;
    bool live_has_invalidated_ = false;
    rclcpp::Time live_last_invalidation_{0, 0, RCL_ROS_TIME};
    rclcpp::TimerBase::SharedPtr live_map_timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr live_map_status_publisher_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_live_obstacles_service_;
    std::unordered_map<uint64_t, LiveCell> live_cells_;
    std::unordered_map<traversability_generator3d::TravGenNode*, LiveNodeSnapshot> live_overlay_snapshot_;
    std::unordered_map<uint64_t, int> live_voxel_hits_;  // merge mode persistence filter
    std::mutex live_cloud_mutex_;
    // merge mode: points are merged every tick, the (expensive) full trav
    // expansion runs at most every live_map_merge_period seconds.
    bool live_merge_dirty_ = false;
    size_t live_merge_pending_points_ = 0;
    std::chrono::steady_clock::time_point live_last_regen_{};
    /** @p added_zone enables the incremental fast path: a newly added zone is
     *  painted onto the existing map without the full configurePlanner rebuild. */
    void onForbiddenZonesChanged(bool planning_graph_changed,
                                 const ugv_nav4d_ros2::msg::ForbiddenZone* added_zone = nullptr);
    void deleteForbiddenZoneCallback(const std::shared_ptr<ugv_nav4d_ros2::srv::DeleteForbiddenZone::Request> request,
                                     std::shared_ptr<ugv_nav4d_ros2::srv::DeleteForbiddenZone::Response> response);
    void planReturnCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void planReturnCurrentCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void setReturnForwardCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                  std::shared_ptr<std_srvs::srv::SetBool::Response> response);
    /** Measure the current wheel envelope from TF (the wheelbase is variable)
     *  and apply it as robotSizeX/robotSizeY plus configured body margins. */
    void updateFootprintCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    struct FootprintEnvelope
    {
        double wheel_min_x{0.0};   //!< wheel centers only: defines the wheelbase
        double wheel_max_x{0.0};
        double wheel_max_abs_y{0.0}; //!< wheel centers only (grooming footprint)
        double wheel_mean_z{0.0};  //!< mean wheel-center z in the robot frame: tracks ride height
        double min_x{0.0};         //!< wheels + extra frames (tool/shovel)
        double max_x{0.0};
        double max_abs_y{0.0};
    };
    /** Measure wheel links and footprint_extra_frames (e.g. the tool mount)
     *  in the robot frame via TF. Returns false (with optional reason) when
     *  any transform is unavailable. */
    bool measureFootprintEnvelope(FootprintEnvelope& envelope, std::string* error = nullptr);
    /** Periodic: publish the measured wheelbase (Float32), the footprint
     *  polygon (like Nav2's published_footprint) and RViz markers. */
    void publishWheelbaseStatus();
    /** Height of the traversable patch under the robot (nearest in z to the
     *  current projection). False when no map / outside map / no patch. */
    bool groundPatchHeightUnderRobot(double& patch_z, std::string* error);
    void recalibrateHeightCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    /** Latched busy flag for the operator panel; depth-counted so nested
     *  rebuild scopes (regenerate -> configurePlanner) publish correctly. */
    void publishRebuilding(bool active);
    struct ScopedRebuildFlag {
        PathPlannerNode& node;
        explicit ScopedRebuildFlag(PathPlannerNode& n) : node(n) { node.publishRebuilding(true); }
        ~ScopedRebuildFlag() { node.publishRebuilding(false); }
    };
    void publishPlannedPath(const std::vector<trajectory_follower::SubTrajectory>& trajectory3D, bool found_solution);
    static const char* planningResultToString(ugv_nav4d::Planner::PLANNING_RESULT res);
    void initializeMLSMap();
    bool loadPlyAsMLS(const std::string& path);
    bool generateMLS();
    bool saveMLSMapAsBin(const std::string& filename);
    bool loadMLSMapFromBin(const std::string& filename);
    void plan(bool record_mission = true);
    void declareParameters();
    void updateParameters();
    void configurePlanner();
    bool publishTravMap();
    bool publishMLSMap();
    bool publishMaps();
    void parameterUpdateTimerCallback();
    void poseUpdateTimerCallback();
    void rebuildSpeedZoneCache();
    void publishZoneSpeedLimit(const geometry_msgs::msg::Point& robot_position);
    void emitZoneSpeedLimit(float limit);

    //action server
    rclcpp_action::GoalResponse actionSaveMap(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const SaveMLSMap::Goal> goal);
    rclcpp_action::CancelResponse actionCancelSaveMap(const std::shared_ptr<rclcpp_action::ServerGoalHandle<SaveMLSMap>> goal_handle);
    void actionSaveMapAccepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<SaveMLSMap>> goal_handle);
    rclcpp_action::Server<SaveMLSMap>::SharedPtr save_mls_map_action_server;
   
    //parameters
    rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter> &parameters);

    //subscriptions
    OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_pose;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_start_pose;

    geometry_msgs::msg::PoseStamped start_pose;
    geometry_msgs::msg::PoseStamped goal_pose;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription;
    sensor_msgs::msg::PointCloud2::SharedPtr latest_pointcloud;

    //publishers
    //combined_path/mission_path show the EXECUTING route (published on Execute);
    //preview_path/preview_mission_path show the latest planned PREVIEW.
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr combined_path_publisher;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr preview_path_publisher;
    rclcpp::Publisher<ugv_nav4d_ros2::msg::LabeledPathArray>::SharedPtr labeled_path_publisher;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr colored_path_publisher;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr preview_colored_path_publisher;
    rclcpp::Publisher<ugv_nav4d_ros2::msg::TravMap>::SharedPtr trav_map_publisher;
    rclcpp::Publisher<ugv_nav4d_ros2::msg::MLSMap>::SharedPtr mls_map_publisher;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_publisher;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr zone_speed_limit_publisher;

    //services
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_publish_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr regenerate_maps_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr update_footprint_service;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr wheelbase_publisher;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr footprint_info_publisher;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr height_info_publisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr rebuilding_publisher;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr waypoint_poses_publisher;
    rclcpp::Subscription<ugv_nav4d_ros2::msg::MissionStatus>::SharedPtr execution_status_subscription;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr waypoint_photos_subscription;
    std::string waypoint_photos_json;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_executed_path_service;
    uint8_t last_execution_state_ = 255;
    int rebuild_depth_ = 0;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recalibrate_height_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_geometry_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr regenerate_travmap_service;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_auto_plan_service;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_groom_service;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr groom_state_publisher;
    bool groom_under_robot_{false};
    double last_groom_x_{std::numeric_limits<double>::quiet_NaN()};
    double last_groom_y_{0.0};
    double last_groom_yaw_{0.0};
    size_t groom_removed_total_{0};
    size_t groom_added_total_{0};
    // Mean wheel-center z (robot frame) at the moment distToGround was last
    // known-good; lets grooming correct its ground anchor when active ground
    // adaptation changes the ride height mid-mission.
    double groom_wheel_z_baseline_{std::numeric_limits<double>::quiet_NaN()};
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr auto_plan_state_publisher;
    bool auto_plan_enabled_{false};
    // The last queued waypoint is the goal of the current mission (set by
    // plan_waypoint_queue, cleared by a goal on goal_pose). Replanning the
    // current mission then plans through the queue with its tail as the goal.
    bool queue_tail_is_goal_{false};
    void planQueueTailAsGoal(bool record_mission);
    void planWaypointQueueCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr plan_waypoint_queue_service;
    // Note about the last XY goal snap; appended to the planner status of the
    // plan it belongs to and cleared when that plan finishes.
    std::string goal_snap_note_;
    rclcpp::Service<ugv_nav4d_ros2::srv::DeleteMlsPatches>::SharedPtr mls_delete_last_zone_service;
    rclcpp::Service<ugv_nav4d_ros2::srv::SetFillPlane>::SharedPtr mls_fill_last_zone_service;
    int height_info_tick_ = 0;
    int height_miss_streak_ = 0;
    double height_last_patch_z_ = std::numeric_limits<double>::quiet_NaN();
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr footprint_marker_publisher;
    rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_polygon_publisher;
    rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr groom_footprint_publisher;
    rclcpp::TimerBase::SharedPtr wheelbase_status_timer;

    //waypoints
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_add_waypoint;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_waypoints_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr remove_last_waypoint_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reverse_waypoints_service;
    rclcpp::Service<ugv_nav4d_ros2::srv::EditWaypoint>::SharedPtr edit_waypoint_service;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr waypoint_marker_publisher;
    std::vector<geometry_msgs::msg::Pose> waypoint_queue;
    // The first `waypoints_done_` entries of the queue are behind the robot:
    // the mission software marks them (set_waypoints_done) instead of taking
    // them out of the queue, so the queue stays the complete mission and a
    // mission can be continued or restarted from it. plan_waypoint_queue and
    // the replan of such a mission skip them; planning to a clicked goal does
    // not.
    size_t waypoints_done_{0};
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr waypoints_done_publisher;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_set_waypoints_done;
    void setWaypointsDoneCallback(const std_msgs::msg::UInt32::SharedPtr msg);

    //operator feedback
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher;
    rclcpp::Publisher<ugv_nav4d_ros2::msg::MissionStatus>::SharedPtr mission_status_publisher;
    rclcpp::Publisher<ugv_nav4d_ros2::msg::RouteRisk>::SharedPtr route_risk_publisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr route_valid_publisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr preview_pending_publisher;
    rclcpp::Service<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr save_map_service;
    rclcpp::Service<ugv_nav4d_ros2::srv::InspectTraversability>::SharedPtr inspect_traversability_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_current_mission_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recover_out_of_obstacle_service;
    rclcpp::Service<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr save_mission_service;
    // Area exploration: the map handed out on get_trav_map, and holding SLAM maps back until the
    // goal computed on it is planned (map_hold_timeout at most).
    rclcpp::Service<ugv_nav4d_ros2::srv::GetTravMap>::SharedPtr get_trav_map_service;
    // A goal announced with the id of the map it was chosen on (announce_goal): the next plan to
    // it is refused if the planner's map has changed since (the hold timed out in between).
    rclcpp::Service<ugv_nav4d_ros2::srv::AnnounceGoal>::SharedPtr announce_goal_service;
    bool announced_goal_set_ = false;
    std::chrono::steady_clock::time_point announced_goal_time_;
    uint64_t announced_goal_map_id_ = 0;
    Eigen::Vector3d announced_goal_ = Eigen::Vector3d::Zero();
    void getTravMapCallback(const std::shared_ptr<ugv_nav4d_ros2::srv::GetTravMap::Request> request,
                            std::shared_ptr<ugv_nav4d_ros2::srv::GetTravMap::Response> response);
    void mapHoldTick();
    /** The traversability map as a message, with everything needed to rebuild the TravMap3d. */
    void buildTravMapMsg(ugv_nav4d_ros2::msg::TravMap& map_msg);
    void releaseMapHold(const char* why);
    uint64_t map_id_ = 0;
    bool map_hold_ = false;
    std::chrono::steady_clock::time_point map_hold_since_;
    sensor_msgs::msg::PointCloud2::SharedPtr held_cloud_;
    rclcpp::TimerBase::SharedPtr map_hold_timer_;
    rclcpp::Service<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr load_mission_service;

    //execution gate: planned paths are only previews until confirmed
    rclcpp::Publisher<ugv_nav4d_ros2::msg::LabeledPathArray>::SharedPtr execute_path_publisher;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr execute_path_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr discard_path_service;
    ugv_nav4d_ros2::msg::LabeledPathArray pending_labeled_path;
    std::unordered_set<size_t> pending_extension_indices_; // trajectory-extension poses of the pending path
    //Executing-style rendering of the pending path, held back until Execute
    //promotes it onto the executing display topics.
    nav_msgs::msg::Path pending_display_path;
    visualization_msgs::msg::MarkerArray pending_display_markers;
    bool has_pending_path{false};
    bool path_approved{false};
    bool pending_path_is_recovery{false};
    rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr inspect_orientations_sub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr allowed_orientation_marker_publisher;

    //forbidden zones (keep-out): applied to the trav map after every regeneration
    rclcpp::Subscription<ugv_nav4d_ros2::msg::ForbiddenZone>::SharedPtr sub_add_forbidden_zone;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_forbidden_zones_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr remove_last_forbidden_zone_service;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr forbidden_zone_marker_publisher;
    rclcpp::Publisher<ugv_nav4d_ros2::msg::OperationalZoneArray>::SharedPtr operational_zones_publisher;
    rclcpp::Service<ugv_nav4d_ros2::srv::DeleteForbiddenZone>::SharedPtr delete_forbidden_zone_service;
    std::vector<ugv_nav4d_ros2::msg::ForbiddenZone> forbidden_zones;
    std::set<std::string> last_traversable_zone_keys_;
    size_t last_mls_patches_removed_{0};
    size_t last_mls_patches_added_{0};
    std::vector<std::unordered_set<const traversability_generator3d::TravGenNode*>> speed_zone_node_sets;
    float last_zone_speed_limit{0.0f};
    rclcpp::Time last_zone_speed_limit_match;

    // Return mission: endpoints of the last outward mission. Keeping both
    // makes return planning independent of the robot's live pose.
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr plan_return_service;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr plan_return_current_service;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_return_forward_service;
    base::samples::RigidBodyState last_mission_start;
    base::samples::RigidBodyState last_mission_goal;
    bool has_last_mission_start{false};
    //Mission anchor candidates: stashed at plan time, committed to last_mission_*
    //only when the plan is actually Executed. A discarded preview must not move
    //the return-home anchor.
    base::samples::RigidBodyState pending_mission_start;
    base::samples::RigidBodyState pending_mission_goal;
    bool pending_records_mission{false};
    bool is_return_plan{false};

    //tf
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_ptr;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_ptr;

    //planner
    sbpl_spline_primitives::SplinePrimitivesConfig spline_primitive_config; 
    ugv_nav4d::Mobility mobility_config;
    traversability_generator3d::TraversabilityConfig traversability_config;
    ugv_nav4d::PlannerConfig planner_config;

    std::unique_ptr<ugv_nav4d::Planner> planner_ptr;
    std::shared_ptr<traversability_generator3d::TraversabilityGenerator3d> traversability_generator_ptr;
    std::shared_ptr<traversability_generator3d::TraversabilityGenerator3d::MLGrid> mls_map_ptr;
    base::samples::RigidBodyState start_pose_rbs;
    base::samples::RigidBodyState goal_pose_rbs;

    bool initial_patch_added;
    /// replace_map_on_cloud: where the initial patch was placed for the first map. Every rebuilt
    /// map gets it at that same place; it is not placed again under the robot.
    // replace_map_on_cloud: the patches added so far under a robot that had no ground (ground
    // pose in the MLS frame, radius), put into every rebuilt map again
    std::vector<std::pair<Eigen::Affine3d, double>> kept_patches_;
    static constexpr size_t kMaxKeptPatches = 50;
    std::atomic<bool> is_planning;
    bool got_map;
    bool is_configured;
    double mls_min_x;
    double mls_min_y;
    double current_grid_resolution; // resolution the current MLS map was built with

    // Serializes all access to the planner / traversability generator / MLS map, which are
    // touched by the ROS executor thread (timer, subscriptions) and the GUI planning thread.
    // Recursive so entry points may lock and still call configurePlanner()/plan() safely.
    std::recursive_mutex planner_mutex;

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;

    std::vector<rclcpp::Parameter> parameters_to_update;
    rclcpp::TimerBase::SharedPtr timer;
    pcl::CropBox<pcl::PointXYZ> box_filter;
    
    bool extend_trajectory;
    double extension_distance;

    std::function<void()> map_update_callback;
    std::function<void(const std::string&)> status_callback;
    std::function<void(const base::Pose&)> pose_update_callback;
    rclcpp::TimerBase::SharedPtr pose_update_timer;
    std::vector<trajectory_follower::SubTrajectory> latest_trajectory2D;
    std::vector<trajectory_follower::SubTrajectory> latest_trajectory3D;
    ugv_nav4d::Planner::PLANNING_RESULT latest_planning_result;
};

} // namespace ugv_nav4d_ros2 
