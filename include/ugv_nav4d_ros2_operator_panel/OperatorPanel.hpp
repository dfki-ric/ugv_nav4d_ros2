#ifndef UGV_NAV4D_ROS2_OPERATOR_PANEL_HPP_
#define UGV_NAV4D_ROS2_OPERATOR_PANEL_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <QTimer>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <action_msgs/msg/goal_status_array.hpp>

#include "ugv_nav4d_ros2/srv/edit_waypoint.hpp"
#include "ugv_nav4d_ros2/srv/set_fill_plane.hpp"
#include "ugv_nav4d_ros2/srv/delete_mls_patches.hpp"
#include "ugv_nav4d_ros2/srv/delete_forbidden_zone.hpp"
#include "ugv_nav4d_ros2/srv/mission_file.hpp"
#include "ugv_nav4d_ros2/msg/mission_status.hpp"
#include "ugv_nav4d_ros2/msg/route_risk.hpp"
#include "ugv_nav4d_ros2/msg/system_health.hpp"

#include <rviz_common/panel.hpp>

#include <QMap>
#include <QPair>
#include <QStringList>
#include <QVector>

class QCheckBox;
class QGridLayout;
class QGroupBox;
class QLabel;
class QComboBox;
class QPushButton;
class QDoubleSpinBox;
class QFrame;
class QSpinBox;

namespace ugv_nav4d_ros2
{
namespace ugv_nav4d_ros2_operator_panel
{

/**
 * Field operator panel for the ugv_nav4d planner: shows the live planner
 * status and offers one-click access to the waypoint-queue and map services.
 */
class OperatorPanel : public rviz_common::Panel
{
    Q_OBJECT

public:
    explicit OperatorPanel(QWidget* parent = nullptr);
    ~OperatorPanel() override;

    void onInitialize() override;

    // Persists the per-check execute-gating selection in the RViz config.
    void save(rviz_common::Config config) const override;
    void load(const rviz_common::Config& config) override;

private Q_SLOTS:
    void onStopExecution();
    void onPauseExecution();
    void onResumeExecution();
    void activateNavigationControllers(const QString& context);
    void onRecoverMission();
    void onReplanMission();
    void onExecutePath();
    void onDiscardPath();
    void onDeleteWaypoint();
    void onPlanFromWaypoint();
    void onTruncateWaypoints();
    void onTruncateWaypointsBefore();
    void sendWaypointEdit(bool truncate_after, bool truncate_before, const QString& action);
    void onDeleteZone();
    void onPlanReturn();
    void onReturnModeChanged(int index);
    void onClearWaypoints();
    void onUndoWaypoint();
    void onReverseWaypoints();
    void onClearZones();
    void onUndoZone();
    void onSaveMap();
    void onRepublishMaps();
    void onRegenerateMaps();
    void onSaveMission();
    void onLoadMission();
    void onStartBtMission();
    void onContinueBtMission();
    void onAbortBtMission();

private:
    void onFillPlane();
    void onDeleteMlsPatches();
    void callTrigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
                     const QString& actionName);
    void setStatusText(const QString& text);
    void updateExecuteEnabled();
    QCheckBox* ensureReadinessCheckbox(const QString& name);
    bool checkedReadinessOk(QString* blocking_check) const;
    void rebuildReadinessLabel();
    void refreshControllers();
    void applyControllerStates(const QVector<QPair<QString, QString>>& states);
    void switchControllers(const QStringList& activate, const QStringList& deactivate,
                           const QString& actionName);
    // Robot-specific endpoints (controller_manager, navigation controller
    // set, cmd_vel topic): RViz config keys win, else the planner's
    // operator_panel.* parameters, else generic defaults.
    void applyControllerManager(const QString& controller_manager);
    void applyNavigationControllers(const QStringList& controllers);
    void applyCmdVelTopic(const QString& topic);
    void requestPanelParameters();
    // Optional robot readiness / escalation / mission-BT section (RViz config
    // keys readiness_topic, escalation_topic, enable_bt_mission,
    // bt_mission_action). Empty topic / false = hidden, so robots without
    // these components see the panel unchanged.
    void applyReadinessTopic(const QString& topic);
    void applyEscalationTopic(const QString& topic);
    void applyBtMission(bool enabled, const QString& action_name);
    void showRobotReadiness(const QByteArray& json);
    void showEscalation(const QByteArray& json);
    void checkRobotReadinessAge();
    void updateBtButtons();
    // The line "Now: ..." and the state line of the Go to pose section.
    void updateModeTexts();
    // A mission of the behaviour tree is running (started here or elsewhere).
    // A mission of the mission tree is running: started from this panel, or by anyone else on
    // either of the tree's two actions (waypoints: NavigateThroughPoses; one goal:
    // NavigateToPose, which is what the area explorer and RViz's "2D Goal Pose" send).
    bool missionActive() const { return bt_goal_active_ || bt_server_goal_active_ || bt_pose_goal_active_; }
    // Sends the queued waypoints from number `first` (0-based) on as one mission.
    void sendBtMission(int first);
    void waitForRecoveryStop(int attempts_remaining);
    void requestNativeRecovery();
    void finishRecovery(const QString& status);

    QLabel* status_label_{nullptr};
    QLabel* execution_label_{nullptr};
    QLabel* risk_label_{nullptr};
    QLabel* health_label_{nullptr};
    QLabel* readiness_label_{nullptr};
    QLabel* inspection_label_{nullptr};
    QLabel* deviation_label_{nullptr};
    QLabel* footprint_label_{nullptr};
    QLabel* height_label_{nullptr};
    QLabel* cmd_vel_label_{nullptr};
    QLabel* bag_label_{nullptr};
    QPushButton* record_bag_button_{nullptr};
    QPushButton* clear_executed_path_button_{nullptr};
    QPushButton* calibrate_geometry_button_{nullptr};
    QPushButton* mls_delete_button_{nullptr};
    QPushButton* mls_fill_button_{nullptr};
    QPushButton* regen_travmap_button_{nullptr};
    QDoubleSpinBox* fill_z_spin_{nullptr};
    QDoubleSpinBox* fill_roll_spin_{nullptr};
    QDoubleSpinBox* fill_pitch_spin_{nullptr};
    QCheckBox* fill_auto_check_{nullptr};
    QDoubleSpinBox* delete_top_spin_{nullptr};
    QCheckBox* pause_at_wp_check_{nullptr};
    QCheckBox* auto_plan_check_{nullptr};
    QCheckBox* groom_check_{nullptr};
    QDoubleSpinBox* groom_top_spin_{nullptr};
    QDoubleSpinBox* groom_margin_spin_{nullptr};
    QPushButton* stop_button_{nullptr};
    QPushButton* pause_button_{nullptr};
    QPushButton* resume_button_{nullptr};
    QPushButton* recover_button_{nullptr};
    QPushButton* replan_button_{nullptr};
    QPushButton* execute_path_button_{nullptr};
    QPushButton* discard_path_button_{nullptr};
    QSpinBox* waypoint_index_spin_{nullptr};
    QPushButton* delete_waypoint_button_{nullptr};
    QPushButton* truncate_waypoints_button_{nullptr};
    QPushButton* truncate_before_button_{nullptr};
    QPushButton* plan_from_button_{nullptr};
    QSpinBox* plan_from_spin_{nullptr};
    QSpinBox* zone_index_spin_{nullptr};
    QPushButton* delete_zone_button_{nullptr};
    QPushButton* plan_return_button_{nullptr};
    QComboBox* return_mode_combo_{nullptr};
    QPushButton* clear_waypoints_button_{nullptr};
    QPushButton* undo_waypoint_button_{nullptr};
    QPushButton* reverse_waypoints_button_{nullptr};
    QPushButton* clear_zones_button_{nullptr};
    QPushButton* undo_zone_button_{nullptr};
    QPushButton* save_map_button_{nullptr};
    QPushButton* republish_maps_button_{nullptr};
    QPushButton* regenerate_maps_button_{nullptr};
    QPushButton* update_footprint_button_{nullptr};
    QPushButton* recalibrate_height_button_{nullptr};
    QPushButton* save_mission_button_{nullptr};
    QPushButton* load_mission_button_{nullptr};
    QGroupBox* checks_group_{nullptr};
    QGridLayout* checks_layout_{nullptr};
    QGroupBox* controllers_group_{nullptr};
    QGridLayout* controllers_layout_{nullptr};
    QLabel* controllers_status_label_{nullptr};
    QPushButton* refresh_controllers_button_{nullptr};
    QPushButton* nav_controllers_button_{nullptr};
    QMap<QString, QCheckBox*> controller_checks_;
    struct ReadinessItem
    {
        QString name;
        quint8 level;
        QString message;
    };
    QMap<QString, QCheckBox*> readiness_checks_;
    // Last SystemHealth readiness list in message order; the labels and the
    // execute gating are all derived from this filtered by the checkboxes.
    QVector<ReadinessItem> readiness_items_;
    // Unfiltered node-side summary, shown only in the health tooltip.
    QString health_node_summary_;
    // Checkbox states restored from the RViz config before the checkboxes
    // exist (they are created lazily from the first SystemHealth message).
    QMap<QString, bool> saved_check_states_;

    QString controller_manager_{"/controller_manager"};
    QStringList navigation_controllers_;
    QString cmd_vel_topic_{"/cmd_vel"};
    bool controller_manager_from_config_{false};
    bool navigation_controllers_from_config_{false};
    bool cmd_vel_topic_from_config_{false};
    bool panel_parameters_received_{false};
    QTimer* panel_param_timer_{nullptr};

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
    rclcpp::Subscription<ugv_nav4d_ros2::msg::MissionStatus>::SharedPtr execution_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr preview_pending_sub_;
    rclcpp::Subscription<ugv_nav4d_ros2::msg::RouteRisk>::SharedPtr route_risk_sub_;
    rclcpp::Subscription<ugv_nav4d_ros2::msg::SystemHealth>::SharedPtr system_health_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr inspection_result_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr deviation_text_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr footprint_info_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr height_info_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rebuilding_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr waypoint_poses_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_at_wp_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr auto_plan_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr groom_state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bag_status_sub_;
    std::vector<QWidget*> rebuild_sensitive_buttons_;
    bool rebuilding_ = false;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_execution_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pause_execution_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr resume_execution_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr replan_mission_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr native_recovery_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr execute_path_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr discard_path_client_;
    rclcpp::Client<ugv_nav4d_ros2::srv::EditWaypoint>::SharedPtr edit_waypoint_client_;
    rclcpp::Client<ugv_nav4d_ros2::srv::DeleteForbiddenZone>::SharedPtr delete_zone_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr plan_return_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_return_forward_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_waypoints_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr remove_last_waypoint_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reverse_waypoints_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_zones_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr undo_zone_client_;
    rclcpp::Client<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr save_map_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr map_publish_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr regenerate_maps_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr update_footprint_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr recalibrate_height_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_pause_at_wp_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_auto_plan_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_groom_client_;
    std::shared_ptr<rclcpp::AsyncParametersClient> planner_param_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_executed_path_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr calibrate_geometry_client_;
    rclcpp::Client<ugv_nav4d_ros2::srv::DeleteMlsPatches>::SharedPtr mls_delete_client_;
    rclcpp::Client<ugv_nav4d_ros2::srv::SetFillPlane>::SharedPtr mls_fill_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr regen_travmap_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_bag_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_bag_client_;
    rclcpp::Client<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr save_mission_client_;
    rclcpp::Client<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr load_mission_client_;
    void callMissionFile(const rclcpp::Client<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr& client,
                         const QString& filename, const QString& actionName);
    QString last_mission_dir_;
    rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_controllers_client_;
    rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_controller_client_;
    bool health_received_{false};
    bool route_ready_{false};
    bool preview_pending_{false};
    int waypoint_count_{0};
    uint8_t execution_state_{ugv_nav4d_ros2::msg::MissionStatus::IDLE};
    bool execution_can_resume_{false};
    bool recovery_in_progress_{false};

    // Robot readiness (std_msgs/String JSON {"ready", "level", "problems",
    // "statuses"}), the latest mission escalation (JSON {"problem",
    // "details", "tried", "robot_pose", ...}) and start / abort of a
    // NavigateThroughPoses mission (e.g. a Nav2 bt_navigator mission tree)
    // through the queued waypoints.
    using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;
    QLabel* robot_ready_label_{nullptr};
    QLabel* robot_ready_reasons_label_{nullptr};
    QFrame* escalation_frame_{nullptr};
    QLabel* escalation_label_{nullptr};
    QPushButton* escalation_ack_button_{nullptr};
    QPushButton* escalation_full_button_{nullptr};
    QString escalation_full_text_;
    QWidget* bt_row_{nullptr};
    // The two driving sections and what they show (see the constructor)
    QLabel* now_label_{nullptr};
    QLabel* goal_state_label_{nullptr};
    QLabel* mission_hint_label_{nullptr};
    QPushButton* mission_pause_button_{nullptr};
    double distance_remaining_{0.0};
    bool updating_sections_{false};
    // A mission that ends (abort, failure) cancels the path it was driving, and the path follower
    // keeps a cancelled path as a pause that Resume path would carry on with, without the
    // behaviour tree. The panel drops that left-over, so an ended mission is ended.
    bool mission_was_active_{false};
    bool drop_mission_pause_{false};
    QPushButton* bt_start_button_{nullptr};
    QPushButton* bt_continue_button_{nullptr};
    QPushButton* bt_abort_button_{nullptr};
    QLabel* bt_progress_label_{nullptr};
    QLabel* bt_status_label_{nullptr};
    QTimer* robot_readiness_timer_{nullptr};
    QString readiness_topic_;
    QString escalation_topic_;
    bool bt_mission_enabled_{false};
    QString bt_action_name_{"/navigate_through_poses"};
    bool robot_readiness_received_{false};
    bool robot_ready_{false};
    qint64 robot_readiness_rx_ms_{0};
    double escalation_acknowledged_stamp_{-1.0};
    double escalation_shown_stamp_{-1.0};
    geometry_msgs::msg::PoseArray waypoint_queue_;
    bool bt_goal_active_{false};
    // Waypoints at the front of the queue that the mission has passed
    // (planner topic waypoints_done): Start / Restart sends the whole queue,
    // Continue the waypoints after them.
    int waypoints_done_{0};
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr waypoints_done_sub_;
    // Any goal accepted, executing or canceling on the mission server, also
    // one sent from elsewhere (CLI, goal import, another RViz). From the
    // action's status topic.
    bool bt_server_goal_active_{false};
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr bt_server_status_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_readiness_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr escalation_sub_;
    rclcpp_action::Client<NavigateThroughPoses>::SharedPtr bt_client_;
    // The tree's second action, one goal pose. The panel sends none there, but a mission on it
    // is a mission all the same: it is shown as one, and ABORT MISSION cancels it.
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    rclcpp_action::Client<NavigateToPose>::SharedPtr bt_pose_client_;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr bt_pose_status_sub_;
    bool bt_pose_goal_active_{false};
    QString bt_pose_action_name_{"/navigate_to_pose"};
    rclcpp_action::ClientGoalHandle<NavigateThroughPoses>::SharedPtr bt_goal_handle_;
};

} // namespace ugv_nav4d_ros2_operator_panel
} // namespace ugv_nav4d_ros2

#endif // UGV_NAV4D_ROS2_OPERATOR_PANEL_HPP_
