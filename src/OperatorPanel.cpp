#include "ugv_nav4d_ros2/OperatorPanel.hpp"
#include <rclcpp/parameter_client.hpp>
#include <QDoubleSpinBox>

#include <algorithm>

#include <QCheckBox>
#include <QGridLayout>
#include <QFileDialog>
#include <QPointer>
#include <QFileInfo>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QTextBrowser>
#include <QFrame>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPair>
#include <QScrollArea>
#include <QVector>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <cstdio>
#include <std_srvs/srv/set_bool.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <QPushButton>
#include <QStringList>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>

#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace ugv_nav4d_ros2
{
namespace ugv_nav4d_ros2_operator_panel
{

//Drive controllers the follower needs (navigation_controllers_) are robot
//specific: set via the planner's operator_panel.navigation_controllers
//parameter or the panel's RViz config. Activating an already-active
//controller is a BEST_EFFORT no-op, so the set is safe to (re)apply.

OperatorPanel::OperatorPanel(QWidget* parent)
: rviz_common::Panel(parent)
{
    // Field usability: every button a comfortable click target (small screens,
    // gloves, sunlight). Panel-wide rule so new buttons inherit it; buttons
    // with their own stylesheet (Abort/Pause/Resume) still win on conflicts.
    // Checkbox/spinbox hit areas are bumped for the same reason.
    setStyleSheet(
        "QPushButton { min-height: 34px; padding: 4px 10px; }"
        "QCheckBox { min-height: 30px; spacing: 8px; }"
        "QCheckBox::indicator { width: 26px; height: 26px; }"
        "QSpinBox, QDoubleSpinBox { min-height: 38px; font-size: 14px;"
        " padding: 2px 6px; }"
        "QSpinBox::up-button, QSpinBox::down-button,"
        "QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {"
        " width: 24px; }"
        // section headings: bold and centred
        "QGroupBox { font-weight: bold; font-size: 15px; margin-top: 16px; padding-top: 8px; }"
        "QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top center; padding: 0 8px; }");

    auto* layout = new QVBoxLayout;

    // Deliberate mission-ending control. Named for what it does: it cancels
    // execution AND drops the retained mission (not resumable) — the quick
    // "make the robot hold" control is Pause, pinned at the top. Sized like
    // its row neighbours and placed next to Execute; red conveys the danger.
    stop_button_ = new QPushButton("STOP PATH");
    stop_button_->setStyleSheet(
        "QPushButton { font-weight: bold; background-color: #b71c1c; color: white; }");
    stop_button_->setToolTip(
        "Stop driving to the goal pose and DROP the path (Resume path will not work).\n"
        "To hold and carry on later use Pause path.");

    status_label_ = new QLabel("(waiting for planner status)");
    status_label_->setWordWrap(true);
    status_label_->setMaximumHeight(60);
    status_label_->setStyleSheet("QLabel { font-weight: bold; }");
    // shown at the top of the panel, under the readiness banner (added there below)
    auto* status_heading = new QLabel("Planner status:");

    execution_label_ = new QLabel("Execution: idle");
    execution_label_->setWordWrap(true);
    execution_label_->setMaximumHeight(60);
    risk_label_ = new QLabel("Route risk: no path");
    risk_label_->setWordWrap(true);
    risk_label_->setMaximumHeight(60);
    health_label_ = new QLabel("System health: waiting");
    health_label_->setWordWrap(true);
    health_label_->setMaximumHeight(60);
    readiness_label_ = new QLabel("Readiness: waiting");
    readiness_label_->setWordWrap(true);
    readiness_label_->setMaximumHeight(180);
    readiness_label_->setStyleSheet("QLabel { font-family: monospace; }");
    deviation_label_ = new QLabel("Deviation: idle");
    deviation_label_->setWordWrap(true);
    deviation_label_->setMaximumHeight(40);
    footprint_label_ = new QLabel("Footprint: press Update footprint to measure");
    footprint_label_->setWordWrap(true);
    footprint_label_->setMaximumHeight(40);
    height_label_ = new QLabel("Height: waiting for planner");
    height_label_->setWordWrap(true);
    height_label_->setMaximumHeight(40);
    cmd_vel_label_ = new QLabel("cmd_vel: (none)");
    cmd_vel_label_->setWordWrap(true);
    cmd_vel_label_->setMaximumHeight(40);
    bag_label_ = new QLabel("Bag: recorder not seen");
    bag_label_->setWordWrap(true);
    bag_label_->setMaximumHeight(40);
    inspection_label_ = new QLabel("Inspection: select Inspect Traversability and click a map patch");
    inspection_label_->setWordWrap(true);
    inspection_label_->setMaximumHeight(60);
    inspection_label_->setStyleSheet("QLabel { color: #69a8ff; }");
    layout->addWidget(execution_label_);
    layout->addWidget(risk_label_);
    layout->addWidget(deviation_label_);
    layout->addWidget(footprint_label_);
    layout->addWidget(height_label_);
    layout->addWidget(cmd_vel_label_);
    layout->addWidget(bag_label_);
    layout->addWidget(health_label_);
    layout->addWidget(readiness_label_);
    layout->addWidget(inspection_label_);

    // One checkbox per readiness item (created lazily from SystemHealth
    // messages): only CHECKED items may block the Execute button, so the
    // operator can exempt e.g. flaky diagnostics without editing code.
    checks_group_ = new QGroupBox("Execute gating checks");
    checks_group_->setToolTip(
        "Only checked readiness items can block Execute. Unchecked items are "
        "still shown in the readiness list but ignored for gating.");
    checks_layout_ = new QGridLayout;
    checks_group_->setLayout(checks_layout_);

    // ros2_control controllers of the configured controller_manager:
    // checked = active. Toggling a box activates/deactivates that controller
    // (BEST_EFFORT), replacing the switch_controllers shell script for the
    // common field cases.
    controllers_group_ = new QGroupBox("ros2_control controllers");
    auto* controllers_box = new QVBoxLayout;
    controllers_status_label_ = new QLabel("(press Refresh to query controllers)");
    controllers_status_label_->setWordWrap(true);
    controllers_box->addWidget(controllers_status_label_);
    controllers_layout_ = new QGridLayout;
    controllers_box->addLayout(controllers_layout_);
    auto* controllers_buttons = new QHBoxLayout;
    refresh_controllers_button_ = new QPushButton("Refresh");
    nav_controllers_button_ = new QPushButton("Enable navigation set");
    nav_controllers_button_->setToolTip("No navigation controllers configured.");
    nav_controllers_button_->setEnabled(false);
    controllers_buttons->addWidget(refresh_controllers_button_);
    controllers_buttons->addWidget(nav_controllers_button_);
    controllers_box->addLayout(controllers_buttons);
    controllers_group_->setLayout(controllers_box);

    auto* buttons = new QGridLayout;
    pause_button_ = new QPushButton("Pause path");
    resume_button_ = new QPushButton("Resume path");
    recover_button_ = new QPushButton("Recover from obstacle");
    recover_button_->setStyleSheet(
        "QPushButton { font-weight: bold; background-color: #ef6c00; color: white; padding: 6px; }");
    recover_button_->setToolTip(
        "Safely pause active execution, then use ugv_nav4d's native out-of-obstacle recovery to create an approval-gated rescue trajectory.");
    replan_button_ = new QPushButton("Replan path");
    replan_button_->setToolTip("Plan again to the same goal from where the robot is now.");
    execute_path_button_ = new QPushButton("Start path");
    // The unconditional green made the button look actionable even while
    // setEnabled(false); the :disabled state must override the background.
    execute_path_button_->setStyleSheet(
        "QPushButton { font-weight: bold; background-color: #2e7d32; color: white; }"
        "QPushButton:disabled { background-color: #55605a; color: #b0b0b0; }");
    discard_path_button_ = new QPushButton("Discard path");
    clear_waypoints_button_ = new QPushButton("Clear mission");
    clear_waypoints_button_->setToolTip("Remove all queued waypoints.");
    undo_waypoint_button_ = new QPushButton("Undo last waypoint");
    reverse_waypoints_button_ = new QPushButton("Flip route direction");
    reverse_waypoints_button_->setToolTip(
        "Reverse the waypoint order and flip each waypoint heading by 180 deg,\n"
        "so the queued route is driven in the opposite direction. Set a goal and plan afterwards.");
    clear_zones_button_ = new QPushButton("Clear zones");
    undo_zone_button_ = new QPushButton("Undo last zone");
    save_map_button_ = new QPushButton("Save MLS map");
    republish_maps_button_ = new QPushButton("Republish maps");
    regenerate_maps_button_ = new QPushButton("Regenerate maps");
    recalibrate_height_button_ = new QPushButton("Recalibrate height");
    recalibrate_height_button_->setToolTip(
        "Measure the ground patch under the robot and set distToGround = pose.z - patch.z.\n"
        "Use after the chassis changed its height (adaptation), when planning fails with\n"
        "START_INVALID, or when the height discs in the 3D view separate.");
    update_footprint_button_ = new QPushButton("Update footprint");
    update_footprint_button_->setToolTip(
        "Measure the current wheel positions via TF (the wheelbase is variable) "
        "and apply the resulting footprint to the planner. Triggers a trav-map "
        "and planner rebuild when the size changed.");
    pause_at_wp_check_ = new QCheckBox("Pause at each waypoint (manual resume)");
    pause_at_wp_check_->setEnabled(false);
    pause_at_wp_check_->setToolTip(
        "When enabled, execution pauses once near every queued waypoint and only\n"
        "continues after Resume. Needs at least one waypoint in the queue; a plain\n"
        "single-goal route has none, so the toggle stays disabled.");
    auto_plan_check_ = new QCheckBox("Auto plan");
    auto_plan_check_->setToolTip(
        "While enabled, every waypoint change replans the whole chain as a\n"
        "preview: the last waypoint acts as the goal, earlier ones are visited\n"
        "in order. Execution still requires the Execute button. Works while a\n"
        "mission is executing (preview only).");
    buttons->addWidget(auto_plan_check_, 1, 0, 1, 2);
    // Pause/Resume are NOT in this grid: they live pinned next to STOP at the
    // top of the panel, so they stay reachable without scrolling on small
    // screens (operator request: scrolling mid-mission causes misclicks).
    buttons->addWidget(recover_button_, 2, 0, 1, 2);
    plan_from_button_ = new QPushButton("Plan from WP");
    plan_from_button_->setToolTip(
        "Drop every waypoint before WP # (the box to the left), then plan from\n"
        "the current robot pose through WP # and the remaining waypoints.\n"
        "Produces a preview. Start path (section Go to pose) drives it WITHOUT the\n"
        "behaviour tree; Start mission drives the queued waypoints with it.");
    // Start (ex-Execute path) lives pinned under Resume at the top of the
    // panel; this grid row keeps the remaining mission-ending pair.
    buttons->addWidget(clear_zones_button_, 7, 0);
    buttons->addWidget(undo_zone_button_, 7, 1);
    buttons->addWidget(save_map_button_, 8, 0);
    buttons->addWidget(republish_maps_button_, 8, 1);
    buttons->addWidget(regenerate_maps_button_, 9, 0);
    buttons->addWidget(update_footprint_button_, 9, 1);
    save_mission_button_ = new QPushButton("Save mission");
    load_mission_button_ = new QPushButton("Load mission");
    calibrate_geometry_button_ = new QPushButton("Calibrate geometry (footprint + height)");
    calibrate_geometry_button_->setToolTip(
        "One-click after-adaptation calibration: measures the footprint via TF\n"
        "(wheels + tool), recalibrates distToGround against the MLS under the\n"
        "robot, and triggers a SINGLE map+planner rebuild for both.");
    buttons->addWidget(calibrate_geometry_button_, 11, 0, 1, 2);
    buttons->addWidget(recalibrate_height_button_, 12, 0, 1, 2);
    record_bag_button_ = new QPushButton("\u25CF Record nav bag");
    record_bag_button_->setCheckable(true);
    record_bag_button_->setToolTip(
        "Start/stop a rosbag ON THE ROBOT with all navigation topics\n"
        "(planner + follower namespaces, TF, cmd_vel, odometries, rosout,\n"
        "input point cloud). Written to /opt/workspace/bags on the robot.");
    clear_executed_path_button_ = new QPushButton("Clear executed path");
    clear_executed_path_button_->setToolTip(
        "Remove the finished/stopped route from the 3D view (display only).\n"
        "Refused while a route is executing or paused.");
    buttons->addWidget(clear_executed_path_button_, 13, 0, 1, 2);
    buttons->addWidget(record_bag_button_, 14, 0, 1, 2);

    mls_delete_button_ = new QPushButton("Delete MLS patches (last Trav zone)");
    mls_delete_button_->setToolTip(
        "Deletes all MLS patches inside the last drawn 'Traversable fill (MLS edit)'\n"
        "zone, up to the ceiling. Pure MLS edit: planning is untouched until you\n"
        "click 'Regenerate trav map'. Draw the polygon with the zone tool first.");
    buttons->addWidget(mls_delete_button_, 15, 0, 1, 2);
    auto* del_row = new QHBoxLayout();
    delete_top_spin_ = new QDoubleSpinBox();
    delete_top_spin_->setRange(0.2, 10.0);
    delete_top_spin_->setSingleStep(0.1);
    delete_top_spin_->setDecimals(1);
    delete_top_spin_->setValue(2.0);
    delete_top_spin_->setSuffix(" m");
    delete_top_spin_->setToolTip(
        "Deletion ceiling: patches higher than this above the highest clicked\n"
        "vertex survive, so overhead structures beyond robot height stay in the\n"
        "map. Used by both Delete and Fill.");
    del_row->addWidget(new QLabel("up to"));
    del_row->addWidget(delete_top_spin_);
    buttons->addLayout(del_row, 16, 0, 1, 2);
    auto* fill_row = new QHBoxLayout();
    fill_auto_check_ = new QCheckBox("auto");
    fill_auto_check_->setChecked(true);
    fill_auto_check_->setToolTip(
        "Fit the fill plane to the ground: the planner least-squares fits a plane\n"
        "to the MLS ground in a ring just outside the polygon (height AND tilt),\n"
        "and z / roll / pitch become fine-trim offsets on top of that fit.\n"
        "Uncheck for the old fully manual plane.");
    fill_z_spin_ = new QDoubleSpinBox();
    fill_z_spin_->setRange(-5.0, 5.0);
    fill_z_spin_->setSingleStep(0.05);
    fill_z_spin_->setDecimals(2);
    fill_z_spin_->setSuffix(" m");
    fill_z_spin_->setToolTip(
        "Fill plane height relative to the mean z of the polygon's clicked vertices\n"
        "(clicks land on grass tops, so manual mode starts around -0.3).\n"
        "With 'auto' checked this is a trim on top of the fitted height; keep 0 first.");
    fill_roll_spin_ = new QDoubleSpinBox();
    fill_roll_spin_->setRange(-45.0, 45.0);
    fill_roll_spin_->setSingleStep(0.5);
    fill_roll_spin_->setDecimals(1);
    fill_roll_spin_->setSuffix(QString::fromUtf8("\u00B0"));
    fill_roll_spin_->setToolTip("Fill plane tilt about the world X axis.\nWith 'auto' checked this is a trim on top of the fitted tilt.");
    fill_pitch_spin_ = new QDoubleSpinBox();
    fill_pitch_spin_->setRange(-45.0, 45.0);
    fill_pitch_spin_->setSingleStep(0.5);
    fill_pitch_spin_->setDecimals(1);
    fill_pitch_spin_->setSuffix(QString::fromUtf8("\u00B0"));
    fill_pitch_spin_->setToolTip("Fill plane tilt about the world Y axis.\nWith 'auto' checked this is a trim on top of the fitted tilt.");
    fill_row->addWidget(fill_auto_check_);
    fill_row->addWidget(new QLabel("z"));
    fill_row->addWidget(fill_z_spin_);
    fill_row->addWidget(new QLabel("roll"));
    fill_row->addWidget(fill_roll_spin_);
    fill_row->addWidget(new QLabel("pitch"));
    fill_row->addWidget(fill_pitch_spin_);
    buttons->addLayout(fill_row, 17, 0, 1, 2);
    mls_fill_button_ = new QPushButton("Fill plane");
    mls_fill_button_->setToolTip(
        "Refills the last Traversable zone with synthetic flat ground. With 'auto'\n"
        "checked the plane is fitted to the surrounding ground (height + tilt) and\n"
        "z / roll / pitch trim the fit; unchecked they set the plane directly.\n"
        "Pure MLS edit: each click wipes the previous fill and replaces it, so\n"
        "iterate until it lines up with the ground, then click 'Regenerate trav\n"
        "map'. The fit persists in zones and missions.");
    buttons->addWidget(mls_fill_button_, 18, 0, 1, 2);
    regen_travmap_button_ = new QPushButton("Regenerate trav map (apply MLS edits)");
    regen_travmap_button_->setToolTip(
        "Applies ALL Traversable zone recipes (delete + fill) to the current\n"
        "MLS and rebuilds the traversability map + planner environment.\n"
        "This is the EDITED state. 'Regenerate maps' is the opposite: it\n"
        "reloads the original MLS from source with no edits applied.");
    buttons->addWidget(regen_travmap_button_, 19, 0, 1, 2);
    groom_check_ = new QCheckBox("Groom MLS under robot (wheels prove ground)");
    groom_check_->setToolTip(
        "While enabled, the MLS is flattened under the wheel footprint as the\n"
        "robot moves: ground = base_link minus the CALIBRATED distToGround\n"
        "(recalibrate height first!), patches in the band above it are deleted,\n"
        "and a plane tilted like the chassis is filled in. Pure MLS edit:\n"
        "'Regenerate trav map' applies it, 'Save map' keeps it, 'Regenerate\n"
        "maps' discards it.");
    buttons->addWidget(groom_check_, 20, 0, 1, 2);
    auto* groom_row = new QHBoxLayout();
    groom_top_spin_ = new QDoubleSpinBox();
    groom_top_spin_->setRange(0.2, 5.0);
    groom_top_spin_->setSingleStep(0.1);
    groom_top_spin_->setDecimals(1);
    groom_top_spin_->setValue(2.0);
    groom_top_spin_->setSuffix(" m");
    groom_top_spin_->setKeyboardTracking(false);
    groom_top_spin_->setToolTip(
        "Grooming ceiling (groom_delete_top): patches higher than this above\n"
        "the measured ground survive the under-wheel delete. Applied to the\n"
        "planner parameter when you finish editing; no rebuild involved.");
    groom_row->addWidget(new QLabel("del top"));
    groom_row->addWidget(groom_top_spin_);
    groom_margin_spin_ = new QDoubleSpinBox();
    groom_margin_spin_->setRange(0.0, 1.5);
    groom_margin_spin_->setSingleStep(0.05);
    groom_margin_spin_->setDecimals(2);
    groom_margin_spin_->setValue(0.2);
    groom_margin_spin_->setSuffix(" m");
    groom_margin_spin_->setKeyboardTracking(false);
    groom_margin_spin_->setToolTip(
        "Grooming margin (groom_margin) added uniformly around the measured\n"
        "wheel envelope; independent of the planner's footprint margins.\n"
        "Applied when you finish editing; no rebuild.");
    groom_row->addWidget(new QLabel("margin"));
    groom_row->addWidget(groom_margin_spin_);
    buttons->addLayout(groom_row, 21, 0, 1, 2);
    plan_return_button_ = new QPushButton("Plan return");
    auto* rest_heading = new QLabel("Maps, zones and calibration");
    rest_heading->setStyleSheet("QLabel { font-weight: bold; font-size: 15px; padding-top: 8px; }");
    rest_heading->setAlignment(Qt::AlignHCenter);
    layout->addWidget(rest_heading);
    layout->addLayout(buttons);

    auto* return_group = new QGroupBox("Plan return options");
    auto* return_layout = new QVBoxLayout;
    return_mode_combo_ = new QComboBox;
    return_mode_combo_->addItem("Turn around and drive forward");
    return_mode_combo_->addItem("Preserve headings / allow reverse");
    return_mode_combo_->setToolTip(
        "Select how waypoint headings are handled when planning the return mission.");
    return_layout->addWidget(return_mode_combo_);
    return_layout->addWidget(plan_return_button_);
    return_group->setLayout(return_layout);

    // One shared WP # box: sits here beside the delete buttons; the pinned
    // "Plan from WP" button at the top reads the same box.
    waypoint_index_spin_ = new QSpinBox;
    waypoint_index_spin_->setMinimum(1);
    waypoint_index_spin_->setMaximum(999);
    waypoint_index_spin_->setPrefix("WP ");
    waypoint_index_spin_->setToolTip(
        "Waypoint number used by the Delete\n"
        "waypoint / Delete after / Delete before buttons.");
    auto* wp_row = new QHBoxLayout;
    wp_row->addWidget(waypoint_index_spin_);
    delete_waypoint_button_ = new QPushButton("Delete waypoint");
    delete_waypoint_button_->setToolTip("Delete waypoint WP #.");
    wp_row->addWidget(delete_waypoint_button_);
    truncate_waypoints_button_ = new QPushButton("Delete after");
    truncate_waypoints_button_->setToolTip(
        "Remove every waypoint after WP # (keeps waypoints 1..#).");
    wp_row->addWidget(truncate_waypoints_button_);
    truncate_before_button_ = new QPushButton("Delete before");
    truncate_before_button_->setToolTip(
        "Remove every waypoint before WP # (keeps # and later; "
        "remaining renumber from 1).");
    wp_row->addWidget(truncate_before_button_);
    auto* zone_row = new QHBoxLayout;
    zone_row->addWidget(new QLabel("Zone #"));
    zone_index_spin_ = new QSpinBox;
    zone_index_spin_->setMinimum(1);
    zone_index_spin_->setMaximum(999);
    zone_row->addWidget(zone_index_spin_);
    delete_zone_button_ = new QPushButton("Delete zone");
    zone_row->addWidget(delete_zone_button_, 1);
    layout->addLayout(zone_row);

    // Assigned only now that every listed widget exists: entries added to this
    // list before their `new` would be frozen as nullptr and silently skip the
    // rebuild lock-out.
    rebuild_sensitive_buttons_ = {
        recover_button_, replan_button_, execute_path_button_, discard_path_button_,
        clear_waypoints_button_, undo_waypoint_button_, reverse_waypoints_button_,
        clear_zones_button_, undo_zone_button_, save_map_button_,
        republish_maps_button_, regenerate_maps_button_, update_footprint_button_,
        calibrate_geometry_button_, mls_delete_button_, mls_fill_button_,
        regen_travmap_button_, auto_plan_check_,
        clear_executed_path_button_, record_bag_button_,
        plan_return_button_, return_mode_combo_,
        waypoint_index_spin_, delete_waypoint_button_, truncate_waypoints_button_,
        truncate_before_button_, plan_from_button_, plan_from_spin_,
        zone_index_spin_, delete_zone_button_,
        fill_z_spin_, fill_roll_spin_, fill_pitch_spin_, fill_auto_check_, delete_top_spin_,
        groom_check_, groom_top_spin_, groom_margin_spin_,
        save_mission_button_, load_mission_button_, recalibrate_height_button_};

    // Configuration-style groups (rarely touched mid-mission) sit below all
    // mission controls, at the end of the scrollable content.
    layout->addWidget(checks_group_);
    layout->addWidget(controllers_group_);

    layout->addStretch();

    // The content is taller than a screen, and a panel's minimum size bounds the RViz window:
    // everything is in one scroll area, with the readiness banner and the two driving sections
    // at its top.
    auto* content = new QWidget;
    content->setLayout(layout);
    auto* scroll = new QScrollArea;
    scroll->setWidget(content);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    // The two ways of driving are two framed sections, pinned above the scroll area. Both use the
    // same grid, so the same kind of button sits in the same cell:
    //   start (green)   | hold          | carry on after a hold
    //   end it (red)    | go on anew    | throw the plan away
    const auto cell = [](QPushButton* button, const char* colour) {
        button->setMinimumHeight(40);
        button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        button->setStyleSheet(colour
            ? QString("QPushButton { font-weight: bold; font-size: 15px; background-color: %1; color: white; padding: 4px; }"
                      "QPushButton:disabled { background-color: #4a4a4a; color: #9e9e9e; }").arg(colour)
            : QString("QPushButton { font-size: 15px; padding: 4px; }"));
    };
    const char* const green = "#2e7d32";
    const char* const orange = "#e65100";
    const char* const blue = "#1565c0";
    const char* const red = "#b71c1c";
    cell(execute_path_button_, green);
    cell(pause_button_, orange);
    cell(resume_button_, blue);
    cell(stop_button_, red);
    cell(replan_button_, nullptr);
    cell(discard_path_button_, nullptr);
    plan_from_button_->setMinimumHeight(38);
    plan_from_spin_ = new QSpinBox;
    plan_from_spin_->setMinimum(1);
    plan_from_spin_->setMaximum(999);
    plan_from_spin_->setPrefix("WP ");
    plan_from_spin_->setMinimumHeight(38);
    plan_from_spin_->setToolTip("Waypoint number Plan from WP starts at.");
    auto* plan_from_row = new QHBoxLayout;
    plan_from_row->setContentsMargins(0, 0, 0, 0);
    plan_from_row->setSpacing(2);
    plan_from_row->addWidget(plan_from_spin_);
    plan_from_row->addWidget(plan_from_button_, 1);
    auto* pause_resume_row = new QVBoxLayout;
    pause_resume_row->setContentsMargins(0, 0, 0, 0);
    pause_resume_row->setSpacing(2);

    // Robot readiness banner, latest escalation and mission-BT start/abort:
    // pinned above Pause so they are always in view. All hidden until the
    // RViz config names a topic / enables the BT buttons (see load()).
    robot_ready_label_ = new QLabel("READINESS: waiting");
    robot_ready_label_->setAlignment(Qt::AlignCenter);
    robot_ready_label_->setMinimumHeight(44);
    robot_ready_label_->setStyleSheet(
        "QLabel { font-weight: bold; font-size: 20px; background-color: #4a4a4a; color: white; }");
    robot_ready_label_->setVisible(false);
    robot_ready_reasons_label_ = new QLabel;
    robot_ready_reasons_label_->setWordWrap(true);
    robot_ready_reasons_label_->setMaximumHeight(140);
    robot_ready_reasons_label_->setVisible(false);
    escalation_frame_ = new QFrame;
    escalation_frame_->setStyleSheet(
        "QFrame { background-color: #b71c1c; border-radius: 4px; }"
        "QLabel { color: white; background-color: transparent; }");
    auto* escalation_layout = new QVBoxLayout;
    escalation_layout->setContentsMargins(6, 4, 6, 4);
    escalation_label_ = new QLabel;
    escalation_label_->setWordWrap(true);
    escalation_label_->setTextFormat(Qt::RichText);
    escalation_ack_button_ = new QPushButton("Acknowledge (hide)");
    escalation_ack_button_->setToolTip(
        "Hide this escalation. A new escalation shows the box again.\n"
        "The rover stays stopped until a mission is started again.");
    escalation_label_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    escalation_label_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    // the message can be long (details, everything tried, hint): its own
    // scroll area with a guaranteed height, so the widgets below cannot
    // squeeze it; "Show full message" opens it in a separate window
    auto* escalation_scroll = new QScrollArea;
    escalation_scroll->setWidgetResizable(true);
    escalation_scroll->setFrameShape(QFrame::NoFrame);
    escalation_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    escalation_scroll->setMinimumHeight(170);
    escalation_scroll->setMaximumHeight(320);
    escalation_scroll->setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }");
    escalation_scroll->setWidget(escalation_label_);
    escalation_full_button_ = new QPushButton("Show full message");
    auto* escalation_buttons = new QHBoxLayout;
    escalation_buttons->addWidget(escalation_full_button_);
    escalation_buttons->addWidget(escalation_ack_button_);
    escalation_layout->addWidget(escalation_scroll);
    escalation_layout->addLayout(escalation_buttons);
    escalation_frame_->setLayout(escalation_layout);
    escalation_frame_->setVisible(false);
    now_label_ = new QLabel("Now: Idle.");
    now_label_->setWordWrap(true);
    now_label_->setStyleSheet("QLabel { font-weight: bold; font-size: 15px; padding: 3px; }");

    // ---- Go to pose: one goal, one path, driven directly by the path follower
    auto* goal_group = new QGroupBox("Go to pose");
    auto* goal_box = new QVBoxLayout;
    goal_box->setContentsMargins(6, 4, 6, 6);
    goal_box->setSpacing(3);
    auto* goal_tool_label = new QLabel("Tool \"Go To Pose\": click a goal. One path, driven directly.");
    goal_tool_label->setWordWrap(true);
    goal_state_label_ = new QLabel("Path: none.");
    goal_state_label_->setWordWrap(true);
    auto* goal_grid = new QGridLayout;
    goal_grid->setSpacing(3);
    goal_grid->addWidget(execute_path_button_, 0, 0);
    goal_grid->addWidget(pause_button_, 0, 1);
    goal_grid->addWidget(resume_button_, 0, 2);
    goal_grid->addWidget(stop_button_, 1, 0);
    goal_grid->addWidget(replan_button_, 1, 1);
    goal_grid->addWidget(discard_path_button_, 1, 2);
    goal_box->addWidget(goal_tool_label);
    goal_box->addWidget(goal_state_label_);
    goal_box->addLayout(goal_grid);
    goal_group->setLayout(goal_box);

    // ---- Mission (behaviour tree): the queued waypoints as one mission
    bt_row_ = new QGroupBox("Mission (behaviour tree)");
    auto* bt_box = new QVBoxLayout;
    bt_box->setContentsMargins(6, 4, 6, 6);
    bt_box->setSpacing(3);
    auto* mission_tool_label = new QLabel(
        "Tool \"Add Mission Waypoint\": queue waypoints, then start. The mission handles blocked paths by itself.");
    mission_tool_label->setWordWrap(true);
    bt_start_button_ = new QPushButton("Start mission");
    mission_pause_button_ = new QPushButton("Pause mission");
    mission_pause_button_->setToolTip(
        "Hold the path the mission is driving right now. The mission stays alive;\n"
        "Resume mission lets it carry on.");
    // one \"go on\" button: Resume mission after a pause, Continue mission after an abort or a failure
    bt_continue_button_ = new QPushButton("Resume mission");
    bt_abort_button_ = new QPushButton("ABORT MISSION");
    bt_abort_button_->setToolTip("Cancel the running mission: the mission tree halts and the rover stops.");
    cell(bt_start_button_, green);
    cell(mission_pause_button_, orange);
    cell(bt_continue_button_, blue);
    cell(bt_abort_button_, red);
    cell(clear_waypoints_button_, nullptr);
    bt_progress_label_ = new QLabel("Waypoints: none queued");
    mission_hint_label_ = new QLabel;
    mission_hint_label_->setWordWrap(true);
    bt_status_label_ = new QLabel("Mission (BT): idle");
    bt_status_label_->setWordWrap(true);
    auto* bt_layout = new QGridLayout;
    bt_layout->setSpacing(3);
    bt_layout->addWidget(bt_start_button_, 0, 0);
    bt_layout->addWidget(mission_pause_button_, 0, 1);
    bt_layout->addWidget(bt_continue_button_, 0, 2);
    bt_layout->addWidget(bt_abort_button_, 1, 0);
    bt_layout->addWidget(clear_waypoints_button_, 1, 2);
    for (int column = 0; column < 3; ++column)
    {
        goal_grid->setColumnStretch(column, 1);
        bt_layout->setColumnStretch(column, 1);
    }
    bt_box->addWidget(mission_tool_label);
    bt_box->addWidget(bt_progress_label_);
    bt_box->addWidget(mission_hint_label_);
    bt_box->addLayout(bt_layout);
    bt_box->addWidget(bt_status_label_);
    bt_row_->setLayout(bt_box);

    // ---- Mission waypoints: everything that edits the queue, first thing in the scroll area
    auto* waypoints_group = new QGroupBox("Mission waypoints");
    auto* waypoints_box = new QVBoxLayout;
    auto* waypoint_edit_row = new QHBoxLayout;
    waypoint_edit_row->addWidget(undo_waypoint_button_);
    waypoint_edit_row->addWidget(reverse_waypoints_button_);
    auto* mission_file_row = new QHBoxLayout;
    mission_file_row->addWidget(save_mission_button_);
    mission_file_row->addWidget(load_mission_button_);
    waypoints_box->addLayout(waypoint_edit_row);
    waypoints_box->addLayout(wp_row);
    waypoints_box->addLayout(plan_from_row);
    waypoints_box->addWidget(pause_at_wp_check_);
    waypoints_box->addLayout(mission_file_row);
    waypoints_box->addWidget(return_group);
    waypoints_group->setLayout(waypoints_box);
    layout->insertWidget(0, waypoints_group);

    pause_resume_row->addWidget(robot_ready_label_);
    pause_resume_row->addWidget(robot_ready_reasons_label_);
    // what the planner last did or said: at the top (operator request, 2026-12-10)
    pause_resume_row->addWidget(status_heading);
    pause_resume_row->addWidget(status_label_);
    pause_resume_row->addWidget(escalation_frame_);
    pause_resume_row->addWidget(now_label_);
    pause_resume_row->addWidget(goal_group);
    pause_resume_row->addWidget(bt_row_);
    // The whole panel scrolls as one (operator request, 2026-12-10): with the two driving sections
    // pinned, the part below them was left with a strip a few lines high.
    layout->insertLayout(0, pause_resume_row);
    auto* outer = new QVBoxLayout;
    outer->setContentsMargins(0, 0, 0, 0);
    outer->addWidget(scroll);
    setLayout(outer);

    connect(stop_button_, &QPushButton::clicked, this, &OperatorPanel::onStopExecution);
    connect(pause_button_, &QPushButton::clicked, this, &OperatorPanel::onPauseExecution);
    connect(mission_pause_button_, &QPushButton::clicked, this, &OperatorPanel::onPauseExecution);
    connect(resume_button_, &QPushButton::clicked, this, &OperatorPanel::onResumeExecution);
    connect(recover_button_, &QPushButton::clicked, this, &OperatorPanel::onRecoverMission);
    connect(replan_button_, &QPushButton::clicked, this, &OperatorPanel::onReplanMission);
    connect(plan_from_button_, &QPushButton::clicked, this, &OperatorPanel::onPlanFromWaypoint);
    connect(execute_path_button_, &QPushButton::clicked, this, &OperatorPanel::onExecutePath);
    connect(discard_path_button_, &QPushButton::clicked, this, &OperatorPanel::onDiscardPath);
    connect(delete_waypoint_button_, &QPushButton::clicked, this, &OperatorPanel::onDeleteWaypoint);
    connect(truncate_waypoints_button_, &QPushButton::clicked, this, &OperatorPanel::onTruncateWaypoints);
    connect(truncate_before_button_, &QPushButton::clicked, this, &OperatorPanel::onTruncateWaypointsBefore);
    connect(delete_zone_button_, &QPushButton::clicked, this, &OperatorPanel::onDeleteZone);
    connect(plan_return_button_, &QPushButton::clicked, this, &OperatorPanel::onPlanReturn);
    connect(return_mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &OperatorPanel::onReturnModeChanged);
    connect(clear_waypoints_button_, &QPushButton::clicked, this, &OperatorPanel::onClearWaypoints);
    connect(undo_waypoint_button_, &QPushButton::clicked, this, &OperatorPanel::onUndoWaypoint);
    connect(reverse_waypoints_button_, &QPushButton::clicked, this, &OperatorPanel::onReverseWaypoints);
    connect(clear_zones_button_, &QPushButton::clicked, this, &OperatorPanel::onClearZones);
    connect(undo_zone_button_, &QPushButton::clicked, this, &OperatorPanel::onUndoZone);
    connect(save_map_button_, &QPushButton::clicked, this, &OperatorPanel::onSaveMap);
    connect(republish_maps_button_, &QPushButton::clicked, this, &OperatorPanel::onRepublishMaps);
    connect(regenerate_maps_button_, &QPushButton::clicked, this, &OperatorPanel::onRegenerateMaps);
    connect(recalibrate_height_button_, &QPushButton::clicked, this, [this]() {
        callTrigger(recalibrate_height_client_, "Recalibrate height");
    });
    connect(clear_executed_path_button_, &QPushButton::clicked, this, [this]() {
        callTrigger(clear_executed_path_client_, "Clear executed path");
    });
    connect(calibrate_geometry_button_, &QPushButton::clicked, this, [this]() {
        callTrigger(calibrate_geometry_client_, "Calibrate geometry");
    });
    connect(mls_delete_button_, &QPushButton::clicked, this, [this]() { onDeleteMlsPatches(); });
    connect(mls_fill_button_, &QPushButton::clicked, this, [this]() { onFillPlane(); });
    connect(regen_travmap_button_, &QPushButton::clicked, this, [this]() {
        callTrigger(regen_travmap_client_, "Regenerate trav map");
    });
    connect(groom_top_spin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) {
        if (!planner_param_client_ || !planner_param_client_->service_is_ready()){
            setStatusText("Groom ceiling: planner parameter service unavailable.");
            return;
        }
        const double v = groom_top_spin_->value();
        planner_param_client_->set_parameters(
            {rclcpp::Parameter("groom_delete_top", v)},
            [this, v, guard = QPointer<OperatorPanel>(this)](
                std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> future)
            {
                if (!guard){
                    return;
                }
                const auto results = future.get();
                const bool ok = !results.empty() && results[0].successful;
                QMetaObject::invokeMethod(this, [this, v, ok]() {
                    setStatusText(ok
                        ? QString("Groom ceiling set to %1 m").arg(v, 0, 'f', 1)
                        : QString("Groom ceiling REJECTED by the planner (old build running?)"));
                }, Qt::QueuedConnection);
            });
    });
    connect(groom_margin_spin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) {
        if (!planner_param_client_ || !planner_param_client_->service_is_ready()){
            setStatusText("Groom margin: planner parameter service unavailable.");
            return;
        }
        const double v = groom_margin_spin_->value();
        planner_param_client_->set_parameters(
            {rclcpp::Parameter("groom_margin", v)},
            [this, v, guard = QPointer<OperatorPanel>(this)](
                std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> future)
            {
                if (!guard){
                    return;
                }
                const auto results = future.get();
                const bool ok = !results.empty() && results[0].successful;
                QMetaObject::invokeMethod(this, [this, v, ok]() {
                    setStatusText(ok
                        ? QString("Groom margin set to %1 m").arg(v, 0, 'f', 2)
                        : QString("Groom margin REJECTED by the planner (old build running?)"));
                }, Qt::QueuedConnection);
            });
    });
    connect(groom_check_, &QCheckBox::toggled, this, [this](bool checked) {
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = checked;
        if (set_groom_client_->service_is_ready()){
            set_groom_client_->async_send_request(request);
        } else {
            setStatusText("Grooming service unavailable (planner not running?)");
        }
    });
    connect(auto_plan_check_, &QCheckBox::toggled, this, [this](bool checked) {
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = checked;
        if (set_auto_plan_client_->service_is_ready()){
            set_auto_plan_client_->async_send_request(request);
        } else {
            setStatusText("Auto-plan service unavailable (planner not running?)");
        }
    });
    connect(pause_at_wp_check_, &QCheckBox::toggled, this, [this](bool checked) {
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = checked;
        if (set_pause_at_wp_client_->service_is_ready()){
            set_pause_at_wp_client_->async_send_request(request);
        } else {
            setStatusText("Pause-at-waypoints service unavailable (follower not running?)");
        }
    });
    connect(record_bag_button_, &QPushButton::clicked, this, [this](bool checked) {
        // The latched status topic is the truth; the check state follows it.
        callTrigger(checked ? start_bag_client_ : stop_bag_client_,
                    checked ? "Start bag recording" : "Stop bag recording");
    });
    connect(update_footprint_button_, &QPushButton::clicked, this, [this]() {
        callTrigger(update_footprint_client_, "Update footprint");
    });
    connect(bt_start_button_, &QPushButton::clicked, this, &OperatorPanel::onStartBtMission);
    connect(bt_continue_button_, &QPushButton::clicked, this, &OperatorPanel::onContinueBtMission);
    connect(bt_abort_button_, &QPushButton::clicked, this, &OperatorPanel::onAbortBtMission);
    connect(escalation_full_button_, &QPushButton::clicked, this, [this]() {
        auto* dialog = new QDialog(this);
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        dialog->setWindowTitle("Mission escalation");
        dialog->resize(700, 500);
        auto* text = new QTextBrowser;
        text->setHtml(escalation_full_text_);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close);
        connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::close);
        auto* layout = new QVBoxLayout;
        layout->addWidget(text);
        layout->addWidget(buttons);
        dialog->setLayout(layout);
        dialog->show();
    });
    connect(escalation_ack_button_, &QPushButton::clicked, this, [this]() {
        escalation_acknowledged_stamp_ = escalation_shown_stamp_;
        escalation_frame_->setVisible(false);
    });
    // A latched readiness message stays on screen when its publisher dies;
    // mark it stale after a few seconds without an update.
    robot_readiness_timer_ = new QTimer(this);
    connect(robot_readiness_timer_, &QTimer::timeout, this, &OperatorPanel::checkRobotReadinessAge);
    robot_readiness_timer_->start(1000);
    connect(save_mission_button_, &QPushButton::clicked, this, &OperatorPanel::onSaveMission);
    connect(load_mission_button_, &QPushButton::clicked, this, &OperatorPanel::onLoadMission);
    connect(refresh_controllers_button_, &QPushButton::clicked, this,
            &OperatorPanel::refreshControllers);
    connect(nav_controllers_button_, &QPushButton::clicked, this, [this]() {
        switchControllers(navigation_controllers_, {}, "Enable navigation controllers");
    });
    updateExecuteEnabled();
}

OperatorPanel::~OperatorPanel() = default;

void OperatorPanel::onInitialize()
{
    node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

    // Matches the transient_local publisher in the planner node, so the panel
    // shows the current state immediately after being opened.
    status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/ugv_nav4d_ros2/status", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg)
        {
            setStatusText(QString::fromStdString(msg->data));
        });
    execution_status_sub_ = node_->create_subscription<ugv_nav4d_ros2::msg::MissionStatus>(
        "/ugv_nav4d_ros2/execution_status", rclcpp::QoS(1).transient_local(),
        [this](const ugv_nav4d_ros2::msg::MissionStatus::SharedPtr msg)
        {
            const QString segment_status =
                msg->current_segment == 0 && msg->total_segments > 0
                    ? QString("Not started — %1 segment%2")
                        .arg(msg->total_segments)
                        .arg(msg->total_segments == 1 ? "" : "s")
                    : QString("%1/%2").arg(msg->current_segment).arg(msg->total_segments);
            const QString text = QString("Execution: %1 — %2 [%3], %4 m remaining")
                .arg(QString::fromStdString(msg->state_name))
                .arg(QString::fromStdString(msg->summary))
                .arg(segment_status)
                .arg(msg->distance_remaining, 0, 'f', 1);
            QMetaObject::invokeMethod(this, [this, text, state = msg->state,
                                                   can_resume = msg->can_resume,
                                                   distance = static_cast<double>(msg->distance_remaining)]() {
                distance_remaining_ = distance;
                execution_label_->setText(text);
                execution_label_->setToolTip(text);
                execution_state_ = state;
                execution_can_resume_ = can_resume;
                updateExecuteEnabled();
            }, Qt::QueuedConnection);
        });
    // Latched planner truth "a fresh, not-yet-executed preview exists". Drives
    // the Execute button's meaning: with a preview Execute promotes it; without
    // one it acts as Resume (see onExecutePath).
    preview_pending_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/ugv_nav4d_ros2/preview_pending", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
            QMetaObject::invokeMethod(this, [this, pending = msg->data]() {
                preview_pending_ = pending;
                updateExecuteEnabled();
            }, Qt::QueuedConnection);
        });
    route_risk_sub_ = node_->create_subscription<ugv_nav4d_ros2::msg::RouteRisk>(
        "/ugv_nav4d_ros2/route_risk", rclcpp::QoS(1).transient_local(),
        [this](const ugv_nav4d_ros2::msg::RouteRisk::SharedPtr msg)
        {
            const QString text = "Route risk: " + QString::fromStdString(msg->summary);
            QMetaObject::invokeMethod(this, [this, text, valid = msg->valid]() {
                risk_label_->setText(text);
                risk_label_->setToolTip(text);
                route_ready_ = valid;
                updateExecuteEnabled();
            }, Qt::QueuedConnection);
        });
    system_health_sub_ = node_->create_subscription<ugv_nav4d_ros2::msg::SystemHealth>(
        "/ugv_nav4d_ros2/system_health", 10,
        [this](const ugv_nav4d_ros2::msg::SystemHealth::SharedPtr msg)
        {
            const QString text = "System health: " + QString::fromStdString(msg->summary);
            QVector<ReadinessItem> items;
            const size_t count = std::min({
                msg->readiness_names.size(),
                msg->readiness_levels.size(),
                msg->readiness_messages.size()});
            for (size_t i = 0; i < count; ++i) {
                items.append({QString::fromStdString(msg->readiness_names[i]),
                              msg->readiness_levels[i],
                              QString::fromStdString(msg->readiness_messages[i])});
            }
            QMetaObject::invokeMethod(this, [this, text, items]() {
                // The label itself is rebuilt from the CHECKED readiness items
                // in rebuildReadinessLabel(); the unfiltered node-side summary
                // is kept for the tooltip only.
                health_node_summary_ = text;
                for (const auto& item : items) {
                    ensureReadinessCheckbox(item.name);
                }
                readiness_items_ = items;
                health_received_ = true;
                rebuildReadinessLabel();
                updateExecuteEnabled();
            }, Qt::QueuedConnection);
        });
    deviation_text_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/follow_path_client/deviation_text", 10,
        [this](const std_msgs::msg::String::SharedPtr msg)
        {
            const QString text = "Deviation: " + QString::fromStdString(msg->data);
            // color from "value / limit": green in the OK band, orange when
            // past half the limit, red at breach
            float value = 0.0f;
            float limit = 0.0f;
            QString style;
            if (std::sscanf(msg->data.c_str(), "%f / %f", &value, &limit) == 2 &&
                limit > 0.0f)
            {
                const float ratio = value / limit;
                style = ratio >= 1.0f ? "QLabel { color: #e0564f; font-weight: bold; }"
                      : ratio >= 0.5f ? "QLabel { color: #e8a33c; font-weight: bold; }"
                                      : "QLabel { color: #4fc26b; }";
            }
            QMetaObject::invokeMethod(this, [this, text, style]() {
                deviation_label_->setText(text);
                deviation_label_->setStyleSheet(style);
            }, Qt::QueuedConnection);
        });
    footprint_info_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/ugv_nav4d_ros2/footprint_info", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg)
        {
            const QString text = "Footprint: " + QString::fromStdString(msg->data);
            QMetaObject::invokeMethod(this, [this, text]() {
                footprint_label_->setText(text);
                footprint_label_->setToolTip(text);
            }, Qt::QueuedConnection);
        });
    rebuilding_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/ugv_nav4d_ros2/rebuilding", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
            QMetaObject::invokeMethod(this, [this, rebuilding = msg->data]() {
                rebuilding_ = rebuilding;
                for (auto* button : rebuild_sensitive_buttons_){
                    if (button){
                        button->setEnabled(!rebuilding);
                    }
                }
                if (rebuilding){
                    setStatusText("Rebuilding maps and planner... buttons disabled until done.");
                } else {
                    // restore state-dependent enables instead of blanket-on
                    updateExecuteEnabled();
                }
            }, Qt::QueuedConnection);
        });
    waypoint_poses_sub_ = node_->create_subscription<geometry_msgs::msg::PoseArray>(
        "/ugv_nav4d_ros2/waypoint_poses", rclcpp::QoS(1).transient_local(),
        [this](const geometry_msgs::msg::PoseArray::SharedPtr msg)
        {
            const int count = static_cast<int>(msg->poses.size());
            QMetaObject::invokeMethod(this, [this, count, queue = *msg]() {
                waypoint_queue_ = queue;
                // Only meaningful for waypoint routes: no queue, no toggle.
                pause_at_wp_check_->setEnabled(count > 0);
                if (count == 0){
                    pause_at_wp_check_->setToolTip(
                        "Add at least one waypoint first; a plain single-goal "
                        "route has nothing to pause at.");
                }
                // Deliberately NOT clamping the spin box maximum to the queue
                // size: the count can lag over the bridge and fighting the
                // operator's typing is worse than the planner's own clear
                // out-of-range reply ("Waypoint 200 does not exist (20
                // queued)."). The count only gates whether the waypoint
                // actions are meaningful at all.
                waypoint_count_ = count;
                updateExecuteEnabled();
                updateBtButtons();
            }, Qt::QueuedConnection);
        });
    waypoints_done_sub_ = node_->create_subscription<std_msgs::msg::UInt32>(
        "/ugv_nav4d_ros2/waypoints_done", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::UInt32::SharedPtr msg)
        {
            const int done = static_cast<int>(msg->data);
            QMetaObject::invokeMethod(this, [this, done]() {
                waypoints_done_ = done;
                updateBtButtons();
            }, Qt::QueuedConnection);
        });
    pause_at_wp_state_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/follow_path_client/pause_at_waypoints", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
            QMetaObject::invokeMethod(this, [this, on = msg->data]() {
                // Follow the follower's latched truth without re-triggering
                // the service call.
                QSignalBlocker block(pause_at_wp_check_);
                pause_at_wp_check_->setChecked(on);
            }, Qt::QueuedConnection);
        });
    auto_plan_state_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/ugv_nav4d_ros2/auto_plan", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
            QMetaObject::invokeMethod(this, [this, on = msg->data]() {
                // Follow the planner's latched truth without re-triggering
                // the service call.
                QSignalBlocker block(auto_plan_check_);
                auto_plan_check_->setChecked(on);
            }, Qt::QueuedConnection);
        });
    groom_state_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/ugv_nav4d_ros2/groom_under_robot", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool::SharedPtr msg)
        {
            QMetaObject::invokeMethod(this, [this, on = msg->data]() {
                QSignalBlocker block(groom_check_);
                groom_check_->setChecked(on);
            }, Qt::QueuedConnection);
        });
    applyCmdVelTopic(cmd_vel_topic_);
    bag_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/ugv_nav4d_ros2/bag_recorder_status", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg)
        {
            const bool recording = msg->data.rfind("RECORDING", 0) == 0;
            const QString text = "Bag: " + QString::fromStdString(msg->data);
            QMetaObject::invokeMethod(this, [this, text, recording]() {
                bag_label_->setText(text);
                bag_label_->setStyleSheet(recording
                    ? "QLabel { color: #e0564f; font-weight: bold; }" : "");
                record_bag_button_->setChecked(recording);
                record_bag_button_->setText(recording
                    ? "\u25A0 Stop nav bag" : "\u25CF Record nav bag");
                record_bag_button_->setStyleSheet(recording
                    ? "QPushButton { font-weight: bold; background-color: #b71c1c; color: white; }"
                    : "");
            }, Qt::QueuedConnection);
        });
    height_info_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/ugv_nav4d_ros2/height_info", 10,
        [this](const std_msgs::msg::String::SharedPtr msg)
        {
            const QString text = "Height: " + QString::fromStdString(msg->data);
            QString style;
            if (msg->data.find("INVALID") != std::string::npos){
                style = "QLabel { color: #e0564f; font-weight: bold; }";
            } else if (msg->data.find("check height") != std::string::npos){
                style = "QLabel { color: #e8a33c; font-weight: bold; }";
            } else if (msg->data.find("(ok)") != std::string::npos){
                style = "QLabel { color: #4fc26b; }";
            }
            QMetaObject::invokeMethod(this, [this, text, style]() {
                height_label_->setText(text);
                height_label_->setStyleSheet(style);
            }, Qt::QueuedConnection);
        });
    inspection_result_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/ugv_nav4d_ros2/inspection_result", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg)
        {
            const QString text = "Inspection: " + QString::fromStdString(msg->data);
            QMetaObject::invokeMethod(inspection_label_,
                [label = inspection_label_, text]() { label->setText(text); label->setToolTip(text); },
                Qt::QueuedConnection);
        });

    stop_execution_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/stop_execution");
    pause_execution_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/pause_execution");
    resume_execution_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/resume_execution");
    replan_mission_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/replan_current_mission");
    native_recovery_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/recover_out_of_obstacle");
    execute_path_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/execute_path");
    discard_path_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/discard_path");
    edit_waypoint_client_ = node_->create_client<ugv_nav4d_ros2::srv::EditWaypoint>("/ugv_nav4d_ros2/edit_waypoint");
    delete_zone_client_ = node_->create_client<ugv_nav4d_ros2::srv::DeleteForbiddenZone>("/ugv_nav4d_ros2/delete_forbidden_zone");
    plan_return_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/plan_return");
    set_return_forward_client_ = node_->create_client<std_srvs::srv::SetBool>("/ugv_nav4d_ros2/set_return_forward");
    clear_waypoints_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/clear_waypoints");
    remove_last_waypoint_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/remove_last_waypoint");
    reverse_waypoints_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/reverse_waypoints");
    clear_zones_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/clear_forbidden_zones");
    undo_zone_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/remove_last_forbidden_zone");
    save_map_client_ = node_->create_client<ugv_nav4d_ros2::srv::MissionFile>("/ugv_nav4d_ros2/save_mls_map");
    map_publish_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/map_publish");
    regenerate_maps_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/regenerate_maps");
    update_footprint_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/update_footprint");
    recalibrate_height_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/recalibrate_height");
    set_pause_at_wp_client_ = node_->create_client<std_srvs::srv::SetBool>("/ugv_nav4d_ros2/set_pause_at_waypoints");
    set_auto_plan_client_ = node_->create_client<std_srvs::srv::SetBool>("/ugv_nav4d_ros2/set_auto_plan");
    set_groom_client_ = node_->create_client<std_srvs::srv::SetBool>("/ugv_nav4d_ros2/set_groom_under_robot");
    planner_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/ugv_nav4d_ros2");
    // Seed the spinbox with the planner's current value once it is reachable.
    planner_param_client_->wait_for_service(std::chrono::seconds(0));
    planner_param_client_->get_parameters({"groom_delete_top", "groom_margin"},
        [this, guard = QPointer<OperatorPanel>(this)](
            std::shared_future<std::vector<rclcpp::Parameter>> future)
        {
            if (!guard){
                return;
            }
            const auto params = future.get();
            if (params.size() >= 2){
                QMetaObject::invokeMethod(this,
                    [this, top = params[0].as_double(), margin = params[1].as_double()]() {
                        QSignalBlocker block_top(groom_top_spin_);
                        groom_top_spin_->setValue(top);
                        QSignalBlocker block_margin(groom_margin_spin_);
                        groom_margin_spin_->setValue(margin);
                    }, Qt::QueuedConnection);
            }
        });
    clear_executed_path_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/clear_executed_path");
    calibrate_geometry_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/calibrate_geometry");
    mls_delete_client_ = node_->create_client<ugv_nav4d_ros2::srv::DeleteMlsPatches>("/ugv_nav4d_ros2/mls_delete_last_zone");
    mls_fill_client_ = node_->create_client<ugv_nav4d_ros2::srv::SetFillPlane>("/ugv_nav4d_ros2/mls_fill_last_zone");
    regen_travmap_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/regenerate_travmap");
    start_bag_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/start_bag_recording");
    stop_bag_client_ = node_->create_client<std_srvs::srv::Trigger>("/ugv_nav4d_ros2/stop_bag_recording");
    save_mission_client_ = node_->create_client<ugv_nav4d_ros2::srv::MissionFile>("/ugv_nav4d_ros2/save_mission");
    load_mission_client_ = node_->create_client<ugv_nav4d_ros2::srv::MissionFile>("/ugv_nav4d_ros2/load_mission");

    applyControllerManager(controller_manager_);
    applyNavigationControllers(navigation_controllers_);
    applyReadinessTopic(readiness_topic_);
    applyEscalationTopic(escalation_topic_);
    applyBtMission(bt_mission_enabled_, bt_action_name_);
    // Controllers are queried ON DEMAND only (Refresh button, and after a
    // switch request): a periodic ListControllers poll would cost a service
    // round-trip over the WiFi hop every few seconds for information the
    // operator rarely watches.

    // Robot-specific panel settings from the planner's operator_panel.*
    // parameters; retried until the planner answers once (it may start after
    // RViz). A planner without these parameters leaves the defaults.
    panel_param_timer_ = new QTimer(this);
    connect(panel_param_timer_, &QTimer::timeout, this, &OperatorPanel::requestPanelParameters);
    panel_param_timer_->start(3000);
    requestPanelParameters();
}

void OperatorPanel::requestPanelParameters()
{
    if (panel_parameters_received_)
    {
        panel_param_timer_->stop();
        return;
    }
    if (!planner_param_client_ || !planner_param_client_->service_is_ready())
    {
        return;
    }
    planner_param_client_->get_parameters(
        {"operator_panel.controller_manager", "operator_panel.navigation_controllers",
         "operator_panel.cmd_vel_topic"},
        [this, guard = QPointer<OperatorPanel>(this)](
            std::shared_future<std::vector<rclcpp::Parameter>> future)
        {
            if (!guard)
            {
                return;
            }
            std::vector<rclcpp::Parameter> params;
            try
            {
                params = future.get();
            }
            catch (const std::exception&)
            {
                return;
            }
            // Any answer (even an empty one from a planner that does not
            // declare these parameters) ends the polling.
            QString manager;
            QStringList controllers;
            QString cmd_vel;
            bool has_manager = false;
            bool has_controllers = false;
            bool has_cmd_vel = false;
            for (const auto& param : params)
            {
                if (param.get_name() == "operator_panel.controller_manager" &&
                    param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                {
                    manager = QString::fromStdString(param.as_string());
                    has_manager = true;
                }
                else if (param.get_name() == "operator_panel.navigation_controllers" &&
                         param.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
                {
                    for (const auto& name : param.as_string_array())
                    {
                        controllers.append(QString::fromStdString(name));
                    }
                    has_controllers = true;
                }
                else if (param.get_name() == "operator_panel.cmd_vel_topic" &&
                         param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
                {
                    cmd_vel = QString::fromStdString(param.as_string());
                    has_cmd_vel = true;
                }
            }
            QMetaObject::invokeMethod(this,
                [this, manager, controllers, cmd_vel, has_manager, has_controllers, has_cmd_vel]() {
                    panel_parameters_received_ = true;
                    if (panel_param_timer_)
                    {
                        panel_param_timer_->stop();
                    }
                    if (has_manager && !controller_manager_from_config_)
                    {
                        applyControllerManager(manager);
                    }
                    if (has_controllers && !navigation_controllers_from_config_)
                    {
                        applyNavigationControllers(controllers);
                    }
                    if (has_cmd_vel && !cmd_vel_topic_from_config_)
                    {
                        applyCmdVelTopic(cmd_vel);
                    }
                }, Qt::QueuedConnection);
        });
}

void OperatorPanel::applyControllerManager(const QString& controller_manager)
{
    QString manager = controller_manager.trimmed();
    while (manager.size() > 1 && manager.endsWith('/'))
    {
        manager.chop(1);
    }
    controller_manager_ = manager;
    if (!node_)
    {
        return;  // clients are created in onInitialize
    }
    if (manager.isEmpty())
    {
        list_controllers_client_.reset();
        switch_controller_client_.reset();
        controllers_status_label_->setText("Controller switching disabled (no controller_manager configured).");
        refresh_controllers_button_->setEnabled(false);
    }
    else
    {
        try
        {
            list_controllers_client_ = node_->create_client<controller_manager_msgs::srv::ListControllers>(
                (manager + "/list_controllers").toStdString());
            switch_controller_client_ = node_->create_client<controller_manager_msgs::srv::SwitchController>(
                (manager + "/switch_controller").toStdString());
            controllers_status_label_->setText(
                QString("%1: press Refresh to query controllers").arg(manager));
            refresh_controllers_button_->setEnabled(true);
        }
        catch (const std::exception& e)
        {
            list_controllers_client_.reset();
            switch_controller_client_.reset();
            controllers_status_label_->setText(
                QString("Invalid controller_manager \"%1\": %2").arg(manager, e.what()));
            refresh_controllers_button_->setEnabled(false);
        }
    }
    // Checkboxes of the previous controller_manager are stale.
    for (auto it = controller_checks_.begin(); it != controller_checks_.end(); ++it)
    {
        controllers_layout_->removeWidget(it.value());
        it.value()->deleteLater();
    }
    controller_checks_.clear();
    applyNavigationControllers(navigation_controllers_);
}

void OperatorPanel::applyNavigationControllers(const QStringList& controllers)
{
    navigation_controllers_.clear();
    for (const auto& name : controllers)
    {
        if (!name.trimmed().isEmpty())
        {
            navigation_controllers_.append(name.trimmed());
        }
    }
    const bool usable = !navigation_controllers_.isEmpty() && !controller_manager_.isEmpty();
    nav_controllers_button_->setEnabled(usable);
    nav_controllers_button_->setToolTip(usable
        ? QString("Activate %1 in one switch (also done automatically on Execute/Resume/Start mission (BT)).")
              .arg(navigation_controllers_.join(", "))
        : QString("No navigation controllers configured (operator_panel.navigation_controllers)."));
}

void OperatorPanel::applyCmdVelTopic(const QString& topic)
{
    cmd_vel_topic_ = topic.trimmed();
    if (!node_)
    {
        return;
    }
    cmd_vel_sub_.reset();
    if (cmd_vel_topic_.isEmpty())
    {
        cmd_vel_label_->setText("cmd_vel: (no topic configured)");
        return;
    }
    cmd_vel_label_->setText(QString("cmd_vel (%1): (none)").arg(cmd_vel_topic_));
    try
    {
        cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic_.toStdString(), rclcpp::QoS(10),
            [this](const geometry_msgs::msg::Twist::SharedPtr msg)
            {
                const QString text = QString("cmd_vel: %1 m/s | %2 rad/s")
                    .arg(msg->linear.x, 0, 'f', 2)
                    .arg(msg->angular.z, 0, 'f', 2);
                QMetaObject::invokeMethod(this, [this, text]() {
                    cmd_vel_label_->setText(text);
                }, Qt::QueuedConnection);
            });
    }
    catch (const std::exception& e)
    {
        cmd_vel_label_->setText(QString("cmd_vel: invalid topic \"%1\": %2").arg(cmd_vel_topic_, e.what()));
    }
}

void OperatorPanel::setStatusText(const QString& text)
{
    // Subscription and service callbacks run on the ROS spin thread; Qt widgets
    // must only be touched from the GUI thread.
    QMetaObject::invokeMethod(status_label_, [label = status_label_, text]()
    {
        label->setText(text);
        label->setToolTip(text);
    }, Qt::QueuedConnection);
}

QCheckBox* OperatorPanel::ensureReadinessCheckbox(const QString& name)
{
    const auto existing = readiness_checks_.find(name);
    if (existing != readiness_checks_.end())
    {
        return existing.value();
    }
    auto* box = new QCheckBox(name);
    box->setChecked(saved_check_states_.value(name, true));
    box->setToolTip(QString("Checked: an ERROR on \"%1\" blocks Execute. "
                            "Unchecked: this check is ignored for gating.").arg(name));
    const int position = readiness_checks_.size();
    checks_layout_->addWidget(box, position / 2, position % 2);
    readiness_checks_.insert(name, box);
    connect(box, &QCheckBox::toggled, this, [this](bool) {
        rebuildReadinessLabel();
        updateExecuteEnabled();
        Q_EMIT configChanged();
    });
    return box;
}

bool OperatorPanel::checkedReadinessOk(QString* blocking_check) const
{
    for (const auto& item : readiness_items_)
    {
        if (item.level != ugv_nav4d_ros2::msg::SystemHealth::ERROR)
        {
            continue;
        }
        const auto box = readiness_checks_.constFind(item.name);
        if (box != readiness_checks_.cend() && !box.value()->isChecked())
        {
            continue;
        }
        if (blocking_check)
        {
            *blocking_check = item.name;
        }
        return false;
    }
    return true;
}

void OperatorPanel::rebuildReadinessLabel()
{
    if (!health_received_)
    {
        readiness_label_->setText("Readiness: waiting");
        readiness_label_->setToolTip("Waiting for the first system-health report.");
        readiness_label_->setStyleSheet("QLabel { font-family: monospace; }");
        return;
    }
    QStringList rows;
    QStringList tooltip_rows;
    QStringList entries;
    bool any_error = false;
    bool any_warn = false;
    int ignored = 0;
    for (const auto& item : readiness_items_)
    {
        const auto box = readiness_checks_.constFind(item.name);
        if (box != readiness_checks_.cend() && !box.value()->isChecked())
        {
            ++ignored;
            continue;
        }
        const QString badge =
            item.level == ugv_nav4d_ros2::msg::SystemHealth::OK ? "OK  " :
            item.level == ugv_nav4d_ros2::msg::SystemHealth::WARN ? "WARN" : "ERR ";
        rows << QString("%1  %2").arg(badge, item.name);
        tooltip_rows << QString("%1  %2: %3").arg(badge, item.name, item.message);
        // Every checked item is listed, healthy or not; unchecked ones are
        // omitted entirely.
        entries << QString("%1: %2").arg(item.name, item.message);
        any_error = any_error || item.level == ugv_nav4d_ros2::msg::SystemHealth::ERROR;
        any_warn = any_warn || item.level == ugv_nav4d_ros2::msg::SystemHealth::WARN;
    }
    health_label_->setText(entries.isEmpty()
        ? QString("System health: no checks selected")
        : "System health: " + entries.join("; "));
    health_label_->setToolTip("All checks (node-side): " + health_node_summary_);
    health_label_->setStyleSheet(any_error
        ? "QLabel { color: #c62828; font-weight: bold; }"
        : any_warn
            ? "QLabel { color: #ef6c00; }"
            : "QLabel { color: #2e7d32; }");
    // "ready" mirrors the health part of the Execute gate: no ERROR among the
    // CHECKED items. Unchecked items are hidden here; the gating-checks group
    // below remains the full inventory.
    const bool ready = !any_error;
    QString header = QString("Readiness: %1").arg(ready ? "ready" : "not ready");
    if (ignored > 0)
    {
        header += QString(" (%1 unchecked hidden)").arg(ignored);
    }
    const QString text = rows.isEmpty() ? header : header + '\n' + rows.join('\n');
    readiness_label_->setText(text);
    readiness_label_->setToolTip(
        tooltip_rows.isEmpty() ? text : header + '\n' + tooltip_rows.join('\n'));
    readiness_label_->setStyleSheet(ready
        ? "QLabel { color: #2e7d32; font-family: monospace; }"
        : "QLabel { color: #c62828; font-family: monospace; }");
}

void OperatorPanel::refreshControllers()
{
    if (!list_controllers_client_)
    {
        return;
    }
    if (!list_controllers_client_->service_is_ready())
    {
        controllers_status_label_->setText(
            QString("controller_manager unavailable (%1)").arg(controller_manager_));
        for (auto it = controller_checks_.cbegin(); it != controller_checks_.cend(); ++it)
        {
            it.value()->setEnabled(false);
        }
        return;
    }
    auto request = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
    list_controllers_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            const auto& response = future.get();
            QVector<QPair<QString, QString>> states;
            for (const auto& controller : response->controller)
            {
                states.append({QString::fromStdString(controller.name),
                               QString::fromStdString(controller.state)});
            }
            QMetaObject::invokeMethod(this, [this, states]() {
                applyControllerStates(states);
            }, Qt::QueuedConnection);
        });
}

void OperatorPanel::applyControllerStates(const QVector<QPair<QString, QString>>& states)
{
    int active = 0;
    for (const auto& state : states)
    {
        auto it = controller_checks_.find(state.first);
        if (it == controller_checks_.end())
        {
            auto* box = new QCheckBox;
            const int position = controller_checks_.size();
            controllers_layout_->addWidget(box, position / 2, position % 2);
            it = controller_checks_.insert(state.first, box);
            connect(box, &QCheckBox::clicked, this, [this, name = state.first](bool checked) {
                switchControllers(checked ? QStringList{name} : QStringList{},
                                  checked ? QStringList{} : QStringList{name},
                                  (checked ? "Activate " : "Deactivate ") + name);
            });
        }
        QCheckBox* box = it.value();
        // clicked (not toggled) drives the switch, so programmatic state
        // updates here cannot echo back into switch_controller requests.
        box->setChecked(state.second == "active");
        box->setText(QString("%1 [%2]").arg(state.first, state.second));
        // Activation requires the controller to be at least configured;
        // unconfigured/finalized ones need `ros2 control` on the console.
        box->setEnabled(state.second == "active" || state.second == "inactive");
        box->setToolTip(state.second == "unconfigured"
            ? "Unconfigured: load/configure it first (ros2 control set_controller_state)."
            : "Checked = active. Toggle to activate/deactivate via controller_manager.");
        if (state.second == "active")
        {
            ++active;
        }
    }
    controllers_status_label_->setText(
        QString("%1 controller%2, %3 active")
            .arg(states.size()).arg(states.size() == 1 ? "" : "s").arg(active));
}

void OperatorPanel::switchControllers(const QStringList& activate, const QStringList& deactivate,
                                      const QString& actionName)
{
    if (!switch_controller_client_ || !switch_controller_client_->service_is_ready())
    {
        setStatusText(actionName + ": controller_manager unavailable.");
        refreshControllers();
        return;
    }
    auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    for (const auto& name : activate)
    {
        request->activate_controllers.push_back(name.toStdString());
    }
    for (const auto& name : deactivate)
    {
        request->deactivate_controllers.push_back(name.toStdString());
    }
    request->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
    setStatusText(actionName + " requested...");
    switch_controller_client_->async_send_request(request,
        [this, actionName, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            const bool ok = future.get()->ok;
            setStatusText(actionName + (ok ? " done." : " failed (see controller_manager log)."));
            QMetaObject::invokeMethod(this, [this]() { refreshControllers(); },
                                      Qt::QueuedConnection);
        });
}

void OperatorPanel::save(rviz_common::Config config) const
{
    rviz_common::Panel::save(config);
    // Only keys that came from the RViz config are written back, so a config
    // saved without them keeps following the planner's operator_panel.*
    // parameters.
    if (controller_manager_from_config_)
    {
        config.mapSetValue("controller_manager", controller_manager_);
    }
    if (navigation_controllers_from_config_)
    {
        config.mapSetValue("navigation_controllers", navigation_controllers_.join(","));
    }
    if (cmd_vel_topic_from_config_)
    {
        config.mapSetValue("cmd_vel_topic", cmd_vel_topic_);
    }
    // Optional sections: only written when in use, so configs of robots
    // without them stay unchanged.
    if (!readiness_topic_.isEmpty())
    {
        config.mapSetValue("readiness_topic", readiness_topic_);
    }
    if (!escalation_topic_.isEmpty())
    {
        config.mapSetValue("escalation_topic", escalation_topic_);
    }
    if (bt_mission_enabled_)
    {
        config.mapSetValue("enable_bt_mission", true);
    }
    if (bt_action_name_ != "/navigate_through_poses")
    {
        config.mapSetValue("bt_mission_action", bt_action_name_);
    }
    rviz_common::Config checks = config.mapMakeChild("gating_checks");
    for (auto it = readiness_checks_.cbegin(); it != readiness_checks_.cend(); ++it)
    {
        checks.mapSetValue(it.key(), it.value()->isChecked());
    }
}

void OperatorPanel::load(const rviz_common::Config& config)
{
    rviz_common::Panel::load(config);
    // Robot-specific endpoints; these override the planner's operator_panel.*
    // parameters. navigation_controllers is a comma-separated list; an empty
    // value disables the automatic switch (empty controller_manager disables
    // the controllers group entirely).
    QString value;
    if (config.mapGetString("controller_manager", &value))
    {
        controller_manager_from_config_ = true;
        applyControllerManager(value);
    }
    if (config.mapGetString("navigation_controllers", &value))
    {
        navigation_controllers_from_config_ = true;
        applyNavigationControllers(value.split(',', Qt::SkipEmptyParts));
    }
    if (config.mapGetString("cmd_vel_topic", &value))
    {
        cmd_vel_topic_from_config_ = true;
        applyCmdVelTopic(value);
    }
    if (config.mapGetString("readiness_topic", &value))
    {
        applyReadinessTopic(value);
    }
    if (config.mapGetString("escalation_topic", &value))
    {
        applyEscalationTopic(value);
    }
    bool bt_enabled = false;
    QString bt_action = bt_action_name_;
    config.mapGetString("bt_mission_action", &bt_action);
    if (config.mapGetBool("enable_bt_mission", &bt_enabled) || bt_action != bt_action_name_)
    {
        applyBtMission(bt_enabled, bt_action);
    }
    const rviz_common::Config checks = config.mapGetChild("gating_checks");
    if (!checks.isValid())
    {
        return;
    }
    for (auto it = checks.mapIterator(); it.isValid(); it.advance())
    {
        saved_check_states_.insert(it.currentKey(), it.currentChild().getValue().toBool());
    }
    for (auto it = readiness_checks_.cbegin(); it != readiness_checks_.cend(); ++it)
    {
        it.value()->setChecked(saved_check_states_.value(it.key(), it.value()->isChecked()));
    }
    rebuildReadinessLabel();
    updateExecuteEnabled();
}

void OperatorPanel::updateExecuteEnabled()
{
    const bool executing =
        execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::EXECUTING;
    const bool paused =
        execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED;

    // Start needs a FRESH preview (replan/recovery output confirmed by the
    // operator). While paused without one, Resume is the single lit "go"
    // button — Start greys out instead of duplicating it (two enabled
    // identical buttons read as a choice that does not exist). The
    // Start-as-Resume dispatch in onExecutePath stays as a safety net for a
    // stale preview_pending over the bridge.
    QString blocking_check;
    const bool health_ok = health_received_ && checkedReadinessOk(&blocking_check);
    const bool resumable = paused && execution_can_resume_;
    const bool mission = missionActive();
    const bool execute_ok = health_ok && !executing && !rebuilding_ &&
                            preview_pending_ && route_ready_ && !mission;
    execute_path_button_->setEnabled(execute_ok);
    execute_path_button_->setToolTip(
        mission
            ? "A mission is running: its buttons are in the section Mission."
        : executing
            ? "A path is already being driven; pause or stop it first."
            : execute_ok
                ? (resumable
                    ? "Send the NEW path to the controller (Resume would "
                      "continue the old mission instead)."
                    : "Send the reviewed path to the controller.")
                : !health_received_
                    ? "Waiting for the first system-health report."
                    : !blocking_check.isEmpty()
                        ? QString("Blocked by readiness check \"%1\" — fix it or "
                                  "uncheck it under Execute gating checks.").arg(blocking_check)
                        : resumable
                            ? "No new path planned — use Resume."
                            : "Execution requires a route preview (Replan first).");

    // Waypoint-number actions need an actual queue; greyed out otherwise
    // (also re-applied here after the rebuild lock-out blanket-enables).
    const bool has_waypoints = waypoint_count_ > 0 && !rebuilding_;
    waypoint_index_spin_->setEnabled(has_waypoints);
    plan_from_spin_->setEnabled(has_waypoints);
    plan_from_button_->setEnabled(has_waypoints);
    delete_waypoint_button_->setEnabled(has_waypoints);
    truncate_waypoints_button_->setEnabled(has_waypoints);
    truncate_before_button_->setEnabled(has_waypoints);

    pause_button_->setEnabled(executing && !mission);
    pause_button_->setToolTip(mission ? "A mission is running: use Pause mission."
        : executing ? "Hold the robot; the remaining path is kept."
        : "No path is being driven.");
    resume_button_->setEnabled(paused && execution_can_resume_ && !mission);
    resume_button_->setToolTip(
        mission ? "A mission is running: use Resume mission."
        : paused && execution_can_resume_
            ? "Carry on along the paused path from the robot's position."
            : paused
                ? "Waiting for the controller to confirm the pause..."
                : "No paused path.");
    // STOP PATH, Replan path and Discard path belong to a goal-pose run; a mission has its own
    // (ABORT MISSION, and it plans anew by itself)
    stop_button_->setEnabled(!mission);
    stop_button_->setToolTip(mission
        ? "A mission is running: use ABORT MISSION."
        : "Stop driving to the goal pose and DROP the path (Resume path will not work).\n"
          "To hold and carry on later use Pause path.");
    if (mission)
    {
        replan_button_->setEnabled(false);
        replan_button_->setToolTip("A mission is running: it plans anew by itself.");
        discard_path_button_->setEnabled(false);
    }
    else if (!rebuilding_)
    {
        // a new path planned while driving starts behind the robot and cannot be
        // started anyway, so replanning waits for a pause or a stop
        replan_button_->setEnabled(!executing);
        replan_button_->setToolTip(executing
            ? "Pause path first, then replan."
            : "Plan again to the same goal from where the robot is now.");
        // only a planned path that is not driven yet can be discarded
        discard_path_button_->setEnabled(preview_pending_);
    }
    // the Mission section shows the same state (pause / resume of its run)
    if (!updating_sections_)
    {
        updating_sections_ = true;
        updateBtButtons();
        updating_sections_ = false;
    }
    updateModeTexts();
}

void OperatorPanel::onDeleteMlsPatches()
{
    if (!mls_delete_client_ || !node_)
    {
        return;
    }
    if (!mls_delete_client_->service_is_ready())
    {
        setStatusText("Delete MLS patches: service unavailable (is the planner node running?)");
        return;
    }
    setStatusText("Delete MLS patches requested...");
    auto request = std::make_shared<ugv_nav4d_ros2::srv::DeleteMlsPatches::Request>();
    request->top_m = delete_top_spin_->value();
    mls_delete_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<ugv_nav4d_ros2::srv::DeleteMlsPatches>::SharedFuture future)
        {
            if (!guard)
            {
                return;
            }
            const auto response = future.get();
            setStatusText(QString::fromStdString(response->message));
        });
}

void OperatorPanel::onFillPlane()
{
    if (!mls_fill_client_ || !node_)
    {
        return;
    }
    if (!mls_fill_client_->service_is_ready())
    {
        setStatusText("Fill plane: service unavailable (is the planner node running?)");
        return;
    }
    setStatusText("Fill plane requested...");
    auto request = std::make_shared<ugv_nav4d_ros2::srv::SetFillPlane::Request>();
    request->auto_fit = fill_auto_check_ && fill_auto_check_->isChecked();
    request->z_offset = fill_z_spin_->value();
    request->roll_deg = fill_roll_spin_->value();
    request->pitch_deg = fill_pitch_spin_->value();
    request->delete_top_m = delete_top_spin_->value();
    mls_fill_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<ugv_nav4d_ros2::srv::SetFillPlane>::SharedFuture future)
        {
            if (!guard)
            {
                return;
            }
            const auto response = future.get();
            setStatusText(QString::fromStdString(response->message));
        });
}

void OperatorPanel::callTrigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
                                const QString& actionName)
{
    if (!client || !node_)
    {
        return;
    }
    if (!client->service_is_ready())
    {
        setStatusText(actionName + ": service unavailable (is the planner node running?)");
        return;
    }

    setStatusText(actionName + " requested...");
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    client->async_send_request(request,
        [this, actionName, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            const auto& response = future.get();
            QString text = QString::fromStdString(response->message);
            if (text.isEmpty())
            {
                text = actionName + (response->success ? " done" : " failed");
            }
            else if (!response->success)
            {
                text = actionName + " failed: " + text;
            }
            setStatusText(text);
        });
}

void OperatorPanel::onStopExecution()
{
    if (recovery_in_progress_)
    {
        recovery_in_progress_ = false;
        recover_button_->setEnabled(true);
    }
    callTrigger(stop_execution_client_, "STOP");
}

void OperatorPanel::onPauseExecution()
{
    callTrigger(pause_execution_client_, "Pause");
}

void OperatorPanel::onResumeExecution()
{
    // Same ordering rationale as Execute: a pause can outlive a controller
    // deactivation (e-stop cycle, manual switch), so Resume re-arms the set.
    callTrigger(resume_execution_client_, "Resume");
    activateNavigationControllers("resume requested");
}

void OperatorPanel::onRecoverMission()
{
    if (recovery_in_progress_)
    {
        setStatusText("Recovery is already in progress.");
        return;
    }
    if (!node_ || !native_recovery_client_ || !native_recovery_client_->service_is_ready())
    {
        setStatusText("Recovery unavailable: native recovery service is not ready.");
        return;
    }

    recovery_in_progress_ = true;
    recover_button_->setEnabled(false);
    route_ready_ = false;
    updateExecuteEnabled();

    if (execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED &&
        !execution_can_resume_)
    {
        setStatusText("Recovery: waiting for the controller to confirm the pending pause...");
        waitForRecoveryStop(20);
        return;
    }
    if (execution_state_ != ugv_nav4d_ros2::msg::MissionStatus::EXECUTING)
    {
        requestNativeRecovery();
        return;
    }
    if (!pause_execution_client_ || !pause_execution_client_->service_is_ready())
    {
        finishRecovery("Recovery failed: pause service is unavailable; use STOP before replanning.");
        return;
    }

    setStatusText("Recovery: requesting a controlled pause...");
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    pause_execution_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            const auto response = future.get();
            QMetaObject::invokeMethod(this, [this, success = response->success,
                                                   message = response->message]()
            {
                if (!recovery_in_progress_)
                {
                    return;
                }
                if (!success)
                {
                    if (execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED &&
                        !execution_can_resume_)
                    {
                        waitForRecoveryStop(20);
                        return;
                    }
                    if (execution_state_ != ugv_nav4d_ros2::msg::MissionStatus::EXECUTING)
                    {
                        requestNativeRecovery();
                        return;
                    }
                    finishRecovery("Recovery pause failed: " + QString::fromStdString(message));
                    return;
                }
                setStatusText("Recovery: waiting for the controller to confirm pause...");
                waitForRecoveryStop(20);  // 20 * 250 ms = 5 s maximum wait.
            }, Qt::QueuedConnection);
        });
}

void OperatorPanel::waitForRecoveryStop(int attempts_remaining)
{
    if (!recovery_in_progress_)
    {
        return;
    }
    if ((execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED &&
         execution_can_resume_) ||
        execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::FAILED ||
        execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::ABORTED ||
        execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::COMPLETED)
    {
        requestNativeRecovery();
        return;
    }
    if (attempts_remaining <= 0)
    {
        finishRecovery("Recovery stopped: controller did not confirm pause within 5 seconds; use STOP.");
        return;
    }
    QTimer::singleShot(250, this,
        [this, attempts_remaining]() { waitForRecoveryStop(attempts_remaining - 1); });
}

void OperatorPanel::requestNativeRecovery()
{
    if (!recovery_in_progress_ || !native_recovery_client_ ||
        !native_recovery_client_->service_is_ready())
    {
        finishRecovery("Recovery failed: native recovery service became unavailable.");
        return;
    }
    setStatusText("Recovery: finding a native out-of-obstacle trajectory...");
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    native_recovery_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            const auto response = future.get();
            QMetaObject::invokeMethod(this, [this, success = response->success,
                                                   message = response->message]()
            {
                const QString detail = QString::fromStdString(message);
                finishRecovery(success
                    ? "Native recovery preview ready: " + detail
                    : "Native recovery failed: " + detail);
            }, Qt::QueuedConnection);
        });
}

void OperatorPanel::finishRecovery(const QString& status)
{
    recovery_in_progress_ = false;
    if (recover_button_)
    {
        recover_button_->setEnabled(true);
    }
    setStatusText(status);
}

void OperatorPanel::onReplanMission()
{
    callTrigger(replan_mission_client_, "Replan");
}

void OperatorPanel::activateNavigationControllers(const QString& context)
{
    //Command FIRST, controller switch right after (operator-chosen order): the
    //follower/goal handshake takes longer than the switch, so the controllers
    //are up before the first command lands, and the button is never delayed
    //by the switch round-trip. BEST_EFFORT makes the activation a no-op when
    //they already run; without a controller_manager (bench/sim) the switch is
    //skipped entirely.
    if (navigation_controllers_.isEmpty() ||
        !switch_controller_client_ || !switch_controller_client_->service_is_ready())
    {
        return;
    }
    auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    for (const auto& name : navigation_controllers_)
    {
        request->activate_controllers.push_back(name.toStdString());
    }
    request->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
    switch_controller_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this), context](rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedFuture future)
        {
            if (!guard)
            {
                return;
            }
            const bool ok = future.get()->ok;
            QMetaObject::invokeMethod(this, [this, ok, context]() {
                refreshControllers();
                if (!ok)
                {
                    setStatusText("WARNING: " + context +
                                  ", but the navigation controllers could not be enabled.");
                }
            }, Qt::QueuedConnection);
        });
}

void OperatorPanel::onExecutePath()
{
    // Without a fresh preview, re-sending the stored path would restart the
    // mission from its ORIGINAL start segment — far behind a partially-driven
    // robot, where the controller cannot lock on and aborts ("Execute does
    // nothing" field symptom). The retained mission is what the operator
    // wants continued, so act as Resume instead.
    if (!preview_pending_ &&
        execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED &&
        execution_can_resume_)
    {
        setStatusText("No new preview pending — resuming the retained mission "
                      "from the robot position.");
        onResumeExecution();
        return;
    }
    callTrigger(execute_path_client_, "Execute path");
    activateNavigationControllers("path executing");
}

void OperatorPanel::onDiscardPath()
{
    callTrigger(discard_path_client_, "Discard path");
}

void OperatorPanel::sendWaypointEdit(bool truncate_after, bool truncate_before, const QString& action)
{
    if (!edit_waypoint_client_ || !node_)
    {
        return;
    }
    if (!edit_waypoint_client_->service_is_ready())
    {
        setStatusText(action + ": service unavailable (is the planner node running?)");
        return;
    }
    auto request = std::make_shared<ugv_nav4d_ros2::srv::EditWaypoint::Request>();
    request->index = static_cast<uint32_t>(waypoint_index_spin_->value());
    request->remove = !truncate_after && !truncate_before;
    request->truncate_after = truncate_after;
    request->truncate_before = truncate_before;
    edit_waypoint_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<ugv_nav4d_ros2::srv::EditWaypoint>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            setStatusText(QString::fromStdString(future.get()->message));
        });
}

void OperatorPanel::onDeleteWaypoint()
{
    sendWaypointEdit(false, false, "Delete waypoint");
}

void OperatorPanel::onPlanFromWaypoint()
{
    if (!edit_waypoint_client_ || !node_)
    {
        return;
    }
    if (!edit_waypoint_client_->service_is_ready())
    {
        setStatusText("Plan from WP #: service unavailable (is the planner node running?)");
        return;
    }
    auto request = std::make_shared<ugv_nav4d_ros2::srv::EditWaypoint::Request>();
    request->index = static_cast<uint32_t>(plan_from_spin_->value());
    request->truncate_before = true;
    edit_waypoint_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<ugv_nav4d_ros2::srv::EditWaypoint>::SharedFuture future)
        {
            if (!guard)
            {
                return;
            }
            const auto result = future.get();
            if (!result->success)
            {
                setStatusText(QString::fromStdString(result->message));
                return;
            }
            // Queue now starts at the entered waypoint. With auto-plan on, the
            // queue change itself already replanned the preview; otherwise
            // trigger the replan-from-robot explicitly.
            QMetaObject::invokeMethod(this, [this]() {
                if (auto_plan_check_ && auto_plan_check_->isChecked())
                {
                    setStatusText("Plan from WP #: waypoints dropped; auto-plan "
                                  "is producing the preview.");
                    return;
                }
                callTrigger(replan_mission_client_, "Plan from WP #");
            }, Qt::QueuedConnection);
        });
}

void OperatorPanel::onTruncateWaypoints()
{
    sendWaypointEdit(true, false, "Delete after");
}

void OperatorPanel::onTruncateWaypointsBefore()
{
    sendWaypointEdit(false, true, "Delete before");
}

void OperatorPanel::onDeleteZone()
{
    if (!delete_zone_client_ || !node_)
    {
        return;
    }
    if (!delete_zone_client_->service_is_ready())
    {
        setStatusText("Delete zone: service unavailable (is the planner node running?)");
        return;
    }
    auto request = std::make_shared<ugv_nav4d_ros2::srv::DeleteForbiddenZone::Request>();
    request->index = static_cast<uint32_t>(zone_index_spin_->value());
    delete_zone_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<ugv_nav4d_ros2::srv::DeleteForbiddenZone>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            setStatusText(QString::fromStdString(future.get()->message));
        });
}

void OperatorPanel::onPlanReturn()
{
    callTrigger(plan_return_client_, "Plan return");
}

void OperatorPanel::onReturnModeChanged(int index)
{
    if (!set_return_forward_client_ || !node_ || !set_return_forward_client_->service_is_ready())
    {
        setStatusText("Return mode: service unavailable (is the planner node running?)");
        return;
    }

    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = (index == 0);
    set_return_forward_client_->async_send_request(request,
        [this, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            setStatusText(QString::fromStdString(future.get()->message));
        });
}

void OperatorPanel::onClearWaypoints()
{
    callTrigger(clear_waypoints_client_, "Clear waypoints");
}

void OperatorPanel::onReverseWaypoints()
{
    callTrigger(reverse_waypoints_client_, "Flip route direction");
}

void OperatorPanel::onUndoWaypoint()
{
    callTrigger(remove_last_waypoint_client_, "Undo waypoint");
}

void OperatorPanel::onClearZones()
{
    callTrigger(clear_zones_client_, "Clear zones");
}

void OperatorPanel::onUndoZone()
{
    callTrigger(undo_zone_client_, "Undo zone");
}

void OperatorPanel::onSaveMap()
{
    //Mirrors Save mission: pick the FULL destination path; the planner node
    //writes the file. Path is resolved on the node's machine.
    QString file = QFileDialog::getSaveFileName(
        this, "Save MLS map",
        last_mission_dir_.isEmpty() ? QString("mls_map.bin")
                                    : last_mission_dir_ + "/mls_map.bin",
        "MLS map files (*.bin);;All files (*)");
    if (file.isEmpty())
    {
        return; // dialog cancelled
    }
    last_mission_dir_ = QFileInfo(file).absolutePath();
    callMissionFile(save_map_client_, file, "Save map");
}

void OperatorPanel::onRepublishMaps()
{
    callTrigger(map_publish_client_, "Republish maps");
}

void OperatorPanel::onRegenerateMaps()
{
    callTrigger(regenerate_maps_client_, "Regenerate maps");
}

void OperatorPanel::callMissionFile(const rclcpp::Client<ugv_nav4d_ros2::srv::MissionFile>::SharedPtr& client,
                                    const QString& filename, const QString& actionName)
{
    if (!client || !node_)
    {
        return;
    }
    if (!client->service_is_ready())
    {
        setStatusText(actionName + ": service unavailable (is the planner node running?)");
        return;
    }

    setStatusText(actionName + " requested...");
    auto request = std::make_shared<ugv_nav4d_ros2::srv::MissionFile::Request>();
    request->filename = filename.toStdString();
    client->async_send_request(request,
        [this, actionName, guard = QPointer<OperatorPanel>(this)](rclcpp::Client<ugv_nav4d_ros2::srv::MissionFile>::SharedFuture future)
        {
            // The panel can be destroyed (rviz closed) while a request to a slow
            // service is in flight; the response must not touch a dangling this.
            if (!guard)
            {
                return;
            }
            const auto& response = future.get();
            QString text = QString::fromStdString(response->message);
            if (text.isEmpty())
            {
                text = actionName + (response->success ? " done" : " failed");
            }
            else if (!response->success)
            {
                text = actionName + " failed: " + text;
            }
            setStatusText(text);
        });
}

void OperatorPanel::onSaveMission()
{
    // File dialog runs on the robot-side rviz host; the chosen FULL path is sent
    // to the planner node, which writes the file.
    QString file = QFileDialog::getSaveFileName(
        this, "Save mission (waypoints + zones)",
        last_mission_dir_.isEmpty() ? QString("ugv_nav4d_mission.txt")
                                    : last_mission_dir_ + "/ugv_nav4d_mission.txt",
        "Mission files (*.txt);;All files (*)");
    if (file.isEmpty())
    {
        return; // dialog cancelled
    }
    last_mission_dir_ = QFileInfo(file).absolutePath();
    callMissionFile(save_mission_client_, file, "Save mission");
}

void OperatorPanel::onLoadMission()
{
    QString file = QFileDialog::getOpenFileName(
        this, "Load mission (waypoints + zones)", last_mission_dir_,
        "Mission files (*.txt);;All files (*)");
    if (file.isEmpty())
    {
        return; // dialog cancelled
    }
    last_mission_dir_ = QFileInfo(file).absolutePath();
    callMissionFile(load_mission_client_, file, "Load mission");
}

// ---------------------------------------------------------------------------
// Robot readiness, mission escalation and mission-BT start/abort (optional)
// ---------------------------------------------------------------------------

namespace
{
// What the operator can do, per escalation problem code of the Artemis 2
// mission tree (artemis2_bt). An escalation may carry its own "hint" field,
// which wins; unknown codes get the generic text.
QString escalationHint(const QString& problem)
{
    static const QMap<QString, QString> hints = {
        {"LIDAR_LOST", "Lidar data missing or too slow. Check the lidar (power, cable, driver), "
                       "wait for READY, then start the mission again."},
        {"ATTITUDE_UNSAFE", "Rover tilted beyond the stop limit. Inspect it on site, drive it to "
                            "level ground by joystick, then start the mission again."},
        {"ODOMETRY_FAILED", "Lidar odometry unhealthy (jumps / no data). Keep the rover standing; "
                            "check lidar and IMU, restart the localization if it does not recover, "
                            "then start the mission again."},
        {"LOCALIZATION_LOST", "No trustworthy map pose. Check the partner pose stream and the scan "
                              "against the map in RViz; wait for READY, then start the mission again."},
        {"LOCALIZATION_DISAGREEMENT", "Partner pose and map localization disagree. Check in RViz which "
                                      "is right (scan vs. map); fix the partner pose or set the pose with "
                                      "2D Pose Estimate, then start the mission again."},
        {"LOCALIZATION_CORRECTION", "A large pose correction could not be applied. Let the rover stand "
                                    "for a few seconds; when READY, start the mission again (it replans)."},
        {"EXPLORATION_STOPPED", "The area exploration stopped and needs a person. Read the details; "
                                "drive the rover free by joystick or change the area, then start the "
                                "exploration again."},
        {"MISSION_FAILED", "Route could not be planned or driven after the automatic recoveries. "
                           "Read the details; move or delete the goal/waypoint, edit keep-out zones, or "
                           "drive the rover free by joystick, then start the mission again."},
    };
    return hints.value(problem, "See the runbook (escalations) for this problem.");
}
}  // namespace

void OperatorPanel::applyReadinessTopic(const QString& topic)
{
    readiness_topic_ = topic.trimmed();
    robot_readiness_received_ = false;
    robot_ready_ = false;
    robot_readiness_sub_.reset();
    const bool shown = !readiness_topic_.isEmpty();
    robot_ready_label_->setVisible(shown);
    robot_ready_reasons_label_->setVisible(shown);
    robot_ready_label_->setText("READINESS: waiting");
    robot_ready_label_->setStyleSheet(
        "QLabel { font-weight: bold; font-size: 20px; background-color: #4a4a4a; color: white; }");
    robot_ready_label_->setToolTip(QString("Readiness from %1").arg(readiness_topic_));
    robot_ready_reasons_label_->setText(QString("(no message on %1 yet)").arg(readiness_topic_));
    updateBtButtons();
    if (!node_ || !shown)
    {
        return;
    }
    try
    {
        robot_readiness_sub_ = node_->create_subscription<std_msgs::msg::String>(
            readiness_topic_.toStdString(), rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg)
            {
                const QByteArray json = QByteArray::fromStdString(msg->data);
                QMetaObject::invokeMethod(this, [this, json]() { showRobotReadiness(json); },
                                          Qt::QueuedConnection);
            });
    }
    catch (const std::exception& e)
    {
        robot_ready_reasons_label_->setText(
            QString("Invalid readiness_topic \"%1\": %2").arg(readiness_topic_, e.what()));
    }
}

void OperatorPanel::showRobotReadiness(const QByteArray& json)
{
    const QJsonObject obj = QJsonDocument::fromJson(json).object();
    if (obj.isEmpty() || !obj.contains("ready"))
    {
        return;
    }
    robot_readiness_received_ = true;
    robot_readiness_rx_ms_ = QDateTime::currentMSecsSinceEpoch();
    robot_ready_ = obj.value("ready").toBool(false);
    const QString level = obj.value("level").toString();
    QStringList problems;
    for (const auto& value : obj.value("problems").toArray())
    {
        problems << value.toString();
    }
    robot_ready_label_->setText(robot_ready_
        ? (level == "OK" ? QString("READY") : QString("READY (warnings)"))
        : QString("NOT READY"));
    robot_ready_label_->setStyleSheet(robot_ready_
        ? "QLabel { font-weight: bold; font-size: 20px; background-color: #2e7d32; color: white; }"
        : "QLabel { font-weight: bold; font-size: 20px; background-color: #c62828; color: white; }");
    robot_ready_reasons_label_->setText(problems.isEmpty()
        ? QString("All checks OK")
        : QString::fromUtf8("• ") + problems.join(QString::fromUtf8("\n• ")));
    robot_ready_reasons_label_->setStyleSheet(robot_ready_
        ? (problems.isEmpty() ? "QLabel { color: #2e7d32; }" : "QLabel { color: #ef6c00; }")
        : "QLabel { color: #c62828; font-weight: bold; }");
    QStringList all;
    const QJsonObject statuses = obj.value("statuses").toObject();
    for (auto it = statuses.begin(); it != statuses.end(); ++it)
    {
        const QJsonObject status = it.value().toObject();
        all << QString("%1  %2: %3").arg(status.value("level").toString(), -5)
                   .arg(it.key(), status.value("message").toString());
    }
    robot_ready_reasons_label_->setToolTip(all.join('\n'));
    updateBtButtons();
}

void OperatorPanel::checkRobotReadinessAge()
{
    if (readiness_topic_.isEmpty() || !robot_readiness_received_)
    {
        return;
    }
    const double age = (QDateTime::currentMSecsSinceEpoch() - robot_readiness_rx_ms_) / 1000.0;
    if (age < 5.0)
    {
        return;
    }
    robot_ready_ = false;
    robot_ready_label_->setText("NOT READY");
    robot_ready_label_->setStyleSheet(
        "QLabel { font-weight: bold; font-size: 20px; background-color: #c62828; color: white; }");
    robot_ready_reasons_label_->setText(
        QString::fromUtf8("• ") +
        QString("no readiness update for %1 s (%2): monitoring not running or link lost")
            .arg(age, 0, 'f', 0).arg(readiness_topic_));
    robot_ready_reasons_label_->setStyleSheet("QLabel { color: #c62828; font-weight: bold; }");
    updateBtButtons();
}

void OperatorPanel::applyEscalationTopic(const QString& topic)
{
    escalation_topic_ = topic.trimmed();
    escalation_sub_.reset();
    escalation_frame_->setVisible(false);
    if (!node_ || escalation_topic_.isEmpty())
    {
        return;
    }
    try
    {
        // The mission tree latches its escalations (transient local)
        escalation_sub_ = node_->create_subscription<std_msgs::msg::String>(
            escalation_topic_.toStdString(), rclcpp::QoS(10).reliable().transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg)
            {
                const QByteArray json = QByteArray::fromStdString(msg->data);
                QMetaObject::invokeMethod(this, [this, json]() { showEscalation(json); },
                                          Qt::QueuedConnection);
            });
    }
    catch (const std::exception& e)
    {
        setStatusText(QString("Invalid escalation_topic \"%1\": %2").arg(escalation_topic_, e.what()));
    }
}

void OperatorPanel::showEscalation(const QByteArray& json)
{
    const QJsonObject obj = QJsonDocument::fromJson(json).object();
    const QString problem = obj.value("problem").toString();
    if (problem.isEmpty())
    {
        return;
    }
    const double stamp = obj.value("stamp").toDouble(0.0);
    // the latched backlog arrives oldest first, so the last one shown is the
    // latest; an acknowledged one stays hidden (e.g. after an RViz restart
    // of the subscription)
    if (stamp == escalation_acknowledged_stamp_)
    {
        return;
    }
    escalation_shown_stamp_ = stamp;
    QString where = "unknown";
    const QJsonObject pose = obj.value("robot_pose").toObject();
    if (!pose.isEmpty())
    {
        where = QString("x %1, y %2 (%3)")
            .arg(pose.value("x").toDouble(), 0, 'f', 1)
            .arg(pose.value("y").toDouble(), 0, 'f', 1)
            .arg(pose.value("frame").toString().toHtmlEscaped());
    }
    QString when;
    if (stamp > 0.0 && node_)
    {
        const double age = node_->now().seconds() - stamp;
        if (age >= 0.0 && age < 86400.0)
        {
            when = QString(" (%1 s ago)").arg(age, 0, 'f', 0);
        }
    }
    QString hint = obj.value("hint").toString();
    if (hint.isEmpty())
    {
        hint = escalationHint(problem);
    }
    const QString tried = obj.value("tried").toString();
    // "severity": "warning": a notice, nothing for the operator to do (a goal an area explorer
    // gave up); everything else needs the operator: red
    const bool notice = obj.value("severity").toString() == "warning";
    const QString title = notice ? QString("NOTICE") : QString("ESCALATION");
    escalation_frame_->setStyleSheet(
        QString("QFrame { background-color: %1; border-radius: 4px; }"
                "QLabel { color: white; background-color: transparent; }").arg(notice ? "#b26a00" : "#b71c1c"));
    escalation_full_text_ =
        QString("<h3>%8: %1%2</h3><p><b>Details:</b> %3</p><p><b>Tried:</b> %4</p>"
                "<p><b>Where:</b> %5</p><p><b>What to do:</b> %6</p><p><b>Raw message:</b><br><tt>%7</tt></p>")
            .arg(problem.toHtmlEscaped(), when,
                 obj.value("details").toString().toHtmlEscaped(),
                 tried.isEmpty() ? QString("nothing (no automatic recovery)") : tried.toHtmlEscaped(),
                 where, hint.toHtmlEscaped(), QString::fromUtf8(json).toHtmlEscaped(), title);
    escalation_label_->setText(
        QString("<b style='font-size:16px'>%7: %1</b>%2<br>"
                "<b>Details:</b> %3<br><b>Tried:</b> %4<br><b>Where:</b> %5<br>"
                "<b>What to do:</b> %6")
            .arg(problem.toHtmlEscaped(), when,
                 obj.value("details").toString().toHtmlEscaped(),
                 tried.isEmpty() ? QString("nothing (no automatic recovery)") : tried.toHtmlEscaped(),
                 where, hint.toHtmlEscaped(), title));
    escalation_label_->setToolTip(QString::fromUtf8(json));
    escalation_frame_->setVisible(true);
}

void OperatorPanel::applyBtMission(bool enabled, const QString& action_name)
{
    bt_mission_enabled_ = enabled;
    bt_action_name_ = action_name.trimmed().isEmpty() ? QString("/navigate_through_poses")
                                                      : action_name.trimmed();
    if (!node_)
    {
        return;
    }
    bt_goal_handle_.reset();
    bt_goal_active_ = false;
    bt_server_goal_active_ = false;
    bt_pose_goal_active_ = false;
    bt_server_status_sub_.reset();
    bt_pose_status_sub_.reset();
    bt_client_.reset();
    bt_pose_client_.reset();
    // the single-goal action next to the waypoint action: /navigate_through_poses -> /navigate_to_pose
    bt_pose_action_name_ = bt_action_name_;
    if (bt_pose_action_name_.endsWith("navigate_through_poses"))
    {
        bt_pose_action_name_.chop(QString("navigate_through_poses").size());
        bt_pose_action_name_ += "navigate_to_pose";
    }
    else
    {
        bt_pose_action_name_ = "/navigate_to_pose";
    }
    if (enabled)
    {
        try
        {
            bt_client_ = rclcpp_action::create_client<NavigateThroughPoses>(
                node_, bt_action_name_.toStdString());
            // The server's own view of its goals: a second mission must not
            // be sent on top of a running one, whoever started it.
            auto guard = QPointer<OperatorPanel>(this);
            bt_server_status_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
                bt_action_name_.toStdString() + "/_action/status",
                rclcpp::QoS(1).transient_local().reliable(),
                [this, guard](const action_msgs::msg::GoalStatusArray::SharedPtr msg)
                {
                    if (!guard)
                    {
                        return;
                    }
                    bool active = false;
                    for (const auto& status : msg->status_list)
                    {
                        active = active
                            || status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED
                            || status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING
                            || status.status == action_msgs::msg::GoalStatus::STATUS_CANCELING;
                    }
                    QMetaObject::invokeMethod(this, [this, active]() {
                        if (active == bt_server_goal_active_)
                        {
                            return;
                        }
                        bt_server_goal_active_ = active;
                        // a mission this panel did not start: say so (its own
                        // missions report through the goal callbacks)
                        if (!bt_goal_active_)
                        {
                            bt_status_label_->setText(active
                                ? "Mission (BT): a mission started elsewhere is running"
                                : "Mission (BT): idle");
                        }
                        updateBtButtons();
                    }, Qt::QueuedConnection);
                });
            // the same for missions with one goal pose (area explorer, RViz's "2D Goal Pose")
            bt_pose_client_ = rclcpp_action::create_client<NavigateToPose>(
                node_, bt_pose_action_name_.toStdString());
            bt_pose_status_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
                bt_pose_action_name_.toStdString() + "/_action/status",
                rclcpp::QoS(1).transient_local().reliable(),
                [this, guard](const action_msgs::msg::GoalStatusArray::SharedPtr msg)
                {
                    if (!guard)
                    {
                        return;
                    }
                    bool active = false;
                    for (const auto& status : msg->status_list)
                    {
                        active = active
                            || status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED
                            || status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING
                            || status.status == action_msgs::msg::GoalStatus::STATUS_CANCELING;
                    }
                    QMetaObject::invokeMethod(this, [this, active]() {
                        if (active == bt_pose_goal_active_)
                        {
                            return;
                        }
                        bt_pose_goal_active_ = active;
                        if (!bt_goal_active_ && !bt_server_goal_active_)
                        {
                            bt_status_label_->setText(active
                                ? "Mission (BT): a mission to one goal pose is running (explorer or 2D Goal Pose)"
                                : "Mission (BT): idle");
                        }
                        updateBtButtons();
                    }, Qt::QueuedConnection);
                });
        }
        catch (const std::exception& e)
        {
            bt_status_label_->setText(
                QString("Mission (BT): invalid action \"%1\": %2").arg(bt_action_name_, e.what()));
        }
    }
    updateBtButtons();
}

void OperatorPanel::updateBtButtons()
{
    if (!bt_start_button_)
    {
        return;
    }
    const bool executing = execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::EXECUTING;
    const bool paused = execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED;
    const bool mission = missionActive();
    if (mission_was_active_ && !mission)
    {
        drop_mission_pause_ = true;         // see the header
    }
    else if (mission)
    {
        drop_mission_pause_ = false;
    }
    mission_was_active_ = mission;
    if (drop_mission_pause_ && paused)
    {
        drop_mission_pause_ = false;
        callTrigger(stop_execution_client_, "Mission ended: dropping the path it was driving");
    }
    else if (drop_mission_pause_ && executing)
    {
        drop_mission_pause_ = false;        // a new run has started
    }
    // a goal-pose run: a path is driven or held, and no mission is behind it
    const bool goal_run = (executing || paused) && !mission;
    const bool readiness_ok = readiness_topic_.isEmpty() || robot_ready_;
    const bool start_ok = bt_mission_enabled_ && bt_client_ && !mission
        && waypoint_count_ > 0 && readiness_ok && !goal_run;
    // the two can arrive in either order after a queue edit
    const int done = std::min(waypoints_done_, waypoint_count_);
    const int left = waypoint_count_ - done;
    const QString blocked =
        !bt_mission_enabled_ ? "No behaviour tree is configured here: queued waypoints are planned as one "
                               "route and driven from \"Go to pose\"."
        : bt_goal_active_ ? "A mission started from this panel is running; abort it first."
        : bt_server_goal_active_ ? "A mission started elsewhere is running; abort it first."
        : bt_pose_goal_active_ ? "A mission to one goal pose is running (explorer or 2D Goal Pose); abort it first."
        : waypoint_count_ == 0 ? "No waypoints queued. A goal pose is driven from \"Go to pose\"."
        : goal_run ? "\"Go to pose\" is driving a path; stop it first."
        : !readiness_ok ? "Robot is NOT READY (see the readiness list)."
        : QString();
    bt_start_button_->setText(done > 0 ? "Restart mission" : "Start mission");
    bt_start_button_->setEnabled(start_ok);
    bt_start_button_->setToolTip(!blocked.isEmpty() ? blocked
        : QString("Send all %1 queued waypoint(s) as one mission to %2, from waypoint 1 "
                  "(the last waypoint is the goal).")
              .arg(waypoint_count_).arg(bt_action_name_));
    // What keeps Start mission grey is written out, not left to a tooltip. While a mission runs
    // the line is empty: the state line below the buttons says what it does.
    mission_hint_label_->setText(mission ? QString() : blocked);
    mission_hint_label_->setVisible(!mission && !blocked.isEmpty());

    mission_pause_button_->setEnabled(mission && executing);
    mission_pause_button_->setToolTip(mission && executing
        ? "Hold the path the mission is driving right now. The mission stays alive;\n"
          "Resume mission lets it carry on."
        : "No mission is driving.");
    // One \"go on\" button. Paused mission: Resume mission (the same mission carries on). Mission
    // ended with waypoints left: Continue mission (a new mission with the waypoints not done).
    const bool resume_ok = mission && paused && execution_can_resume_;
    const bool continue_ok = start_ok && done > 0 && left > 0;
    // a short label, so the three columns keep the same width: from which waypoint it goes on is
    // in the line "Waypoints: ... next is N" above the buttons
    bt_continue_button_->setText(!resume_ok && continue_ok ? QString("Continue mission") : QString("Resume mission"));
    bt_continue_button_->setEnabled(resume_ok || continue_ok);
    bt_continue_button_->setToolTip(
        resume_ok ? "The paused mission carries on along its path."
        : continue_ok ? QString("The last mission ended before all waypoints were reached. Send a new "
                                "mission with the %1 waypoint(s) that are not done.").arg(left)
        : mission && paused ? "Waiting for the controller to confirm the pause..."
        : "Nothing to carry on with: no paused mission, and no mission that ended part-way.");
    bt_progress_label_->setText(
        waypoint_count_ == 0 ? QString("Waypoints: none queued")
        : done == 0 ? QString("Waypoints: %1 queued, none done").arg(waypoint_count_)
        : left == 0 ? QString("Waypoints: all %1 done").arg(waypoint_count_)
        : QString("Waypoints: %1 of %2 done, next is %3")
              .arg(done).arg(waypoint_count_).arg(done + 1));
    bt_abort_button_->setEnabled(bt_mission_enabled_ && static_cast<bool>(bt_client_));
    // the Go to pose section is closed while a mission runs
    if (!updating_sections_)
    {
        updating_sections_ = true;
        updateExecuteEnabled();
        updating_sections_ = false;
    }
    updateModeTexts();
}

void OperatorPanel::updateModeTexts()
{
    if (!now_label_ || !goal_state_label_)
    {
        return;
    }
    const bool executing = execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::EXECUTING;
    const bool paused = execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED;
    const bool mission = missionActive();
    const QString distance = QString("%1 m left").arg(distance_remaining_, 0, 'f', 1);
    const int done = std::min(waypoints_done_, waypoint_count_);
    QString now;
    if (rebuilding_)
    {
        now = "Rebuilding maps and planner...";
    }
    else if (mission)
    {
        const QString where = waypoint_count_ > 0 && done < waypoint_count_
            ? QString("waypoint %1 of %2").arg(done + 1).arg(waypoint_count_) : QString("running");
        now = paused ? QString("Mission: paused at %1").arg(where)
                     : executing ? QString("Mission: %1, %2").arg(where, distance)
                                 : QString("Mission: %1").arg(where);
    }
    else if (executing)
    {
        now = QString("Go to pose: driving, %1").arg(distance);
    }
    else if (paused)
    {
        now = QString("Go to pose: paused, %1").arg(distance);
    }
    else if (preview_pending_ && route_ready_)
    {
        now = waypoint_count_ > 0
            ? QString("Idle. A route through %1 waypoint(s) is planned.").arg(waypoint_count_)
            : QString("Idle. A path to a goal pose is ready.");
    }
    else if (waypoint_count_ > 0)
    {
        now = done > 0 && done < waypoint_count_
            ? QString("Idle. Mission ended with %1 of %2 waypoints done.").arg(done).arg(waypoint_count_)
            : QString("Idle. %1 waypoint(s) queued.").arg(waypoint_count_);
    }
    else
    {
        now = "Idle.";
    }
    now_label_->setText("Now: " + now);

    goal_state_label_->setText(
        mission ? QString("A mission is running: its buttons are in the section below.")
        : executing ? QString("Path: driving, %1").arg(distance)
        : paused ? QString("Path: paused, %1").arg(distance)
        : preview_pending_ && route_ready_ ? QString("Path: ready. Start path drives it.")
        : preview_pending_ ? QString("Path: planned, but not valid (see Route risk below).")
        : QString("Path: none. Click a goal with the tool \"Go To Pose\"."));
}

void OperatorPanel::onStartBtMission()
{
    sendBtMission(0);
}

void OperatorPanel::onContinueBtMission()
{
    // the one \"go on\" button of the Mission section (see updateBtButtons)
    if (missionActive())
    {
        if (execution_state_ == ugv_nav4d_ros2::msg::MissionStatus::PAUSED)
        {
            onResumeExecution();        // Resume mission: the paused mission carries on
        }
        return;
    }
    sendBtMission(waypoints_done_);     // Continue mission: the waypoints that are not done
}

void OperatorPanel::sendBtMission(int first)
{
    if (!bt_client_ || first < 0 || first >= static_cast<int>(waypoint_queue_.poses.size()))
    {
        return;
    }
    if (!bt_client_->action_server_is_ready())
    {
        bt_status_label_->setText(
            QString("Mission (BT): %1 not available (mission BT not running?)").arg(bt_action_name_));
        return;
    }
    NavigateThroughPoses::Goal goal;
    const std::string frame = waypoint_queue_.header.frame_id.empty() ? "map" : waypoint_queue_.header.frame_id;
    // The mission software finds these poses at the end of the planner's
    // queue, keeps the queue and marks the waypoints before them done.
    for (size_t i = static_cast<size_t>(first); i < waypoint_queue_.poses.size(); ++i)
    {
        geometry_msgs::msg::PoseStamped stamped;
        stamped.header.frame_id = frame;
        stamped.pose = waypoint_queue_.poses[i];
        goal.poses.push_back(stamped);
    }
    const int count = static_cast<int>(goal.poses.size());
    // a new mission makes the previous escalation obsolete
    escalation_acknowledged_stamp_ = escalation_shown_stamp_;
    escalation_frame_->setVisible(false);
    bt_goal_active_ = true;
    bt_status_label_->setText(QString("Mission (BT): sending %1 pose(s)...").arg(count));
    updateBtButtons();

    rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions options;
    auto guard = QPointer<OperatorPanel>(this);
    options.goal_response_callback =
        [this, guard, count](const rclcpp_action::ClientGoalHandle<NavigateThroughPoses>::SharedPtr& handle)
        {
            if (!guard)
            {
                return;
            }
            QMetaObject::invokeMethod(this, [this, handle, count]() {
                bt_goal_handle_ = handle;
                if (!handle)
                {
                    bt_goal_active_ = false;
                    bt_status_label_->setText("Mission (BT): REJECTED by the mission server");
                }
                else
                {
                    bt_status_label_->setText(QString("Mission (BT): running, %1 pose(s)").arg(count));
                }
                updateBtButtons();
            }, Qt::QueuedConnection);
        };
    options.feedback_callback =
        [this, guard](rclcpp_action::ClientGoalHandle<NavigateThroughPoses>::SharedPtr,
                      const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback)
        {
            if (!guard)
            {
                return;
            }
            const QString text = QString("Mission (BT): running, %1 pose(s) left, %2 m, %3 recoveries")
                .arg(feedback->number_of_poses_remaining)
                .arg(feedback->distance_remaining, 0, 'f', 1)
                .arg(feedback->number_of_recoveries);
            QMetaObject::invokeMethod(this, [this, text]() {
                if (bt_goal_active_)
                {
                    bt_status_label_->setText(text);
                }
            }, Qt::QueuedConnection);
        };
    options.result_callback =
        [this, guard](const rclcpp_action::ClientGoalHandle<NavigateThroughPoses>::WrappedResult& result)
        {
            if (!guard)
            {
                return;
            }
            QString text;
            switch (result.code)
            {
            case rclcpp_action::ResultCode::SUCCEEDED:
                text = "Mission (BT): SUCCEEDED";
                break;
            case rclcpp_action::ResultCode::CANCELED:
                text = "Mission (BT): aborted (canceled)";
                break;
            default:
                text = "Mission (BT): FAILED";
                if (result.result && !result.result->error_msg.empty())
                {
                    text += ": " + QString::fromStdString(result.result->error_msg);
                }
                text += " (see escalation)";
                break;
            }
            QMetaObject::invokeMethod(this, [this, text]() {
                bt_goal_active_ = false;
                bt_goal_handle_.reset();
                bt_status_label_->setText(text);
                updateBtButtons();
            }, Qt::QueuedConnection);
        };
    bt_client_->async_send_goal(goal, options);
    // As Execute / Resume: the navigation controllers must be active for the
    // BT mission to move the rover (e.g. after a manual deactivation)
    activateNavigationControllers("mission (BT) started");
}

void OperatorPanel::onAbortBtMission()
{
    if (!bt_client_)
    {
        return;
    }
    if (!bt_client_->action_server_is_ready())
    {
        bt_status_label_->setText(
            QString("Mission (BT): %1 not available; use Pause / Abort mission").arg(bt_action_name_));
        return;
    }
    // All goals: also a mission started elsewhere (CLI, goal import) or
    // before RViz was restarted. Sent even when this panel knows of no mission: the button is a
    // stop, and a stop that does nothing because the panel was not told is worse than a
    // needless one. What the label says is what the panel knows.
    bt_client_->async_cancel_all_goals();
    if (bt_pose_client_ && bt_pose_client_->action_server_is_ready())
    {
        bt_pose_client_->async_cancel_all_goals();      // a mission to one goal pose
    }
    bt_status_label_->setText(missionActive() ? "Mission (BT): abort requested..."
                                              : "Mission (BT): no mission is running (nothing to abort)");
}

} // namespace ugv_nav4d_ros2_operator_panel
} // namespace ugv_nav4d_ros2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(ugv_nav4d_ros2::ugv_nav4d_ros2_operator_panel::OperatorPanel, rviz_common::Panel)
