#include "ee4308_turtle/controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace ee4308::turtle
{
    // helper functions
    namespace
    {
        // ensure value fall within lo and hi
        inline double clamp(double v, double lo, double hi)
        {
            return std::max(lo, std::min(v, hi));
        }
        // ensure value fall within -const to const
        inline double clampAbs(double v, double max_abs)
        {
            return clamp(v, -max_abs, max_abs);
        }
        // find euclidean distance
        inline double dist2D(const geometry_msgs::msg::Point &a,
                             const geometry_msgs::msg::Point &b)
        {
            const double dx = a.x - b.x;
            const double dy = a.y - b.y;
            return std::sqrt(dx * dx + dy * dy);
        }
        // find point on path closest to robot
        size_t findClosestIdx(
            const nav_msgs::msg::Path &path,
            const geometry_msgs::msg::PoseStamped &rbt_pose)
        {
            size_t best_i = 0;
            double best_d = std::numeric_limits<double>::infinity();

            for (size_t i = 0; i < path.poses.size(); ++i)
            {
                const double d = dist2D(path.poses[i].pose.position,
                                        rbt_pose.pose.position);
                if (d < best_d)
                {
                    best_d = d;
                    best_i = i;
                }
            }
            return best_i;
        }
        // from closest point find lookahead
        geometry_msgs::msg::PoseStamped findLookaheadPointFromClosest(
            const nav_msgs::msg::Path &path,
            size_t closest_idx,
            double lookahead_dist)
        {
            double acc = 0.0;

            for (size_t i = closest_idx; i + 1 < path.poses.size(); ++i)
            {
                const auto &p0 = path.poses[i].pose.position;
                const auto &p1 = path.poses[i + 1].pose.position;

                const double seg = std::hypot(p1.x - p0.x, p1.y - p0.y);
                acc += seg;

                if (acc >= lookahead_dist)
                    return path.poses[i + 1];
            }
            return path.poses.back();
        }
    }
    
    void Controller::configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
        std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
    {
        (void)costmap_ros;

        // initialize states / variables
        this->node_ = parent.lock(); // this class is not a node_. It is instantiated as part of a node_ `parent`.
        this->tf_ = tf;
        this->plugin_name_ = name;

        // initialize parameters
        ee4308::initParam(this->node_, this->plugin_name_ + ".desired_linear_vel", this->desired_linear_vel_, 0.2);
        ee4308::initParam(this->node_, this->plugin_name_ + ".desired_lookahead_dist", this->desired_lookahead_dist_, 0.4);
        ee4308::initParam(this->node_, this->plugin_name_ + ".max_angular_vel", this->max_angular_vel_, 1.0);
        ee4308::initParam(this->node_, this->plugin_name_ + ".max_linear_vel", this->max_linear_vel_, 0.22);
        ee4308::initParam(this->node_, this->plugin_name_ + ".xy_goal_thres", this->xy_goal_thres_, 0.05);
        ee4308::initParam(this->node_, this->plugin_name_ + ".yaw_goal_thres", this->yaw_goal_thres_, 0.25);

        // initialize topics
        // this->sub_scan_ = this->node_->create_subscription<sensor_msgs::msg::LaserScan>(
        //     "scan", rclcpp::SensorDataQoS(),
        //     std::bind(&Controller::callbackSubScan_, this, std::placeholders::_1));
    }

    // void Controller::callbackSubScan_(sensor_msgs::msg::LaserScan::SharedPtr msg)
    // {
    //     this->scan_ranges_ = msg->ranges;
    // }

    geometry_msgs::msg::TwistStamped Controller::computeVelocityCommands(
        const geometry_msgs::msg::PoseStamped &rbt_pose_odom,
        const geometry_msgs::msg::Twist &velocity,
        nav2_core::GoalChecker *goal_checker)
    {
        (void)velocity;     // not used
        (void)goal_checker; // not used

        // check if path exists
        if (global_plan_.poses.empty())
        {
            RCLCPP_WARN_STREAM(node_->get_logger(), "Global plan is empty!");
            return writeCmdVel(0, 0);
        }

        // get rbt's pose in map frame (DO NOT DELETE --> need the next two lines for rbt_pose)
        if (rbt_pose_odom.header.frame_id.empty())
        {
            RCLCPP_ERROR_STREAM(node_->get_logger(), "rbt_pose_odom.header.frame_id is empty!");
            return writeCmdVel(0.0, 0.0);
        }

        geometry_msgs::msg::PoseStamped rbt_pose;
        try
        {
            tf_->transform(rbt_pose_odom, rbt_pose, "map");
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_ERROR_STREAM(node_->get_logger(), "TF(odom->map) failed: " << ex.what());
            return writeCmdVel(0.0, 0.0);
        }

        // get goal pose (contains the "clicked" goal rotation and position)
        geometry_msgs::msg::PoseStamped goal_pose = global_plan_.poses.back();


        // find distance to goal check if is close
        const double d_goal = dist2D(goal_pose.pose.position, rbt_pose.pose.position);
        if (d_goal < xy_goal_thres_)
        {
            RCLCPP_WARN_STREAM(node_->get_logger(), "Close to goal!");
            return writeCmdVel(0, 0);
        }


        // get lookahead point
        const size_t closest_idx = findClosestIdx(global_plan_, rbt_pose);

        const double Ld = std::max(1e-6, desired_lookahead_dist_);

        geometry_msgs::msg::PoseStamped lookahead_pose = findLookaheadPointFromClosest(global_plan_, closest_idx, Ld);

        if (!global_plan_.header.frame_id.empty())
        {
            lookahead_pose.header.frame_id = global_plan_.header.frame_id;
            goal_pose.header.frame_id = global_plan_.header.frame_id;
        }
        else if (!global_plan_.poses.empty() && !global_plan_.poses.front().header.frame_id.empty())
        {
            lookahead_pose.header.frame_id = global_plan_.poses.front().header.frame_id;
            goal_pose.header.frame_id = global_plan_.poses.front().header.frame_id;
        }
        else
        {
            // Path has no frame_id - this shouldn't happen but handle it
            RCLCPP_WARN_STREAM(node_->get_logger(), 
                "Global plan has no frame_id! Using 'map' as fallback.");
            lookahead_pose.header.frame_id = "map";
            goal_pose.header.frame_id = "map";
        }

        // Make TF lookup time consistent
        lookahead_pose.header.stamp = rbt_pose.header.stamp;
        goal_pose.header.stamp = rbt_pose.header.stamp; 

        geometry_msgs::msg::PoseStamped lookahead_robot;
        try
        {
            tf_->transform(lookahead_pose, lookahead_robot, "base_link");
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_ERROR_STREAM(node_->get_logger(),
                "TF(" << lookahead_pose.header.frame_id << "->base_link) failed: " << ex.what());
            return writeCmdVel(0.0, 0.0);
        }

        // const double x_p = lookahead_robot.pose.position.x;
        const double y_p = lookahead_robot.pose.position.y;

        const double c = (2.0 * y_p) / (Ld * Ld);

        double linear_vel = desired_linear_vel_;
        double angular_vel = linear_vel * c;


        // add constraints to velocity and angular
        angular_vel = clampAbs(angular_vel, max_angular_vel_);
        linear_vel = clamp(linear_vel, 0.0, max_linear_vel_);


        return writeCmdVel(linear_vel, angular_vel);
    }

    geometry_msgs::msg::TwistStamped Controller::writeCmdVel(double linear_vel, double angular_vel)
    {
        geometry_msgs::msg::TwistStamped cmd_vel;
        cmd_vel.header.frame_id = "odom";
        cmd_vel.header.stamp = this->node_->now();
        cmd_vel.twist.linear.x = linear_vel;
        cmd_vel.twist.angular.z = angular_vel;
        return cmd_vel;
    }

    // ======================================== DO NOT TOUCH =================================

    void Controller::cleanup() { RCLCPP_INFO_STREAM(this->node_->get_logger(), "Cleaning up plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::activate() { RCLCPP_INFO_STREAM(this->node_->get_logger(), "Activating plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::deactivate() { RCLCPP_INFO_STREAM(this->node_->get_logger(), "Deactivating plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::setSpeedLimit(const double &speed_limit, const bool &percentage)
    {
        (void)speed_limit;
        (void)percentage;
    }

    void Controller::setPlan(const nav_msgs::msg::Path &path) { this->global_plan_ = path; }
}

PLUGINLIB_EXPORT_CLASS(ee4308::turtle::Controller, nav2_core::Controller)