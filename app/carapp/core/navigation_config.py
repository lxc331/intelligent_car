"""Navigation parameters derived from the car vendor's installed Nav2 files.

This module is also copied into the session's temporary directory on the car.
It has no ROS or GUI imports and never edits the vendor's configuration.
"""
import copy

if __package__:
    from .drive_speed import navigation_speed
else:
    from drive_speed import navigation_speed


def navigation_parameters(vendor, controller, map_path, speed):
    speed = navigation_speed(speed)
    params = copy.deepcopy(vendor)
    for key, value in controller.items():
        params[key] = copy.deepcopy(value)
    def node(name):
        return params.setdefault(name, {}).setdefault('ros__parameters', {})
    node('map_server').update(yaml_filename=map_path, use_sim_time=False, frame_id='map')
    node('amcl').update(set_initial_pose=False, scan_topic='/scan_raw',
                        update_min_d=0., update_min_a=0.,
                        robot_model_type='nav2_amcl::OmniMotionModel',
                        base_frame_id='base_footprint', global_frame_id='map', odom_frame_id='odom')
    planner = node('planner_server')
    planner['GridBased'] = dict(plugin='nav2_navfn_planner/NavfnPlanner',
                               tolerance=.05, use_astar=True, allow_unknown=False)
    planner['planner_plugins'] = ['GridBased']
    control = node('controller_server')
    control.update(controller_frequency=15., min_x_velocity_threshold=.001,
                   min_y_velocity_threshold=.001, min_theta_velocity_threshold=.001)
    control.setdefault('progress_checker', {}).update(required_movement_radius=.04,
                                                       movement_time_allowance=20.)
    control.setdefault('general_goal_checker', {}).update(xy_goal_tolerance=.06,
                                                          yaw_goal_tolerance=.20)
    follow = control.setdefault('FollowPath', {})
    follow.update(min_vel_x=0., min_vel_y=0., max_vel_x=speed, max_vel_y=0.,
                  max_vel_theta=.35, max_speed_xy=speed, min_speed_xy=0.,
                  min_speed_theta=0., trans_stopped_velocity=.01,
                  acc_lim_x=.20, decel_lim_x=-.30, acc_lim_theta=.50,
                  decel_lim_theta=-.50, vx_samples=12, vy_samples=1,
                  vtheta_samples=20, sim_time=1.7, xy_goal_tolerance=.06)
    critics = list(follow.get('critics',[]))
    if 'ObstacleFootprint' not in critics:
        critics.append('ObstacleFootprint')
    follow['critics'] = critics
    follow['ObstacleFootprint.scale'] = 1.
    # 车身实测约 0.30 × 0.18 m（含夹爪），加 1 cm padding 后为 0.20 前 /
    # 0.10 后 / ±0.09 半宽；与 navigation.sandbox_footprint 保持一致。
    footprint = '[[0.19,0.08],[0.19,-0.08],[-0.09,-0.08],[-0.09,0.08]]'
    for name in ('global_costmap', 'local_costmap'):
        cost = params.setdefault(name, {}).setdefault(name, {}).setdefault('ros__parameters', {})
        cost.update(robot_base_frame='base_footprint', footprint=footprint,
                    footprint_padding=.01, resolution=.025,
                    always_send_full_costmap=True, use_sim_time=False)
        cost.pop('robot_radius', None)
        cost.setdefault('inflation_layer', {}).update(inflation_radius=.20, cost_scaling_factor=5.)
        # 激光障碍层显式写入：vendor 配置里没有这一层时，代价图完全看不到实时
        # 障碍，Nav2 的碰撞检测和车端净空判定都会落空，避障无从谈起。
        layer = cost.setdefault('obstacle_layer', {})
        layer.setdefault('plugin', 'nav2_costmap_2d::ObstacleLayer')
        layer.update(enabled=True, observation_sources='scan')
        layer['scan'] = dict(layer.get('scan') or {}, topic='/scan_raw', data_type='LaserScan',
                             clearing=True, marking=True, max_obstacle_height=2.,
                             min_obstacle_height=0., obstacle_max_range=2.5,
                             obstacle_min_range=0., raytrace_max_range=3.,
                             raytrace_min_range=0.)
        plugins = [name for name in (cost.get('plugins') or []) if name != 'inflation_layer']
        if 'obstacle_layer' not in plugins:
            plugins.append('obstacle_layer')
        plugins.append('inflation_layer')
        cost['plugins'] = plugins
        for name in ('voxel_layer',):
            if name in cost:
                cost[name].setdefault('scan', {}).update(topic='/scan_raw')
    smooth = node('velocity_smoother')
    smooth.update(max_velocity=[speed, 0., .35], min_velocity=[0., 0., -.35],
                  max_accel=[.20, 0., .50], max_decel=[-.30, 0., -.50],
                  velocity_timeout=.35, smoothing_frequency=10.)
    node('behavior_server').update(max_rotational_vel=.35, min_rotational_vel=.05,
                                    rotational_acc_lim=.50)
    return params


LAUNCH_SOURCE = r'''
import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
 root=os.path.dirname(__file__)
 token=os.path.basename(root).removeprefix('carapp_nav_')
 config=root+'/nav2.yaml'
 raw='/carapp_nav_'+token+'/raw_cmd_vel'
 smooth='/carapp_nav_'+token+'/smoothed_cmd_vel'
 road=os.path.isfile(root+'/keepout.yaml')
 # Only a sandbox controller goes through the owner's predictive input.
 # Recovery/ordinary Nav2 commands keep their original smoother input.
 pursuit='/carapp_nav_'+token+'/pursuit_cmd_vel' if road else raw
 specs=[('nav2_map_server','map_server','map_server',[]),
        ('nav2_amcl','amcl','amcl',[]),
        ('nav2_controller','controller_server','controller_server',[('cmd_vel',pursuit)]),
        ('nav2_planner','planner_server','planner_server',[]),
        ('nav2_smoother','smoother_server','smoother_server',[]),
        ('nav2_behaviors','behavior_server','behavior_server',[('cmd_vel',raw)]),
        ('nav2_bt_navigator','bt_navigator','bt_navigator',[]),
        ('nav2_velocity_smoother','velocity_smoother','velocity_smoother',
          [('cmd_vel',raw),('cmd_vel_smoothed',smooth)])]
 if road:
  specs[0:0]=[('nav2_map_server','map_server','sandbox_mask_server',[]),
              ('nav2_map_server','costmap_filter_info_server','sandbox_filter_info_server',[])]
 nodes=[Node(package=package,executable=executable,name=name,
             parameters=[config],remappings=remaps,
             arguments=['--ros-args','--log-level','warn','--disable-external-lib-logs'],
             output='screen') for package,executable,name,remaps in specs]
 nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
                   name='carapp_navigation_lifecycle',output='screen',
                   parameters=[{'autostart':True,'use_sim_time':False,
                                'node_names':[spec[2] for spec in specs],
                                'bond_timeout':2.0}]))
 return LaunchDescription(nodes)
'''
