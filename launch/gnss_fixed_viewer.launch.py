#!/usr/bin/env python3
# Copyright 2025 Abudori
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """
    GNSS Fixed Viewer のLaunchファイル

    アンテナの数や名前を変更したい場合は、下記のリストを編集してください。
    antenna_names, navpvt_topics, fix_topics の3つのリストは同じ長さである必要があります。

    ログレベルの変更：
    - デフォルト: INFO（5秒ごとのサマリーのみ表示）
    - DEBUG: トピック受信時の詳細ログも表示
      → log_level を 'debug' に変更してください
    """

    # ===== アンテナ設定 =====
    # アンテナ名のリスト（2個でも4個でも、任意の数に変更可能）
    antenna_names = [
        'base_gps_left',
        'base_gps_right',
        'rover_gps_left',
        'rover_gps_right',
    ]

    # NavPVTトピックのリスト（アンテナ名と同じ順序で指定）
    navpvt_topics = [
        '/base_gps_left/navpvt',
        '/base_gps_right/navpvt',
        '/rover_gps_left/navpvt',
        '/rover_gps_right/navpvt',
    ]

    # Fixトピックのリスト（アンテナ名と同じ順序で指定）
    fix_topics = [
        '/base_gps_left/fix',
        '/base_gps_right/fix',
        '/rover_gps_left/fix',
        '/rover_gps_right/fix',
    ]

    # ログレベル設定
    # 'info' = 5秒ごとのサマリーのみ (デフォルト)
    # 'debug' = トピック受信時の詳細ログも表示
    log_level = 'info'
    # log_level = 'debug'  # デバッグモードにする場合はこちらのコメントを外す
    # ========================

    return LaunchDescription([
        Node(
            package='gnss_fixed_viewer',
            executable='gnss_fixed_viewer_node',
            name='gnss_fixed_viewer',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[{
                'antenna_names': antenna_names,
                'navpvt_topics': navpvt_topics,
                'fix_topics': fix_topics,
            }],
        ),
    ])
