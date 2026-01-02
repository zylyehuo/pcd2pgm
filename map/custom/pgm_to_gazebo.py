#!/usr/bin/env python3

import cv2
import numpy as np
import os
import sys

def pgm_to_gazebo_world(pgm_file, output_world_file, resolution=0.05, wall_height=2.0, wall_thickness=0.1):
    """
    将PGM文件转换为Gazebo world文件
    """
    
    # 读取PGM文件
    img = cv2.imread(pgm_file, cv2.IMREAD_GRAYSCALE)
    if img is None:
        print(f"Error: Could not read PGM file {pgm_file}")
        return False
    
    height, width = img.shape
    print(f"Image size: {width} x {height}")
    print(f"Pixel value range: {img.min()} to {img.max()}")
    
    # 生成world文件内容
    world_content = generate_world_content(img, resolution, wall_height, wall_thickness)
    
    # 保存world文件
    with open(output_world_file, 'w') as f:
        f.write(world_content)
    
    print(f"Gazebo world file saved: {output_world_file}")
    return True

def generate_world_content(img, resolution, wall_height, wall_thickness):
    """
    生成Gazebo world文件内容
    """
    
    height, width = img.shape
    
    world_content = f"""<?xml version="1.0"?>
<sdf version="1.7">
  <world name="pgm_generated_world">
    
    <!-- Environment -->
    <include>
      <uri>model://sun</uri>
    </include>

    <!-- Ground Plane -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>{width * resolution * 1.2} {height * resolution * 1.2}</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>{width * resolution * 1.2} {height * resolution * 1.2}</size>
            </plane>
          </geometry>
          <material>
            <script>
              <uri>file://media/materials/scripts/gazebo.material</uri>
              <name>Gazebo/Grey</name>
            </script>
          </material>
        </visual>
      </link>
      <pose>0 0 0 0 0 0</pose>
    </model>
    
    <!-- Generated walls from PGM -->
"""
    
    # 分析图像并生成墙壁
    wall_id = 0
    
    # 计算偏移量，使地图居中
    offset_x = -width * resolution / 2
    offset_y = height * resolution / 2
    
    # 简化：只在占据像素位置放置墙壁块
    for y in range(height):
        for x in range(width):
            pixel_value = img[y, x]
            
            # 如果是占据区域（黑色或深色），则放置墙壁
            if pixel_value < 50:  # 阈值可以调整，0是完全黑色
                # 计算世界坐标
                world_x = offset_x + x * resolution
                world_y = offset_y - y * resolution  # 注意Y轴方向
                
                wall_template = f"""
    <model name="wall_{wall_id:05d}">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <box>
              <size>{wall_thickness} {wall_thickness} {wall_height}</size>
            </box>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <box>
              <size>{wall_thickness} {wall_thickness} {wall_height}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.8 0.2 0.2 1</ambient>
            <diffuse>0.8 0.2 0.2 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
      <pose>{world_x} {world_y} {wall_height/2} 0 0 0</pose>
    </model>"""
                
                world_content += wall_template
                wall_id += 1
                
                # 显示进度
                if wall_id % 1000 == 0:
                    print(f"Generated {wall_id} walls...")
                
                # 限制墙壁数量，避免文件过大（可选）
                if wall_id > 5000:  # 最多5000个墙壁块
                    print("Reached maximum wall limit (5000), stopping...")
                    break
        
        if wall_id > 5000:
            break
    
    world_content += """
  </world>
</sdf>"""
    
    print(f"Total generated walls: {wall_id}")
    return world_content

def main():
    if len(sys.argv) < 3:
        print("Usage: python3 pgm_to_gazebo.py <input.pgm> <output.world> [resolution] [wall_height] [wall_thickness]")
        print("Example: python3 pgm_to_gazebo.py drone_map_01.pgm drone_map_01.world 0.05 2.0 0.1")
        print("")
        print("Parameters:")
        print("  resolution:    地图分辨率 (meters/pixel), default: 0.05")
        print("  wall_height:   墙壁高度 (meters), default: 2.0")
        print("  wall_thickness:墙壁厚度 (meters), default: 0.1")
        sys.exit(1)
    
    pgm_file = sys.argv[1]
    output_world = sys.argv[2]
    resolution = float(sys.argv[3]) if len(sys.argv) > 3 else 0.05
    wall_height = float(sys.argv[4]) if len(sys.argv) > 4 else 2.0
    wall_thickness = float(sys.argv[5]) if len(sys.argv) > 5 else 0.1
    
    # 检查输入文件是否存在
    if not os.path.exists(pgm_file):
        print(f"Error: Input file '{pgm_file}' does not exist!")
        sys.exit(1)
    
    print("Starting PGM to Gazebo World conversion...")
    print(f"Input PGM: {pgm_file}")
    print(f"Output World: {output_world}")
    print(f"Resolution: {resolution} m/pixel")
    print(f"Wall Height: {wall_height} m")
    print(f"Wall Thickness: {wall_thickness} m")
    print("-" * 50)
    
    success = pgm_to_gazebo_world(pgm_file, output_world, resolution, wall_height, wall_thickness)
    
    if success:
        print("-" * 50)
        print("Conversion completed successfully!")
        print(f"You can now open the world file with: gazebo {output_world}")
    else:
        print("Conversion failed!")
        sys.exit(1)

if __name__ == "__main__":
    main()
