#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
可视化检测结果脚本
用于显示RGB图像和检测框
"""

import json
import sys
import os
import argparse
from PIL import Image, ImageDraw, ImageFont
import numpy as np

# 定义颜色列表（用于不同类别的检测框）
COLORS = [
    (255, 0, 0),      # 红色
    (0, 255, 0),      # 绿色
    (0, 0, 255),      # 蓝色
    (255, 255, 0),    # 黄色
    (255, 0, 255),    # 洋红色
    (0, 255, 255),    # 青色
    (128, 0, 128),    # 紫色
    (255, 165, 0),    # 橙色
    (128, 128, 0),    # 橄榄色
    (0, 128, 128),    # 青色
]

def load_ppm_image(filename):
    """加载PPM格式的RGB图像"""
    try:
        with open(filename, 'rb') as f:
            # 读取PPM头
            header = f.readline().strip()
            if header != b'P6':
                print(f"Error: {filename} is not a P6 PPM file")
                return None
            
            # 读取宽度和高度
            width_height = f.readline().strip().decode('utf-8')
            while width_height.startswith('#'):
                width_height = f.readline().strip().decode('utf-8')
            
            width, height = map(int, width_height.split())
            
            # 读取最大像素值
            maxval = f.readline().strip().decode('utf-8')
            while maxval.startswith('#'):
                maxval = f.readline().strip().decode('utf-8')
            
            # 读取RGB数据
            data = f.read(width * height * 3)
            if len(data) != width * height * 3:
                print(f"Error: Incomplete image data in {filename}")
                return None
            
            # 转换为numpy数组并重塑为图像
            img_array = np.frombuffer(data, dtype=np.uint8)
            img_array = img_array.reshape((height, width, 3))
            
            # 转换为PIL Image
            img = Image.fromarray(img_array, 'RGB')
            return img
    except Exception as e:
        print(f"Error loading PPM image: {e}")
        return None

def load_detections(json_filename):
    """加载检测结果JSON文件"""
    try:
        with open(json_filename, 'r', encoding='utf-8') as f:
            data = json.load(f)
        return data
    except Exception as e:
        print(f"Error loading detection JSON: {e}")
        return None

def draw_detections(image, detections_data, output_filename=None):
    """在图像上绘制检测框"""
    draw = ImageDraw.Draw(image)
    
    # 尝试加载字体（如果可用，使用更大的字体以便更清晰）
    font = None
    font_small = None
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 18)
        font_small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 14)
    except:
        try:
            font = ImageFont.truetype("arial.ttf", 18)
            font_small = ImageFont.truetype("arial.ttf", 14)
        except:
            try:
                # 尝试使用系统默认字体，但设置更大尺寸
                font = ImageFont.load_default()
                font_small = ImageFont.load_default()
            except:
                font = None
                font_small = None
    
    if 'detections' not in detections_data:
        print("Warning: No detections found in JSON file")
        return image
    
    detection_count = len(detections_data['detections'])
    print(f"Drawing {detection_count} detection boxes...")
    
    for i, det in enumerate(detections_data['detections']):
        bbox = det['bbox']
        class_id = det['class_id']
        confidence = det['confidence']
        
        # 获取边界框坐标
        xmin = int(bbox['xmin'])
        ymin = int(bbox['ymin'])
        xmax = int(bbox['xmax'])
        ymax = int(bbox['ymax'])
        
        # 选择颜色（根据类别ID）
        color = COLORS[class_id % len(COLORS)]
        
        # 为标签使用高对比度颜色组合
        # 使用红色、黄色、绿色等更明显的颜色作为标签背景
        label_colors = [
            (255, 0, 0),      # 红色
            (255, 165, 0),    # 橙色
            (0, 255, 0),      # 绿色
            (255, 255, 0),    # 黄色
            (0, 0, 255),      # 蓝色
            (255, 0, 255),   # 洋红色
        ]
        label_bg_color = label_colors[class_id % len(label_colors)]
        
        # 绘制边界框（加粗以便更明显）
        draw.rectangle([xmin, ymin, xmax, ymax], outline=color, width=3)
        
        # 绘制标签背景和文本
        label_text = f"Class {class_id}: {confidence:.2f}"
        
        # 计算标签位置：优先放在检测框上方，如果空间不足则放在框内
        label_height = 25  # 增大标签高度以便更清晰
        label_y = ymin - label_height
        
        # 如果标签会超出图像顶部，放在框内
        if label_y < 0:
            label_y = ymin + 5
        
        # 确保标签不会超出图像底部
        if label_y + label_height > image.size[1]:
            label_y = image.size[1] - label_height - 5
        
        # 估算文本宽度（根据字符数，增大以便更清晰）
        label_width = len(label_text) * 10 + 12  # 每个字符约10像素，加12像素边距
        
        # 确保标签不会超出图像右边界
        if xmin + label_width > image.size[0]:
            label_width = image.size[0] - xmin - 5
        
        try:
            # 尝试使用textbbox获取精确的文本尺寸（但不覆盖我们设置的最小尺寸）
            try:
                bbox_text = draw.textbbox((xmin, label_y), label_text, font=font_small)
                text_width = bbox_text[2] - bbox_text[0]
                text_height = bbox_text[3] - bbox_text[1]
                # 使用textbbox的宽度，但确保高度至少为20像素
                label_width = max(text_width + 12, len(label_text) * 10 + 12)
                label_height = max(text_height + 8, 25)  # 确保最小高度为25像素
                
                # 调整位置以确保在图像内
                if bbox_text[1] < 0:
                    label_y = 0
                if bbox_text[3] > image.size[1]:
                    label_y = image.size[1] - label_height - 2
            except:
                # textbbox不可用，使用估算值（已设置好的值）
                pass
            
            # 绘制标签背景（使用高对比度颜色）
            # 先绘制黑色边框以提高对比度
            draw.rectangle([xmin - 1, label_y - 1, xmin + label_width + 1, label_y + label_height + 1], 
                          fill=(0, 0, 0), outline=(0, 0, 0), width=1)
            
            # 绘制彩色背景
            draw.rectangle([xmin, label_y, xmin + label_width, label_y + label_height], 
                          fill=label_bg_color)
            
            # 绘制标签边框（使用检测框颜色，加粗）
            draw.rectangle([xmin, label_y, xmin + label_width, label_y + label_height], 
                          outline=(255, 255, 255), width=2)  # 白色边框以提高可见性
            
            # 绘制标签文本（白色，居中）
            text_x = xmin + 6
            # 计算文本垂直居中位置
            try:
                # 尝试获取文本高度以计算居中位置
                try:
                    bbox_text = draw.textbbox((text_x, label_y), label_text, font=font_small)
                    text_height = bbox_text[3] - bbox_text[1]
                    text_y = label_y + (label_height - text_height) // 2
                except:
                    # 如果无法获取文本高度，使用估算值
                    text_y = label_y + label_height // 2 - 6  # 估算文本高度为12像素
            except:
                text_y = label_y + 6
            
            # 确保文本位置在标签范围内
            text_y = max(label_y + 2, min(text_y, label_y + label_height - 12))
            
            # 绘制文本（多次绘制以加粗效果）
            text_color = (255, 255, 255)  # 白色
            try:
                # 尝试使用指定字体
                draw.text((text_x, text_y), label_text, fill=text_color, font=font_small)
                # 绘制两次以加粗（稍微偏移）
                draw.text((text_x + 1, text_y + 1), label_text, fill=text_color, font=font_small)
            except:
                try:
                    # 如果指定字体失败，使用默认字体
                    draw.text((text_x, text_y), label_text, fill=text_color)
                    # 绘制两次以加粗
                    draw.text((text_x + 1, text_y + 1), label_text, fill=text_color)
                except Exception as e:
                    print(f"Warning: Could not draw text for detection {i+1}: {e}")
                    # 最后的备用方案：使用最简单的文本绘制
                    try:
                        draw.text((text_x, text_y), label_text, fill=text_color)
                    except:
                        pass
            
            # 调试输出：显示标签位置和尺寸
            print(f"    Label: '{label_text}' at ({xmin}, {label_y}), size={label_width}x{label_height}, text_at=({text_x}, {text_y}), bg_color={label_bg_color}")
        except Exception as e:
            # 如果所有方法都失败，使用最简单的绘制方式
            print(f"Warning: Failed to draw label for detection {i+1}: {e}")
            label_y = max(3, min(ymin + 3, image.size[1] - 18))
            draw.rectangle([xmin, label_y, xmin + label_width, label_y + 15], fill=color)
            draw.text((xmin + 2, label_y + 1), label_text, fill=(255, 255, 255))
        
        print(f"  Detection {i+1}: Class {class_id}, Confidence {confidence:.3f}, "
              f"BBox [{xmin}, {ymin}, {xmax}, {ymax}]")
    
    return image

def main():
    parser = argparse.ArgumentParser(description='可视化检测结果')
    parser.add_argument('--image', '-i', type=str, 
                       default='debug_first_frame_rgb_with_detections.ppm',
                       help='RGB图像文件路径 (PPM格式)')
    parser.add_argument('--json', '-j', type=str,
                       default='debug_first_frame_detections.json',
                       help='检测结果JSON文件路径')
    parser.add_argument('--output', '-o', type=str,
                       default='visualized_detections.png',
                       help='输出图像文件路径')
    parser.add_argument('--show', '-s', action='store_true',
                       help='显示图像（使用系统默认图像查看器）')
    
    args = parser.parse_args()
    
    # 检查文件是否存在
    if not os.path.exists(args.image):
        print(f"Error: Image file not found: {args.image}")
        sys.exit(1)
    
    if not os.path.exists(args.json):
        print(f"Error: JSON file not found: {args.json}")
        sys.exit(1)
    
    # 加载图像
    print(f"Loading image: {args.image}")
    image = load_ppm_image(args.image)
    if image is None:
        sys.exit(1)
    
    print(f"Image size: {image.size[0]}x{image.size[1]}")
    
    # 加载检测结果
    print(f"Loading detections: {args.json}")
    detections_data = load_detections(args.json)
    if detections_data is None:
        sys.exit(1)
    
    json_width = detections_data.get('image_width', image.size[0])
    json_height = detections_data.get('image_height', image.size[1])
    print(f"Image dimensions in JSON: {json_width}x{json_height}")
    print(f"Actual image dimensions: {image.size[0]}x{image.size[1]}")
    print(f"Detection count: {detections_data.get('detection_count', 0)}")
    
    # 如果JSON中的图像尺寸与实际图像尺寸不同，需要缩放检测框坐标
    if json_width != image.size[0] or json_height != image.size[1]:
        print(f"Scaling detection boxes from {json_width}x{json_height} to {image.size[0]}x{image.size[1]}")
        scale_x = image.size[0] / json_width
        scale_y = image.size[1] / json_height
        
        # 缩放检测框坐标
        for det in detections_data['detections']:
            bbox = det['bbox']
            bbox['xmin'] = bbox['xmin'] * scale_x
            bbox['ymin'] = bbox['ymin'] * scale_y
            bbox['xmax'] = bbox['xmax'] * scale_x
            bbox['ymax'] = bbox['ymax'] * scale_y
            bbox['center_x'] = bbox['center_x'] * scale_x
            bbox['center_y'] = bbox['center_y'] * scale_y
            bbox['width'] = bbox['width'] * scale_x
            bbox['height'] = bbox['height'] * scale_y
    
    # 绘制检测框
    image_with_detections = draw_detections(image.copy(), detections_data)
    
    # 保存结果
    print(f"Saving visualized image to: {args.output}")
    image_with_detections.save(args.output)
    print(f"Successfully saved visualized image!")
    
    # 如果需要显示图像
    if args.show:
        print("Opening image viewer...")
        image_with_detections.show()

if __name__ == '__main__':
    main()

