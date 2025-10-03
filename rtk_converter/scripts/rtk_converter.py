#!/usr/bin/env python3

import rospy
import math
from sensor_msgs.msg import NavSatFix
from nmea_msgs.msg import Sentence
from geometry_msgs.msg import TwistStamped

class RTKConverter:
    def __init__(self):
        rospy.init_node('rtk_converter')
        
        # 订阅Gazebo的GPS数据
        self.gps_sub = rospy.Subscriber('/rtk/fix', NavSatFix, self.gps_callback)
        
        # 发布RTK格式的数据
        self.rtk_fix_pub = rospy.Publisher('/rtk/rtk_fix', NavSatFix, queue_size=10)
        self.nmea_pub = rospy.Publisher('/rtk/nmea', Sentence, queue_size=10)
        self.vel_pub = rospy.Publisher('/rtk/velocity', TwistStamped, queue_size=10)
        
        # 初始化变量
        self.last_position = None
        self.last_time = None
        
        rospy.loginfo("RTK转换器节点已启动")

    def gps_callback(self, msg):
        # 增强Gazebo GPS数据的精度，模拟RTK
        rtk_fix = NavSatFix()
        rtk_fix.header = msg.header
        rtk_fix.status = msg.status
        rtk_fix.latitude = msg.latitude
        rtk_fix.longitude = msg.longitude
        rtk_fix.altitude = msg.altitude
        
        # 设置RTK级别的高精度协方差
        rtk_fix.position_covariance[0] = 0.01  # xx (m^2)
        rtk_fix.position_covariance[4] = 0.01  # yy (m^2)
        rtk_fix.position_covariance[8] = 0.02  # zz (m^2)
        rtk_fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        
        # 发布增强后的RTK定位数据
        self.rtk_fix_pub.publish(rtk_fix)
        
        # 生成并发布NMEA语句
        nmea_msg = self.generate_nmea(rtk_fix)
        self.nmea_pub.publish(nmea_msg)
        
        # 计算并发布速度
        if self.last_position is not None and self.last_time is not None:
            vel_msg = self.calculate_velocity(rtk_fix)
            self.vel_pub.publish(vel_msg)
        
        self.last_position = (rtk_fix.latitude, rtk_fix.longitude, rtk_fix.altitude)
        self.last_time = rospy.Time.now()

    def generate_nmea(self, fix):
        # 生成GPGGA NMEA语句
        nmea_msg = Sentence()
        nmea_msg.header = fix.header
        
        # 转换经纬度为NMEA格式
        lat_deg = int(fix.latitude)
        lat_min = (fix.latitude - lat_deg) * 60
        lat_dir = 'N' if fix.latitude >= 0 else 'S'
        
        lon_deg = int(fix.longitude)
        lon_min = (fix.longitude - lon_deg) * 60
        lon_dir = 'E' if fix.longitude >= 0 else 'W'
        
        # 构建GPGGA语句
        from datetime import datetime
        now = datetime.utcnow()
        time_str = now.strftime("%H%M%S.%f")[:-3]
        
        nmea_sentence = f"GPGGA,{time_str},{abs(lat_deg):02d}{lat_min:.7f},{lat_dir},{abs(lon_deg):03d}{lon_min:.7f},{lon_dir},4,12,0.9,{fix.altitude:.3f},M,0.0,M,,"
        
        # 计算校验和
        checksum = 0
        for char in nmea_sentence:
            checksum ^= ord(char)
        
        nmea_msg.sentence = f"${nmea_sentence}*{checksum:02X}"
        return nmea_msg

    def calculate_velocity(self, current_fix):
        # 计算基于位置变化的速度
        current_time = rospy.Time.now()
        dt = (current_time - self.last_time).to_sec()
        
        if dt > 0:
            # 简单计算速度（实际应用中应使用更精确的方法）
            dx = (current_fix.longitude - self.last_position[1]) * 111320 * math.cos(math.radians(current_fix.latitude))
            dy = (current_fix.latitude - self.last_position[0]) * 110574
            dz = current_fix.altitude - self.last_position[2]
            
            vx = dx / dt
            vy = dy / dt
            vz = dz / dt
        else:
            vx, vy, vz = 0, 0, 0
        
        vel_msg = TwistStamped()
        vel_msg.header.stamp = current_time
        vel_msg.header.frame_id = "rtk_gps"
        vel_msg.twist.linear.x = vx
        vel_msg.twist.linear.y = vy
        vel_msg.twist.linear.z = vz
        
        return vel_msg

if __name__ == '__main__':
    try:
        converter = RTKConverter()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass