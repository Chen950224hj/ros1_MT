#!/usr/bin/env python
from __future__ import absolute_import
import rospy
from gpscom.msg import Gpscom
from serial import Serial
import math


class GPCHC:
    def __init__(self):
        self.flag = False
        self.GPS_Week = 0
        self.GPS_Time = 0
        self.heading = 0.0  #
        self.pitch = 0.0
        self.roll = 0.0
        self.Wx = 0.0  #
        self.Wy = 0.0  #
        self.Wz = 0.0  #
        self.Ax = 0.0  #
        self.Ay = 0.0  #
        self.Az = 0.0  #
        self.lat = 0.0
        self.lon = 0.0
        self.altitute = 0.0
        self.ve = 0.0
        self.vn = 0.0
        self.vu = 0.0
        self.v = 0.0
        self.nsv1 = 0
        self.nsv2 = 0
        self.status = 0
        self.age = 0.0

    def Parse(self, text):
        texts = []
        texts = text.split(',')
        self.GPS_Week = float(texts[1])
        self.GPS_Time = float(texts[2])
        self.heading = float(texts[3])  #
        self.pitch = float(texts[4])
        self.roll = float(texts[5])
        self.Wx = float(texts[6])  #
        self.Wy = float(texts[7])  #
        self.Wz = float(texts[8])  #
        self.Ax = float(texts[9])  #
        self.Ay = float(texts[10])  #
        self.Az = float(texts[11])  #
        self.lat = float(texts[12])
        self.lon = float(texts[13])
        self.altitute = float(texts[14])
        self.ve = float(texts[15])
        self.vn = float(texts[16])
        self.vu = float(texts[17])
        self.v = float(texts[18])
        self.nsv1 = float(texts[19])
        self.nsv2 = float(texts[20])
        self.status = float(texts[21])
        self.age = float(texts[22])


class GPNEU:
    def __init__(self):
        self.flag = False
        self.GPS_Time = 0
        self.x = 0.0  #
        self.y = 0.0

    def Parse(self, text):
        texts = []
        texts = text.split(',')
        self.GPS_Time = float(texts[1])
        self.x = float(texts[3])
        self.y = float(texts[2])


def parse(text, gpchc, gpneu):
    texts = []
    # rint(text)
    texts = text.split(',')
    if texts[0] == "$GPCHC":
        gpchc.Parse(text)
    if texts[0] == "$GPNEU":
        gpneu.Parse(text)


if __name__ == '__main__':
    pub = rospy.Publisher('gps_data', Gpscom, queue_size=1)  # topic
    rospy.init_node('gps', anonymous=True)
    r = rospy.Rate(100)
    gpchc = GPCHC()
    gpneu = GPNEU()
    com_gps = Serial('/dev/ttyS1', 115200, timeout=0.5)
    while not rospy.is_shutdown():

        try:
            line = com_gps.readline()
            parse(line.decode().strip(), gpchc, gpneu)
        except Exception as e:
            print(e)
        
        gps_msg = Gpscom()
        gps_msg.e = gpneu.x
        gps_msg.n = gpneu.y
        gps_msg.Heading = gpchc.heading
        gps_msg.Roll = gpchc.roll
        gps_msg.Pitch = gpchc.pitch
        gps_msg.Status = gpchc.status
        gps_msg.vel = gpchc.v
        gps_msg.Altitude = gpchc.altitute
        gps_msg.acc_x = gpchc.Ax
        gps_msg.acc_y = gpchc.Ay
        gps_msg.acc_z = gpchc.Az
        pub.publish(gps_msg)
        r.sleep()
