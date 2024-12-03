#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@author: zhuyuqanqi@sensetime.com
@file: projection.py
@time: 2022/8/4
@desc:
"""
import math
import numpy as np
import pyproj


# code copy from hdmap sdk, consider replace with their API.
# or cancel coordination transform between SUMO & SenseautoAD
class Transform(object):

    def __init__(self, transform_config=''):
        self.zone = "51"
        if transform_config != '':
            self.parser(transform_config)

        # const values:
        self.kSemimajorAxis = 6378137
        self.kSemiminorAxis = 6356752.3142
        self.kFirstEccentricitySquared = 6.69437999014 * 0.001
        self.kSecondEccentricitySquared = 6.73949674228 * 0.001
        self.kFlattening = 1 / 298.257223563

        origin_lon = 121.91738493939852
        origin_lat = 30.87151691096628
        origin_height = 0.0
        self.originllh = np.array((origin_lon, origin_lat, origin_height))
        self.set_origin(self.originllh)

    def set_origin(self, originllh):
        origin_longitude_rad = self.deg2Rad(originllh[0])
        origin_latitude_rad = self.deg2Rad(originllh[1])
        origin_altitude_m = originllh[2]
        self.originllh = np.array([originllh[0], originllh[1], originllh[2]])
        # Compute ECEF of ENU origin
        self.origin_ecef = self.LLH2ECEF(originllh)
        # Compute ECEF<-->ENU's matrices
        # https://en.wikipedia.org/wiki/Geographic_coordinate_conversion#From_ECEF_to_ENU
        sLon = math.sin(origin_longitude_rad)
        sLat = math.sin(origin_latitude_rad)
        cLon = math.cos(origin_longitude_rad)
        cLat = math.cos(origin_latitude_rad)
        self.matrix_ecef_to_enu = np.mat(np.zeros((3, 3)))
        self.matrix_ecef_to_enu[0, 0] = -sLon
        self.matrix_ecef_to_enu[0, 1] = cLon
        self.matrix_ecef_to_enu[0, 2] = 0.0
        self.matrix_ecef_to_enu[1, 0] = -sLat * cLon
        self.matrix_ecef_to_enu[1, 1] = -sLat * sLon
        self.matrix_ecef_to_enu[1, 2] = cLat
        self.matrix_ecef_to_enu[2, 0] = cLat * cLon
        self.matrix_ecef_to_enu[2, 1] = cLat * sLon
        self.matrix_ecef_to_enu[2, 2] = sLat
        self.matrix_enu_to_ecef = self.matrix_ecef_to_enu.T

    def deg2Rad(self, deg):
        return (deg * math.pi) / 180.0

    def rad2Deg(self, rad):
        return (rad * 180.0) / math.pi

    def warp_rel_to_abs(self, car_pose, roadmark):
        cos_val = np.cos(car_pose[2])
        sin_val = np.sin(car_pose[2])
        pt_x = roadmark[0] * cos_val - roadmark[1] * sin_val + car_pose[0]
        pt_y = roadmark[1] * cos_val + roadmark[0] * sin_val + car_pose[1]
        return (pt_x, pt_y)

    def warp_abs_to_rel(self, car_pose, roadmark):
        cos_val = np.cos(car_pose[2])
        sin_val = np.sin(car_pose[2])
        base_pt = (roadmark[0] - car_pose[0], roadmark[1] - car_pose[1])
        pt_x = base_pt[0] * cos_val + base_pt[1] * sin_val
        pt_y = base_pt[1] * cos_val - base_pt[0] * sin_val
        return (pt_x, pt_y)

    def LLH2ECEF(self, llh):
        # // https://github.com/dpq/pysatel/blob/master/pysatel/coord.py#L44
        lon = llh[0]
        lat = llh[1]
        height = llh[2] if len(llh) == 3 else 0
        lon_rad = self.deg2Rad(lon)
        lat_rad = self.deg2Rad(lat)
        altitude = height
        xi = math.sqrt(
            1 - self.kFirstEccentricitySquared * math.sin(lat_rad) * math.sin(
                lat_rad))
        ecef_x = (self.kSemimajorAxis / xi + altitude) * math.cos(
            lat_rad) * math.cos(lon_rad)
        ecef_y = (self.kSemimajorAxis / xi + altitude) * math.cos(
            lat_rad) * math.sin(lon_rad)
        ecef_z = (self.kSemimajorAxis / xi * (
            1 - self.kFirstEccentricitySquared) + altitude) * math.sin(
            lat_rad)
        ecef = np.array((ecef_x, ecef_y, ecef_z))
        return ecef

    def ECEF2LLH(self, ecef):
        # Convert ECEF coordinates to geodetic coordinates.
        # J. Zhu, "Conversion of Earth-centered Earth-fixed coordinates
        # to geodetic coordinates," IEEE Transactions on Aerospace and
        # Electronic Systems, vol. 30, pp. 957-961, 1994.

        r = math.sqrt(ecef[0] * ecef[0] + ecef[1] * ecef[1])
        Esq = self.kSemimajorAxis * self.kSemimajorAxis - self.kSemiminorAxis \
              * self.kSemiminorAxis
        F = 54 * self.kSemiminorAxis * self.kSemiminorAxis * ecef[2] * ecef[2]
        G = r * r + (1 - self.kFirstEccentricitySquared) * ecef[2] * ecef[
            2] - self.kFirstEccentricitySquared * Esq
        C = (self.kFirstEccentricitySquared *
             self.kFirstEccentricitySquared * F * r * r) / math.pow(G, 3)
        S = np.cbrt(1 + C + math.sqrt(C * C + 2 * C))
        P = F / (3 * math.pow((S + 1 / S + 1), 2) * G * G)
        Q = math.sqrt(1 + 2 * self.kFirstEccentricitySquared *
                      self.kFirstEccentricitySquared * P)
        r_0 = -(P * self.kFirstEccentricitySquared * r) / (1 + Q) + math.sqrt(
            0.5 * self.kSemimajorAxis * self.kSemimajorAxis * (
                1 + 1.0 / Q) - P * (
                1 - self.kFirstEccentricitySquared) * ecef[2] * ecef[2] / (
                Q * (1 + Q)) - 0.5 * P * r * r)
        U = math.sqrt(
            math.pow((r - self.kFirstEccentricitySquared * r_0), 2) + ecef[2] *
            ecef[2])
        V = math.sqrt(
            math.pow((r - self.kFirstEccentricitySquared * r_0), 2) + (
                1 - self.kFirstEccentricitySquared) * ecef[2] * ecef[2])
        Z_0 = self.kSemiminorAxis * self.kSemiminorAxis * ecef[2] / (
            self.kSemimajorAxis * V)

        lla = (self.rad2Deg(math.atan2(ecef[1], ecef[0])),
               self.rad2Deg(math.atan(
                   (ecef[2] + self.kSecondEccentricitySquared * Z_0) / r)),
               U * (1 - self.kSemiminorAxis * self.kSemiminorAxis / (
                   self.kSemimajorAxis * V)))
        return lla

    def ECEF2ENU(self, ecef):
        delta_ecef = np.zeros(3)
        delta_ecef.shape = (3, 1)
        delta_ecef[0] = ecef[0] - self.origin_ecef[0]
        delta_ecef[1] = ecef[1] - self.origin_ecef[1]
        delta_ecef[2] = ecef[2] - self.origin_ecef[2]
        vec_enu = self.matrix_ecef_to_enu * delta_ecef
        enu_x = float(vec_enu[0, 0])
        enu_y = float(vec_enu[1, 0])
        enu_z = float(vec_enu[2, 0])
        enu = [enu_x, enu_y, enu_z]
        return enu

    def ENU2ECEF(self, enu):
        vec_enu = np.zeros(3)
        vec_enu.shape = (3, 1)
        vec_enu[0] = enu[0]
        vec_enu[1] = enu[1]
        vec_enu[2] = enu[2]
        delta_ecef = self.matrix_enu_to_ecef * vec_enu;
        ecef = (delta_ecef[0, 0] + self.origin_ecef[0],
                delta_ecef[1, 0] + self.origin_ecef[1],
                delta_ecef[2, 0] + self.origin_ecef[2])
        return ecef

    def LLH2ENU(self, PointLLH):
        PointECEF = self.LLH2ECEF(PointLLH)
        PointENU = self.ECEF2ENU(PointECEF)
        return PointENU

    def ENU2LLH(self, PointENU):
        PointECEF = self.ENU2ECEF(PointENU)
        PointLLH = self.ECEF2LLH(PointECEF)
        return PointLLH

    def UTM2ENU(self, PointUTM):
        wgs_x, wgs_y = self.UTM2LLH((float(PointUTM[0]), float(PointUTM[1])))
        PointLLH = np.array((wgs_x, wgs_y, 0))
        return self.LLH2ENU(PointLLH)

    def SIM2ENU(self, PointSIM):
        return self.UTM2ENU((PointSIM[0] + 397972.7422, PointSIM[1] + 3418468.556))

    def ENU2UTM(self, enu):
        PointLLH = self.ENU2LLH(enu)
        PointUTM = self.LLH2UTM((float(PointLLH[0]), float(PointLLH[1])))
        return PointUTM

    def ENU2SIM(self, PointUTM):
        x, y = self.ENU2UTM(PointUTM)[:2]
        return x - 397972.7422, y - 3418468.556, 0

    def UTM2LLH(self, utm_pt):
        myProj = pyproj.Proj(
            "+proj=utm +zone={} +ellps=WGS84".format(self.zone))
        return myProj(utm_pt[0], utm_pt[1], inverse=True)

    def LLH2UTM(self, gps_pt):
        myProj = pyproj.Proj(
            "+proj=utm +zone={} +ellps=WGS84".format(self.zone))
        return myProj(gps_pt[0], gps_pt[1], inverse=False)
