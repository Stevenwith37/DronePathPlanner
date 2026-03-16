package com.dlut.drone;

/**
 * 三维距离计算工具类：支持室内三维平面/室外经纬度+高度距离
 */
public class DistanceUtil {

    // 地球半径（米）
    private static final double EARTH_RADIUS = 6371000;

    /**
     * 计算两点间三维距离（自动识别坐标模式）
     * @param p1 点1
     * @param p2 点2
     * @return 三维距离（单位：米）
     */
    public static double calculateDistance(Point p1, Point p2) {
        if (p1.mode != p2.mode) {
            throw new IllegalArgumentException("两点坐标模式必须一致！");
        }

        // 室内三维：欧几里得距离（x,y,z）
        if (p1.mode == Point.CoordMode.INDOOR) {
            return calculateIndoor3DDistance(p1, p2);
        }
        // 室外：球面距离（经纬度）+ 高度差（三维）
        else {
            return calculateOutdoor3DDistance(p1, p2);
        }
    }

    /**
     * 室内三维平面距离（欧几里得公式扩展z轴）
     */
    private static double calculateIndoor3DDistance(Point p1, Point p2) {
        double dx = p2.x - p1.x;
        double dy = p2.y - p1.y;
        double dz = p2.z - p1.z;
        return Math.sqrt(dx*dx + dy*dy + dz*dz);
    }

    /**
     * 室外三维距离：球面距离（经纬度） + 高度差（垂直距离）
     */
    private static double calculateOutdoor3DDistance(Point p1, Point p2) {
        // 先计算经纬度球面距离（二维）
        double lat1 = Math.toRadians(p1.lat);
        double lng1 = Math.toRadians(p1.lng);
        double lat2 = Math.toRadians(p2.lat);
        double lng2 = Math.toRadians(p2.lng);

        double dLat = lat2 - lat1;
        double dLng = lng2 - lng1;

        double a = Math.sin(dLat / 2) * Math.sin(dLat / 2) +
                Math.cos(lat1) * Math.cos(lat2) *
                        Math.sin(dLng / 2) * Math.sin(dLng / 2);
        double c = 2 * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));
        double planarDistance = EARTH_RADIUS * c;

        // 再计算高度差（垂直距离）
        double dAlt = p2.alt - p1.alt;

        // 三维距离 = √(平面距离² + 高度差²)
        return Math.sqrt(planarDistance*planarDistance + dAlt*dAlt);
    }
}