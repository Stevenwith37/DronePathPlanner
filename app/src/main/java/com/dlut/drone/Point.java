package com.dlut.drone;

/**
 * 三维坐标点模型：支持室内三维平面坐标、室外经纬度+高度坐标
 */
public class Point {
    // 室内三维平面坐标（单位：米）
    public double x, y, z;
    // 室外经纬度+高度坐标（纬度/经度：度；高度：米）
    public double lat, lng, alt;
    // 坐标模式：INDOOR-室内三维，OUTDOOR-室外经纬度+高度
    public enum CoordMode { INDOOR, OUTDOOR }
    public CoordMode mode;

    // 室内三维坐标构造方法（x,y,z）
    public Point(double x, double y, double z) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.mode = CoordMode.INDOOR;
    }

    // 室外经纬度+高度构造方法
    public Point(double lat, double lng, double alt, CoordMode mode) {
        this.lat = lat;
        this.lng = lng;
        this.alt = alt;
        this.mode = mode;
    }

    // 兼容旧版二维构造（z轴默认0）
    public Point(double x, double y) {
        this(x, y, 0.0);
    }

    // 重写toString，方便显示三维坐标
    @Override
    public String toString() {
        if (mode == CoordMode.INDOOR) {
            return String.format("(%.1f, %.1f, %.1f)", x, y, z);
        } else {
            return String.format("(%.3f, %.3f, %.1f)", lat, lng, alt);
        }
    }
}