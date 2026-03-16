package com.dlut.drone;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * 灰狼优化算法（GWO）无人机三维路径规划
 * 无第三方依赖，适配Android环境
 */
public class GWOUAVPlanner {

    // UAV配置参数
    private Point startPosition;
    private Point endPosition;
    private int pointNum; // 中间点数量
    private List<NoFlyZone> noFlyZones;
    // 坐标约束
    private double xMin = 0, xMax = 1000;
    private double yMin = 0, yMax = 1000;
    private double zMin = 0, zMax = 500;
    // ✅ 核心修复：将searchAgents定义为类成员变量
    private int searchAgents;

    // 禁飞区模型
    public static class NoFlyZone {
        double x, y, height, radius;

        public NoFlyZone(double x, double y, double height, double radius) {
            this.x = x;
            this.y = y;
            this.height = height;
            this.radius = radius;
        }

        // 判断三维点是否在禁飞区内
        public boolean isPointInside(Point point) {
            double distanceThreshold = 0.2;
            double distanceXY = Math.sqrt(Math.pow(point.x - x, 2) + Math.pow(point.y - y, 2));
            return distanceXY <= radius + distanceThreshold
                    && point.z >= 0
                    && point.z <= height;
        }
    }

    // 默认构造方法
    public GWOUAVPlanner() {
        this.startPosition = new Point(10, 10, 25);
        this.endPosition = new Point(500, 500, 300);
        this.pointNum = 10;
        this.searchAgents = 50; // ✅ 初始化默认搜索代理数量
        this.noFlyZones = new ArrayList<>();
        initializeNoFlyZones();
        validatePositions();
    }

    // 自定义构造方法
    public GWOUAVPlanner(Point start, Point end, int pointNum) {
        this.startPosition = start;
        this.endPosition = end;
        this.pointNum = pointNum;
        this.searchAgents = 50; // ✅ 初始化默认搜索代理数量
        this.noFlyZones = new ArrayList<>();
        initializeNoFlyZones();
        validatePositions();
    }

    // 初始化禁飞区
    private void initializeNoFlyZones() {
        noFlyZones.add(new NoFlyZone(20, 50, 30, 10));
        noFlyZones.add(new NoFlyZone(40, 30, 30, 10));
        noFlyZones.add(new NoFlyZone(65, 20, 20, 10));
        noFlyZones.add(new NoFlyZone(80, 80, 60, 10));
        noFlyZones.add(new NoFlyZone(70, 75, 99, 10));
        noFlyZones.add(new NoFlyZone(95, 88, 50, 10));
        noFlyZones.add(new NoFlyZone(100, 110, 120, 10));
        noFlyZones.add(new NoFlyZone(120, 150, 100, 10));
        noFlyZones.add(new NoFlyZone(125, 140, 50, 10));
        noFlyZones.add(new NoFlyZone(140, 130, 120, 10));
        noFlyZones.add(new NoFlyZone(180, 180, 150, 10));
        noFlyZones.add(new NoFlyZone(200, 190, 50, 10));
        noFlyZones.add(new NoFlyZone(250, 230, 120, 10));
        noFlyZones.add(new NoFlyZone(270, 233, 450, 10));
        noFlyZones.add(new NoFlyZone(299, 320, 500, 10));
        noFlyZones.add(new NoFlyZone(323, 320, 466, 10));
        noFlyZones.add(new NoFlyZone(340, 340, 470, 10));
        noFlyZones.add(new NoFlyZone(380, 360, 500, 10));
        noFlyZones.add(new NoFlyZone(340, 340, 480, 10));
        noFlyZones.add(new NoFlyZone(380, 360, 400, 10));
        noFlyZones.add(new NoFlyZone(380, 360, 410, 10));
        noFlyZones.add(new NoFlyZone(440, 440, 480, 10));
        noFlyZones.add(new NoFlyZone(480, 460, 500, 10));
        noFlyZones.add(new NoFlyZone(480, 460, 500, 10));
    }

    // 校验起点/终点是否在禁飞区
    private void validatePositions() {
        if (!isPositionValid(startPosition)) {
            throw new IllegalArgumentException("起点在禁飞区内！");
        }
        if (!isPositionValid(endPosition)) {
            throw new IllegalArgumentException("终点在禁飞区内！");
        }
    }

    // 判断单个点是否合法
    public boolean isPositionValid(Point point) {
        for (NoFlyZone zone : noFlyZones) {
            if (zone.isPointInside(point)) {
                return false;
            }
        }
        return true;
    }

    // 灰狼优化算法核心
    public List<Point> optimizePath(int searchAgents, int maxIterations) {
        // ✅ 接收外部传入的搜索代理数量
        this.searchAgents = searchAgents;
        Random random = new Random();
        int dim = pointNum * 3;
        double[][] positions = initializePositions(dim, random);

        double[] alphaPos = new double[dim];
        double alphaScore = Double.POSITIVE_INFINITY;
        double[] betaPos = new double[dim];
        double betaScore = Double.POSITIVE_INFINITY;
        double[] deltaPos = new double[dim];
        double deltaScore = Double.POSITIVE_INFINITY;

        for (int iter = 0; iter < maxIterations; iter++) {
            // ✅ 使用 this.searchAgents 引用类成员变量
            for (int i = 0; i < this.searchAgents; i++) {
                double fitness = calculateFitness(positions[i]);
                if (fitness < alphaScore) {
                    deltaScore = betaScore;
                    deltaPos = betaPos.clone();
                    betaScore = alphaScore;
                    betaPos = alphaPos.clone();
                    alphaScore = fitness;
                    alphaPos = positions[i].clone();
                } else if (fitness < betaScore) {
                    deltaScore = betaScore;
                    deltaPos = betaPos.clone();
                    betaScore = fitness;
                    betaPos = positions[i].clone();
                } else if (fitness < deltaScore) {
                    deltaScore = fitness;
                    deltaPos = positions[i].clone();
                }
            }

            double a = 2 - iter * (2.0 / maxIterations);
            for (int i = 0; i < this.searchAgents; i++) {
                for (int j = 0; j < dim; j++) {
                    positions[i][j] = updateWolfPosition(positions[i], j, a, alphaPos, betaPos, deltaPos, random);
                }
            }
            enforceBounds(positions);
        }
        return convertToPath(alphaPos);
    }

    // 初始化搜索代理位置
    private double[][] initializePositions(int dim, Random random) {
        // ✅ 核心修复：使用 this.searchAgents 引用类成员变量
        double[][] positions = new double[this.searchAgents][dim];
        for (int i = 0; i < this.searchAgents; i++) {
            for (int j = 0; j < dim; j++) {
                if (j % 3 == 0) {
                    positions[i][j] = xMin + (xMax - xMin) * random.nextDouble();
                } else if (j % 3 == 1) {
                    positions[i][j] = yMin + (yMax - yMin) * random.nextDouble();
                } else {
                    positions[i][j] = zMin + (zMax - zMin) * random.nextDouble();
                }
            }
        }
        return positions;
    }

    // 计算适应度
    private double calculateFitness(double[] position) {
        List<Point> path = convertToPath(position);
        double totalDistance = 0;
        double collisionPenalty = 0;
        for (int i = 0; i < path.size() - 1; i++) {
            totalDistance += DistanceUtil.calculateDistance(path.get(i), path.get(i + 1));
        }
        for (Point point : path) {
            if (!isPositionValid(point)) {
                collisionPenalty += 1000;
            }
        }
        return totalDistance + collisionPenalty;
    }

    // 转换为路径
    private List<Point> convertToPath(double[] position) {
        List<Point> path = new ArrayList<>();
        path.add(startPosition);
        for (int i = 0; i < pointNum; i++) {
            int startIdx = i * 3;
            path.add(new Point(
                    position[startIdx],
                    position[startIdx + 1],
                    position[startIdx + 2]
            ));
        }
        path.add(endPosition);
        return path;
    }

    // 更新灰狼位置
    private double updateWolfPosition(double[] currentPos, int idx, double a,
                                      double[] alphaPos, double[] betaPos, double[] deltaPos, Random random) {
        double r1 = random.nextDouble();
        double r2 = random.nextDouble();
        double A1 = 2 * a * r1 - a;
        double C1 = 2 * r2;

        double r3 = random.nextDouble();
        double r4 = random.nextDouble();
        double A2 = 2 * a * r3 - a;
        double C2 = 2 * r4;

        double r5 = random.nextDouble();
        double r6 = random.nextDouble();
        double A3 = 2 * a * r5 - a;
        double C3 = 2 * r6;

        double X1 = alphaPos[idx] - A1 * Math.abs(C1 * alphaPos[idx] - currentPos[idx]);
        double X2 = betaPos[idx] - A2 * Math.abs(C2 * betaPos[idx] - currentPos[idx]);
        double X3 = deltaPos[idx] - A3 * Math.abs(C3 * deltaPos[idx] - currentPos[idx]);

        return (X1 + X2 + X3) / 3;
    }

    // 边界约束
    private void enforceBounds(double[][] positions) {
        for (int i = 0; i < positions.length; i++) {
            for (int j = 0; j < positions[i].length; j++) {
                if (j % 3 == 0) {
                    positions[i][j] = Math.max(xMin, Math.min(xMax, positions[i][j]));
                } else if (j % 3 == 1) {
                    positions[i][j] = Math.max(yMin, Math.min(yMax, positions[i][j]));
                } else {
                    positions[i][j] = Math.max(zMin, Math.min(zMax, positions[i][j]));
                }
            }
        }
    }

    // 计算路径总长度
    public double calculatePathTotalDistance(List<Point> path) {
        double total = 0;
        for (int i = 0; i < path.size() - 1; i++) {
            total += DistanceUtil.calculateDistance(path.get(i), path.get(i + 1));
        }
        return total;
    }

    // Getter/Setter
    public Point getStartPosition() { return startPosition; }
    public Point getEndPosition() { return endPosition; }
    public List<NoFlyZone> getNoFlyZones() { return noFlyZones; }
}