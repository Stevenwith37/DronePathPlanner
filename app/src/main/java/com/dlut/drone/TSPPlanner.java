package com.dlut.drone;

import java.util.ArrayList;
import java.util.List;

/**
 * TSP路径规划器：贪心算法（最近邻法）
 * 兼容三维坐标（仅依赖DistanceUtil，无需修改）
 */
public class TSPPlanner {

    public static List<Point> planPath(List<Point> points) {
        if (points == null || points.size() < 2) {
            return points;
        }

        List<Point> plannedPath = new ArrayList<>();
        List<Point> unvisited = new ArrayList<>(points);

        Point current = unvisited.remove(0);
        plannedPath.add(current);

        while (!unvisited.isEmpty()) {
            Point nearest = findNearestPoint(current, unvisited);
            plannedPath.add(nearest);
            unvisited.remove(nearest);
            current = nearest;
        }

        return plannedPath;
    }

    private static Point findNearestPoint(Point current, List<Point> unvisited) {
        Point nearest = unvisited.get(0);
        double minDistance = DistanceUtil.calculateDistance(current, nearest);

        for (Point p : unvisited) {
            double distance = DistanceUtil.calculateDistance(current, p);
            if (distance < minDistance) {
                minDistance = distance;
                nearest = p;
            }
        }
        return nearest;
    }
}