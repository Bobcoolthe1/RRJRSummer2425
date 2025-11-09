package org.firstinspires.ftc.teamcode;

public class BoundaryBox {
    private Point corner1;
    private Point corner2;

    public BoundaryBox(Point p1, Point p2) {
        this.corner1 = p1;
        this.corner2 = p2;
    }

    public boolean isInside(Point robotPos) {
        double minX = Math.min(corner1.x, corner2.x);
        double maxX = Math.max(corner1.x, corner2.x);
        double minY = Math.min(corner1.y, corner2.y);
        double maxY = Math.max(corner1.y, corner2.y);

        return robotPos.x >= minX && robotPos.x <= maxX &&
                robotPos.y >= minY && robotPos.y <= maxY;
    }

    public Point getSafePoint() {
        double safeX = (corner1.x + corner2.x) / 2.0;
        double safeY = (corner1.y + corner2.y) / 2.0;
        return new Point(safeX, safeY);
    }
}