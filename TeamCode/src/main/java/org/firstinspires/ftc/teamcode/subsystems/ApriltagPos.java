package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

public class ApriltagPos {
    private boolean found;
    private double x;
    private double y;
    private double z;
    private double zLast;
    private double zV;
    private double zVLast;
    public enum Status{
        ACTIVE,
        RISING,
        FALLING,
        INACTIVE,
        NEITHER
    }
    private Status status;
    // last definite gate reading, so the offset doesn't flicker off while z passes through the 33–48 band
    private Status lastGate;

    public ApriltagPos(double X, double Y, double Z) {
        found = false;
        x = X;
        y = Y;
        z = Z;
        zLast = Double.NaN;
        zV = Double.NaN;
        zVLast = Double.NaN;
        status = Status.NEITHER;
        lastGate = Status.NEITHER;
    }

    public void setX(double n) { x = n; }
    public void setY(double n) { y = n; }
    public void setZ(double n) { z = n; }
    public void setStatus(Status status){ this.status = status; }
    public boolean isFound(){ return found; }

    /** Raw filtered tag position */
    public double x() { return x; }
    public double y() { return y; }
    public double z(){ return z; }
    public Status status(){ return status; }
    public Status gate(){ return lastGate; }

    /** Field-heading (radians) pointing "back into the goal" for the current gate, or NaN if unknown */
    private double intoGoalHeading() {
        switch (lastGate) {
            case ACTIVE:   return Math.toRadians(RobotConstants.HIVE_INTO_GOAL_ACTIVE_DEG);
            case INACTIVE: return Math.toRadians(RobotConstants.HIVE_INTO_GOAL_INACTIVE_DEG);
            default:       return Double.NaN;
        }
    }

    /** Aim point = tag position pushed HIVE_OFFSET inches into the goal */
    public double targetX() {
        double h = intoGoalHeading();
        return Double.isNaN(h) ? x : x + RobotConstants.HIVE_OFFSET * Math.cos(h);
    }

    public double targetY() {
        double h = intoGoalHeading();
        return Double.isNaN(h) ? y : y + RobotConstants.HIVE_OFFSET * Math.sin(h);
    }

    public void update(double alpha, double X, double Y, double heading, double elevation, double dist){
        double phi = Math.PI/2 - elevation;
        double x2 = X + dist * Math.cos(heading) * Math.sin(phi);
        double y2 = Y + dist * Math.sin(heading) * Math.sin(phi);
        double z2 = RobotConstants.CAMERA_HEIGHT + dist * Math.cos(phi);
        if(Double.isFinite(x2) && Double.isFinite(y2) && Double.isFinite(z2)) {
            found = true;
            zLast = z;
            x = x * (1 - alpha) + x2 * alpha;
            y = y * (1 - alpha) + y2 * alpha;
            z = z * (1 - alpha) + z2 * alpha;
        }
        if(found){
            if(z > 48) {
                status = Status.ACTIVE;
            }else if(z < 33){
                status = Status.INACTIVE;
            }else{
                status = Status.NEITHER;
            }
            if (status == Status.ACTIVE || status == Status.INACTIVE) {
                lastGate = status;
            }
        }
    }

    public double findRange(double X, double Y){
        return Math.hypot(targetX() - X, targetY() - Y);
    }

    public double findAngle(double X, double Y) {
        return Math.toDegrees(Math.atan2(targetY() - Y, targetX() - X));
    }

    @NonNull
    public String toString() {
        return "(" + Math.round(x * 100)/100.0 + "," + Math.round(y * 100)/100.0 + "," + Math.round(z * 100)/100.0 + ")"
                + " -> aim (" + Math.round(targetX() * 100)/100.0 + "," + Math.round(targetY() * 100)/100.0 + ") " + lastGate;
    }
}