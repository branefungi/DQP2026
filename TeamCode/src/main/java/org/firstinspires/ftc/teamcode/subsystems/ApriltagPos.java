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
    private double rangeCorrection = 0;
    private int stillReadings = 0;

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

    public void setFound(boolean found){
        this.found = found;
    }

    /** Inches added to the camera's floor distance, for x/y only (height is unchanged) */
    public void setRangeCorrection(double n) { rangeCorrection = n; }
    public void setX(double n) { x = n; }
    public void setY(double n) { y = n; }
    public void setZ(double n) { z = n; }
    public void setPose(double x, double y, double z){
        if(Double.isFinite(x)) {
            setX(x);
        }
        if(Double.isFinite(x)) {
            setY(y);
        }
        if(Double.isFinite(x)) {
            setZ(z);
        }
    }

    public void setStatus(Status status){ this.status = status; }
    public boolean isFound(){ return found; }

    /** Call for each reading taken while parked. Parked readings are the most accurate */
    public void countStillReading(){ stillReadings++; }
    /** true once there are enough parked readings to stop trusting ones taken while moving */
    public boolean isConfirmed(){ return stillReadings >= 10; }

    /** Raw filtered tag position */
    public double x() { return x; }
    public double y() { return y; }
    public double z(){ return z; }
    public Status status(){ return status; }
    public Status gate(){ return lastGate; }

    /** Field-heading (radians) pointing "back into the goal" for the current gate, or NaN if unknown */
    private double intoGoalHeading() {
        return Math.toRadians(intoDeg);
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
        update(alpha, alpha, X, Y, heading, elevation, dist);
    }

    /** alphaXY and alphaZ are how much of the new reading to mix in (0 = keep the old value, 1 = replace it) */
    public void update(double alphaXY, double alphaZ, double X, double Y, double heading, double elevation, double dist){
        double phi = Math.PI/2 - elevation;
        double floorDist = dist * Math.sin(phi) + rangeCorrection;
        double x2 = X + floorDist * Math.cos(heading);
        double y2 = Y + floorDist * Math.sin(heading);
        double z2 = RobotConstants.CAMERA_HEIGHT + dist * Math.cos(phi);
        if(Double.isFinite(x2) && Double.isFinite(y2) && Double.isFinite(z2)) {
            found = true;
            zLast = z;
            x = x * (1 - alphaXY) + x2 * alphaXY;
            y = y * (1 - alphaXY) + y2 * alphaXY;
            z = z * (1 - alphaZ) + z2 * alphaZ;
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
    private double intoDeg = Double.NaN; // NaN = no offset

    public ApriltagPos(double X, double Y, double Z, double intoDeg) {
        this(X, Y, Z);
        this.intoDeg = intoDeg;
    }
    public double findRange(double X, double Y){
        return Math.hypot(targetX() - X, targetY() - Y);
    }

    public double findAngle(double X, double Y) {
        return Math.toDegrees(Math.atan2(targetY() - Y, targetX() - X));
    }

    @NonNull
    public String toString() {
        return "(" + Math.round(x * 100)/100.0 + "," + Math.round(y * 100)/100.0 + "," + Math.round(z * 100)/100.0 + ")";
    }
}