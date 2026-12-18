package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;

@TeleOp(name = "Dist Sensor Test", group = "Teleops")
public class DistanceSensorTest extends LinearOpMode {

    private AnalogInput[] transferSensors;
    private static final double MAX_VOLTS = 3.3;
    private static final double MAX_DISTANCE_MM = 1000.0;

    @Override
    public void runOpMode() {
        // Map the analog device from the hardware configuration
        transferSensors = new AnalogInput[]{
                hardwareMap.get(AnalogInput.class, "ds1"),
                hardwareMap.get(AnalogInput.class, "ds2"),
                hardwareMap.get(AnalogInput.class, "ds3"),
                hardwareMap.get(AnalogInput.class, "ds4"),
        };

        // Wait for PLAY
        waitForStart();

        // Main loop
        while (opModeIsActive()) {
            for(AnalogInput sensor : transferSensors){
                // Read sensor voltage (0.0–3.3V)
                double volts = sensor.getVoltage();

                // Convert voltage to distance in millimeters (linear mapping)
                double distanceMM = (volts / MAX_VOLTS) * MAX_DISTANCE_MM;
                telemetry.addData("volts", volts);
                telemetry.addData("distance", distanceMM);
            }
            telemetry.update();
        }
    }
}