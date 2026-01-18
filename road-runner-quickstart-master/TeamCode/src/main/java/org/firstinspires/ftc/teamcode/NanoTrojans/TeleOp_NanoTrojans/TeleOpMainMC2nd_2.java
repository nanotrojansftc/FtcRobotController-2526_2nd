package org.firstinspires.ftc.teamcode.NanoTrojans.TeleOp_NanoTrojans;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.Control_Base_NT;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.colorsensors_2ndRobot;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.common_variables;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.controls_top_2ndRobot;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.resources_base;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.resources_top_2ndRobot;

import java.util.List;

@TeleOp(name ="TeleOpMainMC2nd_2", group = "TeleOp")

public class TeleOpMainMC2nd_2 extends LinearOpMode {
    colorsensors_2ndRobot bench ;
    colorsensors_2ndRobot.DetectedColor left;
    colorsensors_2ndRobot.DetectedColor right;
    colorsensors_2ndRobot.DetectedColor back;
    float firsthue ;
    float secondhue;
    float thirdhue;

//    t
    private controls_top_2ndRobot control;
    private resources_top_2ndRobot resources;
    private resources_base resourcesbase;
    private Control_Base_NT driveControl;

    private common_variables comvariables ;

    //private DriveControl_Base driveControl;

    //        BNO055IMU.Parameters parameters = new BNO055IMU.Parameters();
    //        parameters.loggingEnabled = true;
    //        parameters.loggingTag = "IMU";
    //        imu = hardwareMap.get(BNO055IMU.class, "imu");
    //        imu.initialize(parameters);


    private Limelight3A limelight3A;
    private IMU imu;
    //BNO055IMU imu;

    @Override
    public void runOpMode() throws InterruptedException {

        comvariables = new common_variables();
        comvariables.closeShootPower = 0.83;
        //comvariables.apriltagvalue == 21;
        bench = new colorsensors_2ndRobot();
        bench.init(hardwareMap);
        resources = new resources_top_2ndRobot(hardwareMap);
        resourcesbase = new resources_base(hardwareMap);

        driveControl = new Control_Base_NT(hardwareMap);
        control = new controls_top_2ndRobot(resources.shooter, resources.intake, resources.lift1, resources.lift2, resources.lift3);

        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        limelight3A.start(); // This tells Limelight to start looking!
        // IMPORTANT: Pipeline must be an APRILTAG pipeline
        limelight3A.pipelineSwitch(0);

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                );

        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));

        waitForStart();

        resetPosition();
        Thread intakeControlThread = new Thread(new intakeControl());
        Thread shootThread = new Thread(new shooting());
        //Thread limelightThread = new Thread(new limelight());


        //Start 2  threads
        //baseControlThread.start();
        intakeControlThread.start();
        shootThread.start();
        //limelightThread.start();

        //base control thread, let's use road runner's base control which has breaks
        while (!Thread.interrupted() && opModeIsActive())
        {
            driveControl.driveRobot(-gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        }

    }//end of runOpMode



    private class intakeControl implements Runnable {
        boolean clawClosed = false;

        @Override
        public void run() {
            waitForStart();


            while (!Thread.interrupted() && opModeIsActive()) {


                firsthue = bench.getHueValue(bench.colorsensor1,telemetry);
                secondhue = bench.getHueValue(bench.colorsensor2,telemetry);
                thirdhue = bench.getHueValue(bench.colorsensor3,telemetry);

//                telemetry.addData("First color", "%s, Hue=%.2f" , bench.detectByHue(firsthue, telemetry),firsthue);
//                telemetry.addData("Second color", "%s,Hue=%.2f" ,bench.detectByHue(secondhue, telemetry),secondhue);
//                telemetry.addData("Third color", "%s,Hue=%.2f" , bench.detectByHue(thirdhue, telemetry),thirdhue);
//                telemetry.addLine("Detecting color");
//                telemetry.update();

                double intake = -gamepad2.left_stick_y;
                resources.intake.setPower(intake);
//                double shooterpwer = -gamepad2.right_stick_y;
//                resources.shooter.setPower(shooterpwer);
//                if(bench.detectByHue(bench.back,telemetry) == colorsensors.DetectedColor.UNKNOWN) {
//                    // LINEAR SLIDES STUFF - usually right stick
//                    double intake = gamepad2.left_stick_y;
//                    resources.intake.setPower(intake);
//                }
           } // end of while
        } // end of run
    } // end of thread lsControl



    public class shooting implements Runnable{
        @Override
        public void run() {

            waitForStart();
            while (!Thread.interrupted() && opModeIsActive()) {
//              LIFT ARMS
                //game pad 2-  left trigger, bumper, right trigger, bumper

                if (gamepad2.left_bumper){
                    resources.shooter.setPower(comvariables.farShootPower);
                    //resources.lift1.setPosition(comvariables.lift1UpValue);
                }
                if (gamepad2.right_bumper){

                    resources.shooter.setPower(comvariables.closeShootPower);
                    //resources.lift3.setPosition(comvariables.lift3UpValue);
                }

                if (gamepad2.left_trigger>0) {

                    resources.shooter.setPower(-comvariables.farShootPower);

                }

                if (gamepad2.right_trigger>0) {

                    resources.shooter.setPower(0);


                }


                if (gamepad2.dpad_left){
//                    resources.shooter.setPower(comvariables.closeShootPower);
//                    sleep(2500);
                    liftFirst();
                }

                if (gamepad2.dpad_up) {

//                    resources.shooter.setPower(comvariables.closeShootPower);
//                    sleep(2500);
                    liftSecond();
                }

                if (gamepad2.dpad_right){

//                    resources.shooter.setPower(comvariables.closeShootPower);
//                    sleep(2500);
                    liftThird();

                }
                if (gamepad2.dpad_down) {
                    //do intake
                    //resources.intake.setPower(1);
                }

                //move all lifts down
                if (gamepad2.y){
                    //rotate();
                    resetPosition();

                }

                if (gamepad2.x){
                    //rotate();
                    if(comvariables.apriltagvalue == 21)
                        shootGPP(false);
                    else if(comvariables.apriltagvalue == 22)
                        shootPGP(false);
                    else if(comvariables.apriltagvalue == 23)
                        shootPPG(false);
                }

                if (gamepad2.a) {

//                    resources.shooter.setPower(comvariables.closeShootPower);
//                    sleep(2500);
                    liftgreen();
                }

                if (gamepad2.b) {

//                    resources.shooter.setPower(comvariables.closeShootPower);
//                    sleep(2500);
                    liftpurple();
                }

            }
        }
    }

    private void resetPosition()
    {
        resources.lift1.setPosition(comvariables.lift1DownValue);
        resources.lift2.setPosition(comvariables.lift2DownValue);
        resources.lift3.setPosition(comvariables.lift3DownValue);
    }
    public class limelight implements Runnable {

        boolean foundAprilTag = false;
        boolean foundTowerTag = false;

        private volatile boolean running = true;
        @Override
        public void run() {

            waitForStart();
            while (running && opModeIsActive()) {
                // Update robot yaw for accurate botpose
                YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
                limelight3A.updateRobotOrientation(orientation.getYaw());

                LLResult llResult = limelight3A.getLatestResult();

                LLResult result = limelight3A.getLatestResult();
                if (result != null && result.isValid()) {

                    List<LLResultTypes.FiducialResult> fiducials =
                            result.getFiducialResults();

                    telemetry.addData("AprilTags Detected", fiducials.size());

                    for (LLResultTypes.FiducialResult tag : fiducials) {
                        telemetry.addData("AprilTag ID", tag.getFiducialId());
                        if (comvariables.apriltagvalue >= 21 && comvariables.apriltagvalue <= 23) {
                            comvariables.apriltagvalue = tag.getFiducialId();
                            foundAprilTag = true;
                            telemetry.addData("Found April Tag ", comvariables.apriltagvalue);
                            telemetry.update();
                            running = false; // stop loop
                            break;

                        } else {
                            comvariables.towervalue = tag.getFiducialId();
                            foundTowerTag = true;
                        }
                        //21 GPP    22 PGP   23 PPG
                    }


                } else {
                    telemetry.addData("Limelight", "No Targets");
                    telemetry.update();
                }

                if (foundAprilTag) {
                    limelight3A.stop();
                    running = false;
                    telemetry.addData("Found April Tag ", comvariables.apriltagvalue);
                    telemetry.update();

                }

            }

        }
    }


    private void shootGPP( boolean isFar)
    {
        if(isFar)
            resources.shooter.setPower(comvariables.farShootPower);
        else
            resources.shooter.setPower(comvariables.closeShootPower);
        sleep(3000);

        liftgreen();
        sleep(1500);
        liftpurple();
        sleep(1500);
        liftpurple();

    }

    private void shootPGP( boolean isFar)
    {
        if(isFar)
            resources.shooter.setPower(comvariables.farShootPower);
        else
            resources.shooter.setPower(comvariables.closeShootPower);
        sleep(3000);


        liftpurple();
        sleep(1500);
        liftgreen();
        sleep(1500);
        liftpurple();

    }

    private void shootPPG(boolean isFar)
    {
        if(isFar)
            resources.shooter.setPower(comvariables.farShootPower);
        else
            resources.shooter.setPower(comvariables.closeShootPower);
        sleep(3000);

        liftpurple();
        sleep(1500);
        liftpurple();
        sleep(1500);
        liftgreen();



    }

    private boolean liftgreen()
    {
//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);

        if(bench.detectByHue(bench.colorsensor3,telemetry) == colorsensors_2ndRobot.DetectedColor.GREEN)
            liftThird();
        else if(bench.detectByHue(bench.colorsensor2,telemetry) == colorsensors_2ndRobot.DetectedColor.GREEN)
            liftSecond();
        else if(bench.detectByHue(bench.colorsensor1,telemetry) == colorsensors_2ndRobot.DetectedColor.GREEN)
            liftFirst();
        else   //rotate
        {

            return false;
        }

        return true;
    }

    private boolean liftpurple()
    {

        if (bench.detectByHue(bench.colorsensor3,telemetry) == colorsensors_2ndRobot.DetectedColor.PURPLE)
            liftThird();
        else if(bench.detectByHue(bench.colorsensor2,telemetry) == colorsensors_2ndRobot.DetectedColor.PURPLE)
            liftSecond();
        else if(bench.detectByHue(bench.colorsensor1,telemetry) == colorsensors_2ndRobot.DetectedColor.PURPLE)
            liftFirst();
        else   //rotate
        {

            return false;
        }

        return true;
    }


    private void liftFirst()
    {

//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);
        resources.lift1.setPosition(comvariables.lift1UpValue);
        sleep(800);


    }
    private void liftSecond()
    {

//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);
        resources.lift2.setPosition(comvariables.lift2UpValue);
        sleep(800);

    }
    private void liftThird()
    {

//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);
        resources.lift3.setPosition(comvariables.lift3UpValue);
        sleep(800);

    }


}//end of big class









