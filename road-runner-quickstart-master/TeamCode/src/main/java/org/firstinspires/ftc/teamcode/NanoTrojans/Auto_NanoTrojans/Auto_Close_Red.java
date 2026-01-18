package org.firstinspires.ftc.teamcode.NanoTrojans.Auto_NanoTrojans;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.colorsensors;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.colorsensors_2ndRobot;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.controls_top_2ndRobot;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.resources_top_2ndRobot;
import org.firstinspires.ftc.teamcode.NanoTrojans.Lib_NanoTrojans.common_variables;

import java.util.List;


@Autonomous(name = "Auto_Close_Red")
public class Auto_Close_Red extends LinearOpMode {

    private resources_top_2ndRobot resources;
    private controls_top_2ndRobot control;
    colorsensors_2ndRobot bench ;
    private int carousel;

    CRServo fspin;
    CRServo rspin;
    CRServo lspin;

    boolean foundAprilTag = false;
    boolean foundTowerTag = false;

    private common_variables comvariables ;

    private Limelight3A limelight3A;
    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        //Servo servo = hardwareMap.servo.get("backclaw");
        resources = new resources_top_2ndRobot(hardwareMap);
        control = new controls_top_2ndRobot(resources.shooter, resources.intake, resources.lift1, resources.lift2, resources.lift3);
        bench = new colorsensors_2ndRobot();
        bench.init(hardwareMap);
        carousel = 0;

        comvariables = new common_variables();
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");

        // IMPORTANT: Pipeline must be an APRILTAG pipeline
        limelight3A.pipelineSwitch(0);
        limelight3A.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)

        telemetry.setMsTransmissionInterval(11);
        /*
         * Starts polling for data.  If you neglect to call start(), getLatestResult() will return null.
         */
        limelight3A.start();
        resetPosition();

        waitForStart();

        if(opModeIsActive()) {
            int position = 1;
            telemetry.addData("Position during Init", position);
            telemetry.update();


            Pose2d initialPose = new Pose2d(0, 0, 0);
            TrajectoryActionBuilder step1 = drive.actionBuilder(initialPose)
                    .lineToX(-9);

            Action MoveToCage1 = step1.build();

            Actions.runBlocking(
                    new SequentialAction(

                            MoveToCage1

                    )
            );
            sleep(1000);


//        Actions.runBlocking(
//               drive.actionBuilder(new Pose2d(0, 0, 0))
//                       .lineToX(-5)
//                       //.stopAndAdd(new ServoAction(resourcesTop.lil, 0))
//
//                        //.strafeTo(new Vector2d(20, -20))
//                        //.splineTo(new Vector2d(5, 10), 0)
//
//                        .build());

            LLResult result = limelight3A.getLatestResult();
            if (result != null && result.isValid()) {

                List<LLResultTypes.FiducialResult> fiducials =
                        result.getFiducialResults();

                telemetry.addData("AprilTags Detected", fiducials.size());

                for (LLResultTypes.FiducialResult tag : fiducials) {
                    telemetry.addData("AprilTag ID", tag.getFiducialId());
                    if( comvariables.apriltagvalue >=21 &&  comvariables.apriltagvalue <=23)
                    {
                        comvariables.apriltagvalue = tag.getFiducialId();
                        foundAprilTag = true;

                    }
                    else {
                        comvariables.towervalue = tag.getFiducialId();
                        foundTowerTag = true;
                    }
                    //21 GPP    22 PGP   23 PPG
                }

                double tx = result.getTx(); // How far left or right the target is (degrees)
                double ty = result.getTy(); // How far up or down the target is (degrees)
                double ta = result.getTa(); // How big the target looks (0%-100% of the image)

                telemetry.addData("Target X", tx);
                telemetry.addData("Target Y", ty);
                telemetry.addData("Target Area", ta);
                telemetry.update();
            } else {
                telemetry.addData("Limelight", "No Targets");
                telemetry.update();
            }

            if(foundAprilTag ) {
                limelight3A.stop();
                telemetry.addData("Found April Tag ", comvariables.apriltagvalue );
                telemetry.update();
            }

            if(comvariables.apriltagvalue == 21)
                shootGPP(false);
            else if(comvariables.apriltagvalue == 22)
                shootPGP(false);
            else if(comvariables.apriltagvalue == 23)
                shootPPG(false);
            //rotate();
            resetPosition();
            sleep(1000);

//        Pose2d initialPose = new Pose2d(0, 0, 0);
//        TrajectoryActionBuilder step1 = drive.actionBuilder(initialPose)
//                .lineToX(5)
//                .strafeTo(new Vector2d(2, 6));
//        Action MoveToCage1 = step1.build();
//
//        Actions.runBlocking(
//                new SequentialAction(
//
//                        MoveToCage1
//
//                )
//        );
        }
    }

    private void resetPosition()
    {
        resources.lift1.setPosition(comvariables.lift1DownValue);
        resources.lift2.setPosition(comvariables.lift2DownValue);
        resources.lift3.setPosition(comvariables.lift3DownValue);
    }
    private void shootGPP( boolean isFar)
    {
        if(isFar)
            resources.shooter.setPower(comvariables.farShootPower);
        else
            resources.shooter.setPower(comvariables.closeShootPower);
        sleep(5000);

        shootgreen();
        sleep(1000);
        shootpurple();
        sleep(1000);
        shootpurple();

    }

    private void shootPGP( boolean isFar)
    {
        if(isFar)
            resources.shooter.setPower(comvariables.farShootPower);
        else
            resources.shooter.setPower(comvariables.closeShootPower);
        sleep(5000);


        shootpurple();
        sleep(1000);
        shootgreen();
        sleep(1000);
        shootpurple();

    }

    private void shootPPG(boolean isFar)
    {
        if(isFar)
            resources.shooter.setPower(comvariables.farShootPower);
        else
            resources.shooter.setPower(comvariables.closeShootPower);
        sleep(5000);

        shootpurple();
        sleep(1000);
        shootpurple();
        sleep(1000);
        shootgreen();



    }

    private boolean shootgreen()
    {
//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);

        if(bench.detectByHue(bench.colorsensor3,telemetry) == colorsensors_2ndRobot.DetectedColor.GREEN)
            shootThird();
        else if(bench.detectByHue(bench.colorsensor2,telemetry) == colorsensors_2ndRobot.DetectedColor.GREEN)
            shootSecond();
        else if(bench.detectByHue(bench.colorsensor1,telemetry) == colorsensors_2ndRobot.DetectedColor.GREEN)
            shootFirst();
        else   //rotate
        {

            return false;
        }

        return true;
    }

    private boolean shootpurple()
    {

        if (bench.detectByHue(bench.colorsensor3,telemetry) == colorsensors_2ndRobot.DetectedColor.PURPLE)
            shootThird();
        else if(bench.detectByHue(bench.colorsensor2,telemetry) == colorsensors_2ndRobot.DetectedColor.PURPLE)
            shootSecond();
        else if(bench.detectByHue(bench.colorsensor1,telemetry) == colorsensors_2ndRobot.DetectedColor.PURPLE)
            shootFirst();
        else   //rotate
        {

            return false;
        }

        return true;
    }


    private void shootFirst()
    {

//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);
        resources.lift1.setPosition(comvariables.lift1UpValue);
        sleep(1200);


    }
    private void shootSecond()
    {

//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);
        resources.lift2.setPosition(comvariables.lift2UpValue);
        sleep(1200);

    }
    private void shootThird()
    {

//        if(isFar)
//            resources.shooter.setPower(comvariables.farShootPower);
//        else
//            resources.shooter.setPower(comvariables.closeShootPower);
//        sleep(2000);
        resources.lift3.setPosition(comvariables.lift3UpValue);
        sleep(1200);

    }
}
