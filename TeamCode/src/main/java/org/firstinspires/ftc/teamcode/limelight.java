
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@TeleOp(name = "Limelight")
public class limelight extends LinearOpMode {

//    DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    Servo servo;
    double servoPosition;
    Limelight3A limelight;
    double kP;

    double x, y, yaw;

    int targetID;

    private Follower follower;

    @Override
    public void runOpMode() throws InterruptedException {


//        frontLeftMotor = hardwareMap.dcMotor.get("fl");
//        backLeftMotor = hardwareMap.dcMotor.get("bl");
//        frontRightMotor = hardwareMap.dcMotor.get("fr");
//        backRightMotor = hardwareMap.dcMotor.get("br");

        servo = hardwareMap.get(Servo.class, "servo");

        servoPosition = 0.5;

        kP =  0.00003;

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(0);
        limelight.start();

//        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        int targetID = 40;


        waitForStart();
        servo.setPosition(servoPosition);
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            ManualDrive.driveOrHold(
                    follower,
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );
            follower.update();

            x = follower.pose().x();
            y = follower.pose().y();
            yaw = Math.toDegrees(follower.pose().heading());
            telemetry.addData("Robot X", x);
            telemetry.addData("Robot Y", y);
            telemetry.addLine("");
            telemetry.addData("Target Servo Position", servoPosition);

            if(gamepad1.dpadRightWasPressed()){
                servoPosition-=0.01;
                while(servoPosition<0){
                    servoPosition+=1;
                }
                servo.setPosition(servoPosition);
            } else if(gamepad1.dpadLeftWasPressed()) {
                servoPosition += 0.01;
                while (servoPosition > 1) {
                    servoPosition -= 1;
                }
                servo.setPosition(servoPosition);
            }


            if(gamepad1.dpadUpWasPressed()){
                kP+=0.00001;
            } else if(gamepad1.dpadDownWasPressed()) {
                kP-=0.00001;
            }
            telemetry.addData("kP: ", kP);
            telemetry.addLine("");

            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {


                List<LLResultTypes.FiducialResult> tags =
                        result.getFiducialResults();

                if (!tags.isEmpty()) {

                    for (LLResultTypes.FiducialResult tag : tags) {

                        if(tag.getFiducialId() == 40){
                            telemetry.addData("AprilTag ID", tag.getFiducialId());
                            telemetry.addData("Tag TX", tag.getTargetXDegrees());
                            telemetry.addLine("");
                            if (Math.abs(tag.getTargetXDegrees()) > 1.5) {
                                servoPosition -= tag.getTargetXDegrees() * (kP * Math.sqrt(Math.abs(tag.getTargetXDegrees())));
                                if(servoPosition > 1){
                                    while(servoPosition > 1){
                                        servoPosition -= 1;
                                    }
                                } else if(servoPosition < 0){
                                    while(servoPosition < 0){
                                        servoPosition += 1;
                                    }
                                }

                                servo.setPosition(servoPosition);
                            }

                        }
                    }

                } else {
                    telemetry.addLine("No April Tags Detected");
                }

            } else {
                telemetry.addLine("No Limelight Result Detected");
            }

            telemetry.update();
        }

        limelight.stop();
    }

}
