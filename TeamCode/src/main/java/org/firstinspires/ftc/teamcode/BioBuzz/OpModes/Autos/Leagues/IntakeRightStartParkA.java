package org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.Leagues;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.Testing.Andrew.IntakeAutos.IntakeAuto;

@Autonomous(name = "Leagues_Right_Intake_ParkA", group = "Leagues_Right")
public class IntakeRightStartParkA extends IntakeAuto {
    @Override
    public void init(){
        //Starting Position
        startPose = StartFarLeftTileRight.setDeg(270);
        //Navigate to the intake position
        nav1 = TurnPoint.setDeg(0);
        //Start intake position
        startIntake = PreLooseBallsPickup.setDeg(0);
        //End of intake position
        endIntake = LooseBallsPickup.setDeg(0);
        //Control point for returning to shooting pose
        nav2 = TurnPoint.setDeg(180);
        //Second shooting pose
        secondShot = StartFarLeft.setDeg(270);
        //Control points for parking navigation
        nav3 = MidAroundCloseHumans.setDeg(270);
        nav4 = MidAroundCloseHumansB.setDeg(225);
        //Parking Pose
        parkingPose = ParkPoseA.setDeg(180);

        //How long each shot may run
        firstShotTime = 7.5;
        secondShotTime = 7.5;

        //Shot Angles
        firstShotAngle = -27;
        secondShotAngle = 0;

        //Velocities
        firstShotVelocity = 1475;
        secondShotVelocity = 1450;

        //AutoMain init
        setup();
        initHardWare();
        //Set the breakout time to 29s because auto is long
        maxTimeBreakout = 29;
        //Set up the paths
        buildPaths();
        //Start the follower
        follower.setPose(startPose);
        follower.update();
    }

}
