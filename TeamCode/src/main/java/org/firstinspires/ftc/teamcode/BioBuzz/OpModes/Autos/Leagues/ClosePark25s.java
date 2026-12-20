package org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.Leagues;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates.ClosePark;
import org.firstinspires.ftc.teamcode.BioBuzz.Testing.Andrew.UniPose;

@Autonomous(name = "Leagues_Corner_Parking25s", group = "Leagues_Corner")
public class ClosePark25s extends ClosePark {
    @Override
    public void init(){
        //Starting Position
        startPose = new UniPose(128, 8.8).setDeg(90);

        shootingPose = new UniPose(123, 15).setDeg(0);

        parkingPose = ParkPoseB.setDeg(180);

        shotTime = 8;

        //Shot Angles
        shotAngle = 0;

        //Velocities
        shotVelocity = 1440;

        initialDelay = 25;

        //AutoMain init
        setup();
        initHardWare();
        //Set the breakout time to 29s because auto is long
        maxTimeBreakout = 27;
        //Set up the paths
        buildPaths();
        //Start the follower
        follower.setPose(startPose);
        follower.update();
    }

}
