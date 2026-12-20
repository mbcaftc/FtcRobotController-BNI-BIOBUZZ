package org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.Leagues;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates.CloseCheckInstant;
import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates.ClosePark;

@Autonomous(name = "Leagues_Close_Parking", group = "Leagues_Close")
public class CloseParkInstant extends ClosePark {
    @Override
    public void init(){
        //Starting Position
        startPose = StartCloseLeft.setDeg(90);

        shootingPose = Quadrant3Back.setDeg(0);

        parkingPose = ParkPoseB.setDeg(180);

        shotTime = 8;

        //Shot Angles
        shotAngle = 0;

        //Velocities
        shotVelocity = 1440;

        initialDelay = 0;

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
