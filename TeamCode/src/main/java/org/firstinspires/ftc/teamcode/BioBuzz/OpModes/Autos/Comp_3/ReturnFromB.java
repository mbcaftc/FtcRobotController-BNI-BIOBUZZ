package org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.Comp_3;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates.ReturnMain;

@Autonomous(name = "Return-B", group = "Debug")
public class ReturnFromB extends ReturnMain {
    @Override
    public void init(){
        //Starting Position
        startPose = ParkPoseB.setDeg(180);

        endPose = StartFarLeftTileRight.setDeg(270);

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
