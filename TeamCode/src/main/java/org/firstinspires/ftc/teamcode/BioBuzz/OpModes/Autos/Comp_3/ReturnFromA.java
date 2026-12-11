package org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.Comp_3;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates.ReturnMain;
import org.firstinspires.ftc.teamcode.BioBuzz.Testing.Andrew.IntakeAutos.IntakeAuto;

@Autonomous(name = "Return-A", group = "Debug")
public class ReturnFromA extends ReturnMain {
    @Override
    public void init(){
        //Starting Position
        startPose = ParkPoseA.setDeg(180);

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
