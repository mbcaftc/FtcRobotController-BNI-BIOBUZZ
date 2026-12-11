package org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.Leagues;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates.CloseCheckCrossMain;
import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates.CloseCheckInstant;

@Autonomous(name = "Leagues_Close_CrossShoot", group = "Leagues_Close")
public class CloseCheckCrossShoot extends CloseCheckCrossMain {
    @Override
    public void init(){
        //Starting Position
        startPose = StartCloseLeft.setDeg(90);

        shootingPose = Quadrant3Back.setDeg(0);

        parkingPose = ParkPoseA.setDeg(270);
        //Second shooting pose
        otherShootingPose = StartFarLeft.setDeg(270);
        //Control points for parking navigation
        nav3 = MidAroundCloseHumans.setDeg(270);
        nav4 = MidAroundCloseHumansB.setDeg(225);

        shotTime = 7;

        //Shot Angles
        shotAngle = 0;

        //Velocities
        shotVelocity = 1450;

        initialDelay = 13;

        //AutoMain init
        setup();
        initHardWare();
        maxTimeBreakout = 31;
        //Set up the paths
        buildPaths();
        //Start the follower
        follower.setPose(startPose);
        follower.update();
    }

}
