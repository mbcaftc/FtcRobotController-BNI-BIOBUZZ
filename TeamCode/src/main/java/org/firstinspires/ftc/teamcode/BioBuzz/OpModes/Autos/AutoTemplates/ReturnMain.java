package org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.AutoTemplates;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.BioBuzz.OpModes.Autos.MovmentMain;

public class ReturnMain extends MovmentMain {
    public Pose startPose;
    public Pose endPose;

    public Path start_to_shoot;

    public void buildPaths(){
        start_to_shoot = createLinearPath(startPose, endPose, startPose.heading(), endPose.heading());
    }

    @Override
    public void pathLogic() {
        movePath(start_to_shoot, pathingState.PARK);
    }
}
