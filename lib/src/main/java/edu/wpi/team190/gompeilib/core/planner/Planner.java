package edu.wpi.team190.gompeilib.core.planner;

import java.util.ArrayList;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.stream.Collector;
import java.util.stream.Gatherer;
import java.util.stream.Stream;
import java.util.stream.Gatherer.Downstream;
import java.util.stream.Gatherer.Integrator;

import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.RunCommand;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;
import org.wpilib.util.Pair;

import edu.wpi.team190.gompeilib.core.planner.paths.Path;

public class Planner {

    private final Consumer<ChassisVelocities> driveCommand;
    private final Supplier<Pose2d> robotPose;
    private ArrayList<Path> paths = new ArrayList<>();


    public Planner(Consumer<ChassisVelocities> driveCommand, Supplier<Pose2d> robotPose){
        this.driveCommand = driveCommand;
        this.robotPose = robotPose;
    }
    //order matters :thumbsup:
    public Planner addPath(Path path){
        paths.add(path);
        return this;
    }

    public Command build(){
        Timer timer = new Timer();
        return new InstantCommand(()->{
            timer.restart();
            Path path = paths.getFirst();
            Pose2d currentPose = path.sample(timer.get()/path.getTime());
        }).andThen(new RunCommand(()->{
        }));
    }

}


