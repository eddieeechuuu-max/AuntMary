package com.stuypulse.robot.commands.vision;

import com.stuypulse.robot.constants.Settings.Vision;
import com.stuypulse.robot.subsystems.vision.LimelightVision;
import com.stuypulse.robot.subsystems.vision.LimelightVision.PipelineMode;

import edu.wpi.first.wpilibj2.command.InstantCommand;

public class VisionSetPipelineMode extends InstantCommand {
    private final LimelightVision vision;
    private final PipelineMode mode;
    private final String limelightName;

    public VisionSetPipelineMode(PipelineMode mode, String limelightName) {
        this.vision = LimelightVision.getInstance();
        this.mode = mode;
        this.limelightName = limelightName;
        addRequirements(vision);
    }   

    @Override
    public void initialize() {
        vision.setPipelineMode(mode, limelightName);
    }
}
