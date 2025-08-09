package com.stuypulse.robot.commands.shooter;

import com.stuypulse.robot.subsystems.shooter.Shooter;

import edu.wpi.first.wpilibj2.command.InstantCommand;

public class ToggleHasCoral extends InstantCommand {
    public Shooter shooter;
    
    public ToggleHasCoral() {
        shooter = Shooter.getInstance();
        addRequirements(shooter);
    }

    @Override
    public void execute() {
        shooter.ToggleHasCoral();
    }
}
