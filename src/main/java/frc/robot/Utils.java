// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inch;
import static edu.wpi.first.units.Units.Meter;

import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.AllianceFlipUtil;
import frc.lib.FieldConstants;
import frc.lib.ShootOnTheMoveSolver;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/** Add your docs here. */
public class Utils {
    //shot on the move
    private static ShootOnTheMoveSolver shootOnTheMoveSolver;
    private static ShootOnTheMoveSolver shootOnTheMoveSolverPass;
    public static Supplier<Translation2d> hubPoseSupllier = ()-> AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint.toTranslation2d());
    public static Supplier<Translation2d> passPose =
        ()-> AllianceFlipUtil.apply(new Pose2d(2.5,5.5,Rotation2d.kZero)).getTranslation();

    // The solver reuses one Solution object, so this is the same object every loop.
    //shot to hub
    private static ShootOnTheMoveSolver.Solution sol = new ShootOnTheMoveSolver.Solution();
    private static Rotation2d yaw = Rotation2d.kZero;
    private static boolean isUpdated = false;

    public static DoubleSupplier RpsSupplier = ()-> { refresh(); return sol.rpm()/60; };
    public static Supplier<Rotation2d> YawSupllier = ()-> { refresh(); return yaw; };
    // The solver reuses one Solution object, so this is the same object every loop.
    //pass
    private static ShootOnTheMoveSolver.Solution solPass = new ShootOnTheMoveSolver.Solution();
    private static Rotation2d yawPass = Rotation2d.kZero;
    private static boolean isUpdatedPass = false;

    public static DoubleSupplier rPMSupplierPass = ()-> { refresh(); return solPass.rpm(); };
    public static Supplier<Rotation2d> YawSupllierPass = ()-> { refresh(); return yawPass; };

    /** Solves at most once per loop, and only when something reads rPMSupplier / YawSupllier. */
    private static void refresh() {
        if (isUpdated) {
            return;
        }
        sol = shootOnTheMoveSolver.calculate();
        SmartDashboard.putNumber("RpmToShot", sol.rpm()/60);
        yaw = sol.chassisYaw(); // one small allocation per loop, only while shooting
        SmartDashboard.putNumber("AngleTOShot",sol.chassisYawRad());
        isUpdated = true;
        refreshPass();
    }
        private static void refreshPass() {
        if (isUpdatedPass) {
            return;
        }
        solPass = shootOnTheMoveSolverPass.calculate();
        yawPass = solPass.chassisYaw(); // one small allocation per loop, only while shooting
        isUpdatedPass = true;
    }


    public static void init(CommandSwerveDrivetrain drivetrain){
        passPose = ()-> drivetrain.getState().Pose.nearest(List.of(
        AllianceFlipUtil.apply(new Pose2d(2.5,5.5,Rotation2d.kZero)),
        AllianceFlipUtil.apply(new Pose2d(2.5,FieldConstants.fieldWidth - 5.5,Rotation2d.kZero)))).getTranslation();
        ShootOnTheMoveSolver.Config config = new ShootOnTheMoveSolver.Config()
        .clampStrategy(ShootOnTheMoveSolver.ClampStrategy.LEAST_SQUARES)
        .fixedHoodDeg(62)
        .shot(1.40, 2250)
        .shot(1.50, 2256)
        .shot(1.60, 2270)
        .shot(1.70, 2290)
        .shot(1.80, 2314)
        .shot(1.90, 2341)
        .shot(2.00, 2370)
        .shot(2.10, 2400)
        .shot(2.20, 2432)
        .shot(2.30, 2464)
        .shot(2.40, 2497)
        .shot(2.50, 2531)
        .shot(2.60, 2565)
        .shot(2.70, 2599)
        .shot(2.80, 2634)
        .shot(2.90, 2668)
        .shot(3.00, 2703)
        .shot(3.10, 2738)
        .shot(3.20, 2772)
        .shot(3.30, 2807)
        .shot(3.40, 2842)
        .shot(3.50, 2876)
        .shot(3.60, 2911)
        .shot(3.70, 2945)
        .shot(3.80, 2979)
        .shot(3.90, 3013)
        .shot(4.00, 3047)
        .shot(4.10, 3081)
        .shot(4.20, 3115)
        .shot(4.30, 3149)
        .shot(4.40, 3182)
        .shot(4.50, 3216)
        .shot(4.60, 3249)
        .shot(4.70, 3283)
        .shot(4.80, 3316)
        .shot(4.90, 3349)
        .shot(5.00, 3382)
        .rpmLimits(1000, 5500)
        .shooterOffset(0.16222, 0.00944)
        .wheelDiameterMeters(Inch.of(3).in(Meter))
        .shooterFacingDeg(180);
        shootOnTheMoveSolver = new ShootOnTheMoveSolver(
        ()-> drivetrain.getState().Pose,
        ()-> ChassisSpeeds.fromRobotRelativeSpeeds(drivetrain.getState().Speeds, drivetrain.getState().Pose.getRotation()),
        hubPoseSupllier,
        config);
        shootOnTheMoveSolverPass = new ShootOnTheMoveSolver(
        ()-> drivetrain.getState().Pose,
        ()-> ChassisSpeeds.fromRobotRelativeSpeeds(drivetrain.getState().Speeds, drivetrain.getState().Pose.getRotation()) ,
        passPose,
        config);
    }
    public static void UpdateLoop(){
        isUpdated = false;
        isUpdatedPass = false;
    }
}