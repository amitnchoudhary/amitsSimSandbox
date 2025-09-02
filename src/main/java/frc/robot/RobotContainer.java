// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.constants.Constants;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.drivetrain.CommandSwerveDrivetrain;
import frc.robot.subsystems.drivetrain.TunerConstants;
import frc.robot.subsystems.elevator.ElevatorSubsystem;
import frc.robot.subsystems.vision.apriltag.AprilTagPose;
import frc.robot.subsystems.vision.apriltag.AprilTagSubsystem;
import frc.robot.subsystems.vision.apriltag.impl.photon.PhotonAprilTagSystem;
import frc.robot.subsystems.wrist.WristSubsystem;
import frc.robot.util.sim.Mechanisms;
import frc.robot.util.sim.vision.AprilTagCamSim;
import frc.robot.util.sim.vision.AprilTagCamSimBuilder;
import frc.robot.util.sim.vision.AprilTagSimulator;
import java.util.List;


/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

    // Pick Your Controller and Comment Out the Ones You Don't Use
    private final CommandJoystick joystick;
    private final CommandJoystick keyboard;
    private final Mechanisms mechanisms;
    private final ElevatorSubsystem elevator;
    private final ArmSubsystem arm;
    private final WristSubsystem wrist;
    public CommandSwerveDrivetrain drivetrain;
    private final AprilTagSubsystem[] aprilTagSubsystems;

    @Logged(name = "Vision/RadioCam")
    public final PhotonAprilTagSystem radioCam;

    @Logged(name = "Vision/ScoreCam")
    public final PhotonAprilTagSystem scoreCam;

    @Logged(name = "Vision/newCam")
    public final PhotonAprilTagSystem newCam;

    AprilTagSimulator aprilTagCamSim = new AprilTagSimulator();

    final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
            .getStructTopic("/Pose", Pose2d.struct)
            .publish();

    public void updateVision() {
        for (AprilTagSubsystem aprilTagSubsystem : aprilTagSubsystems) {
            List<AprilTagPose> aprilTagPoseOpt = aprilTagSubsystem.getEstimatedPose();

            if (!aprilTagPoseOpt.isEmpty() && !drivetrain.isMotionBlur()) {
                for (AprilTagPose pose : aprilTagPoseOpt) {
                    if (pose.numTags() > 0) {
                        drivetrain.addVisionMeasurement(
                                pose.estimatedRobotPose(), pose.timestamp(), pose.standardDeviations());
                    }
                }
            }
        }

        posePublisher.set(drivetrain.getState().Pose);
    }

    public void updateVisionSim() {
        aprilTagCamSim.update(drivetrain.getState().Pose);
        Pose3d radioCamPose = new Pose3d(
                drivetrain.getState().Pose)
                .transformBy(new Transform3d(Constants.camTrans1.getX(), Constants.camTrans1.getY(), Constants.camTrans1.getZ(), Constants.camTrans1.getRotation()));

        Pose3d scoreCamPose = new Pose3d(
                drivetrain.getState().Pose)
                .transformBy(new Transform3d(Constants.camTrans2.getX(), Constants.camTrans2.getY(), Constants.camTrans2.getZ(), Constants.camTrans2.getRotation()));

        Pose3d newCamPose = new Pose3d(
                drivetrain.getState().Pose)
                .transformBy(new Transform3d(Constants.camTrans3.getX(), Constants.camTrans3.getY(), Constants.camTrans3.getZ(), Constants.camTrans3.getRotation()));


        Robot.logger.log("RadioCam Transform", radioCamPose, Pose3d.struct);
        Robot.logger.log("ScoreCam Transform", scoreCamPose, Pose3d.struct);
        Robot.logger.log("newCam Transform", newCamPose, Pose3d.struct);

    }

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(TunerConstants.MAX_VELOCITY_METERS_PER_SECOND * 0.1)
            .withRotationalDeadband(TunerConstants.MaFxAngularRate * 0.1)
            .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

    public RobotContainer() {
        joystick = new CommandJoystick(Constants.PRIMARY_JOYSTICK_PORT);
        keyboard = new CommandJoystick(Constants.SECONDARY_XBOX_CONTROLLER_PORT);
        mechanisms = new Mechanisms();
        elevator = new ElevatorSubsystem();
        arm = new ArmSubsystem();
        wrist = new WristSubsystem();
        drivetrain = TunerConstants.createDrivetrain();

        radioCam = new PhotonAprilTagSystem("RadioCam", Constants.camTrans1, drivetrain);
        scoreCam = new PhotonAprilTagSystem("ScoreCam", Constants.camTrans2, drivetrain);
        newCam = new PhotonAprilTagSystem("newCam", Constants.camTrans3, drivetrain);



        AprilTagCamSim simCam1 = AprilTagCamSimBuilder.newCamera()
                .withCameraName("RadioCam")
                .withTransform(Constants.camTrans1)
                .build();
        aprilTagCamSim.addCamera(simCam1);
        radioCam.setCamera(simCam1.getCam());

        AprilTagCamSim simCam2 = AprilTagCamSimBuilder.newCamera()
                .withCameraName("ScoreCam")
                .withTransform(Constants.camTrans2)
                .build();
        aprilTagCamSim.addCamera(simCam2);
        scoreCam.setCamera(simCam2.getCam());

        AprilTagCamSim simCam3 = AprilTagCamSimBuilder.newCamera()
                .withCameraName("newCam")
                .withTransform(Constants.camTrans3)
                .build();
        aprilTagCamSim.addCamera(simCam3);
        scoreCam.setCamera(simCam3.getCam());

        aprilTagSubsystems = new AprilTagSubsystem[] {radioCam, scoreCam, newCam};

        configureBindings();
    }

    public void updateMechanisms() {
        mechanisms.publishComponentPoses(
                elevator.getCurrentPosition(), arm.getCurrentPosition(), wrist.getCurrentPosition(), true);
        mechanisms.publishComponentPoses(
                elevator.getTargetPosition(), arm.getTargetPosition(), wrist.getTargetPosition(), false);
        mechanisms.updateElevatorArmMech(elevator.getCurrentPosition(), arm.getCurrentPosition());
    }

    /**
     * Use this method to define your trigger->command mappings. Triggers can be created via the
     * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
     * predicate, or via the named factories in {@link
     * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
     * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
     * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
     * joysticks}.
     */
    private void configureBindings() {
        drivetrain.setDefaultCommand(drivetrain.applyRequest(
                () -> drive.withVelocityX(-joystick.getY() * TunerConstants.kSpeedAt12Volts.magnitude())
                        .withVelocityY(-joystick.getX() * TunerConstants.kSpeedAt12Volts.magnitude())
                        .withRotationalRate(-joystick.getTwist() * TunerConstants.MaFxAngularRate)));


        //Sets Position for Stow
        keyboard.button(1).onTrue(elevator.setNextEPos(0.0).alongWith(arm.setNextAPos(0.25).alongWith(wrist.setNextWPos(0.25))));

        //Set Position for L1 - L4
        keyboard.button(2).onTrue(elevator.setNextEPos(0.5).alongWith(arm.setNextAPos(0.05).alongWith(wrist.setNextWPos(0.75))));
        keyboard.button(3).onTrue(elevator.setNextEPos(0.8).alongWith(arm.setNextAPos(0.15).alongWith(wrist.setNextWPos(0.50))));
        keyboard.button(4).onTrue(elevator.setNextEPos(1.8).alongWith(arm.setNextAPos(0.15).alongWith(wrist.setNextWPos(0.50))));
        keyboard.button(5).onTrue(elevator.setNextEPos(4.0).alongWith(arm.setNextAPos(0.05).alongWith(wrist.setNextWPos(0.50))));

        //Goes to Positions
        joystick.button(5).onTrue(elevator.moveElevator().alongWith(arm.moveAndStop().alongWith(wrist.moveWrist())));

        //HP Intake
        joystick.button(2).onTrue(elevator.setNextEPos(0.4).alongWith(arm.setNextAPos(0.15).alongWith(wrist.setNextWPos(0.75))).andThen(elevator.moveElevator().alongWith(arm.moveAndStop().alongWith(wrist.moveWrist()))));

        //Ground Intake
        joystick.button(1).onTrue(elevator.setNextEPos(0.3).alongWith(arm.setNextAPos(-0.050).alongWith(wrist.setNextWPos(0.25))).andThen(elevator.moveElevator().alongWith(arm.moveAndStop().alongWith(wrist.moveWrist()))));

        joystick.button(6).onTrue(arm.scoreCoralOnReef().andThen(arm.returnToOrigPos().andThen(arm.moveAndStop())));

        /*

        joystick.button(6).whileTrue(arm.moveAndStop(0.5));
        joystick.button(7).whileTrue(arm.moveAndStop(-0.5));
        joystick.button(8).whileTrue(wrist.moveWrist(0.05));
        joystick.button(9).whileTrue(wrist.moveWrist(-0.05));\
         */


    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return null;
    }
}
