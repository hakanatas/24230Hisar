package org.firstinspires.ftc.teamcode.red.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled // 11 Ara: maçta kullanılmıyor, listeden gizlendi. Geri açmak için bu satırı sil.
@Autonomous(name = "redPreloaderAuto", group = "Autonomous")
public class redPreloaderAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPath        = poseFactory.of(56.0, 7, 90);
    private final Pose shootPose        = poseFactory.of(56.0, 10, 90);
    private final Pose parkPoseStart    = poseFactory.of(56.0, 10, 90);
    private final Pose parkPose         = poseFactory.of(9.9423, 91.9862, 0);
    private final Pose parkPoseControl1 = poseFactory.of(12.2105, 36.9565, 0);

    // ---- Ayarlar ----
    private static final double SHOOT_TIME_SEC    = 3.0;  // feeder başladıktan sonra 4 top için süre
    private static final double SHOOT_TIMEOUT_SEC = 6.0;  // hedef hiç bulunamazsa vazgeç ve park et
    private static final double ARRIVE_TOL_IN     = 0.5;  // hedefe varış toleransı (inç)

    private enum State { DRIVE_TO_SHOOT, SHOOTING, DRIVE_TO_PARK, DONE }
    private State state = State.DRIVE_TO_SHOOT;
    private final ElapsedTime stateTimer = new ElapsedTime();

    private boolean feedStarted = false;
    private final ElapsedTime feedTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPath);
        follower.update();

        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(0); // kırmızı
        Superstructure.reset();
        Superstructure.manualMode = false;

        waitForStart();

        schedule(follow(follower, shootPose()));
        state = State.DRIVE_TO_SHOOT;
        stateTimer.reset();

        while (opModeIsActive()) {
            Superstructure.read();

            switch (state) {
                case DRIVE_TO_SHOOT:
                    Superstructure.stopSystem();   // sürerken sistem kapalı (flywheel idle'da döner)
                    if (stateTimer.seconds() > 0.2 && follower.distanceToEndpoint() < ARRIVE_TOL_IN) {
                        Scheduler.reset();         // yol komutunu bitir, dönüşü Limelight'a bırak
                        feedStarted = false;
                        state = State.SHOOTING;
                        stateTimer.reset();
                    }
                    break;

                case SHOOTING: {
                    Superstructure.setShootSystem();   // RPM haritası + kilit kontrolü (TeleOp ile aynı)

                    // Şasiyi sadece döndür (ileri/yana 0)
                    double turn = Superstructure.aiming ? Superstructure.aimTurn : 0.0;
                    DrivePowers powers = ManualDrive.fieldCentric(0.0, 0.0, turn, follower.pose().heading());
                    ManualDrive.driveOrHold(follower, powers);

                    // Feeder ilk kez çalıştığında 4 top sayacını başlat
                    boolean feeding = Superstructure.isLocked() && Superstructure.flywheel.IsAtSetpoint() && Superstructure.gate.isOpen();
                    if (feeding && !feedStarted) {
                        feedStarted = true;
                        feedTimer.reset();
                    }

                    boolean shotDone = feedStarted && feedTimer.seconds() > SHOOT_TIME_SEC;
                    boolean timedOut = stateTimer.seconds() > SHOOT_TIMEOUT_SEC;

                    if (shotDone || timedOut) {
                        Superstructure.stopSystem();
                        schedule(follow(follower, parkPose()));
                        state = State.DRIVE_TO_PARK;
                        stateTimer.reset();
                    }
                    break;
                }

                case DRIVE_TO_PARK:
                    Superstructure.stopSystem();
                    if (stateTimer.seconds() > 0.2  && follower.distanceToEndpoint() < ARRIVE_TOL_IN) {
                        state = State.DONE;
                    }
                    break;

                case DONE:
                    Superstructure.stopSystem();
                    break;
            }

            follower.update();
            Scheduler.execute();

            Superstructure.updateLight();
            Superstructure.periodic();
            Superstructure.write();

            telemetry.addData("state", state);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("tv", Superstructure.vision.tv);
            telemetry.addData("tx", Superstructure.vision.tx);
            telemetry.addData("locked", Superstructure.isLocked());
            telemetry.addData("RPM", Superstructure.flywheel.getShooterRPM());
            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            telemetry.update();
        }

        Superstructure.vision.stop();
    }

    public Path shootPose() {
        return Paths.line(startPath, shootPose).linear(startPath, shootPose);
    }

    public Path parkPose() {
        return Paths.curve(parkPoseStart, parkPoseControl1, parkPose).linear(parkPoseStart, parkPose);
    }
}