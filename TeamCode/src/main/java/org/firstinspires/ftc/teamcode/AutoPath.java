package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.topFirlat;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.headingeDon;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.limelightNisanAl;
import static org.firstinspires.ftc.teamcode.auto.AutoCommands.sepeteDon;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.auto.NisanLog;
import org.firstinspires.ftc.teamcode.auto.Sepet;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

@Disabled // 11 Ara: maçta kullanılmıyor, listeden gizlendi. Geri açmak için bu satırı sil.
@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    /** Hangi sepete atılacak: true = kırmızı, false = mavi. */
    private static final boolean KIRMIZI = true;
    private static final String TAG_GROUPS = KIRMIZI ? Vision.RED_TAG_GROUPS : Vision.BLUE_TAG_GROUPS;

    /** Otonom başlangıç pozu. SepetKalibrasyon da aynı pozdan başlar (koordinatlar aynı olsun). */
    public static final Pose START_POSE = new Pose(5.4315, 7.846, 0);

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = START_POSE;
    private final Pose path1 = poseFactory.of(118.183, 22.6664, 180);

    // Autonomous routine
    // Atış: topFirlat(RPM, saniye) -> Limelight'a bakmadan, robot nereye bakıyorsa oraya atar.
    //
    // ÖNERİLEN (Limelight'sız, ters ışıktan etkilenmez):
    //        follow(follower, path1()),
    //        sepeteDon(follower, KIRMIZI, "Atis 1"),  // bulunduğu yerden sepete açıyı hesaplar, döner
    //        topFirlat(1900, 3.0),
    //    Sepet noktası bir kez "Sepet Kalibrasyonu" TeleOp'u ile bulunur, Sepet.java'ya yazılır.
    //    Zaman kazanmak için path'in bitiş açısını da sepete çevir:
    //        poseFactory.of(x, y, Sepet.aciDeg(x, y, KIRMIZI, 180))
    //
    // ALTERNATİF, her atış noktası için ayrı açı kaydı:
    // 1) KAYIT (iyi ışıkta, antrenmanda):
    //        follow(follower, path1()),
    //        limelightNisanAl(follower, "Atis 1"),   // Limelight ile döner, açıyı kaydeder
    //        topFirlat(1900, 3.0),
    //    Otonom bitince ekranda ve /sdcard/FIRST/limelight_nisan_log.csv'de şu satır çıkar:
    //        headingeDon(follower, 37.4),  // Atis 1
    //
    // 2) MAÇ (Limelight'sız): limelightNisanAl satırını o satırla değiştir:
    //        follow(follower, path1()),
    //        headingeDon(follower, 37.4),            // Limelight'a bakmaz, odometriyle döner
    //        topFirlat(1900, 3.0),
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Intake, feeder, flywheel, kapı (topFirlat bunları kullanır)
        Superstructure.init(hardwareMap);
        Superstructure.reset();
        Superstructure.vision.setPipeline(0);
        Superstructure.vision.setTargetGroups(TAG_GROUPS);

        if (!Sepet.kalibreMi(KIRMIZI)) {
            telemetry.addLine("UYARI: Sepet kalibre değil, sepeteDon dönmeyecek! (Sepet Kalibrasyonu)");
            telemetry.update();
        }

        waitForStart();
        NisanLog.start("AutoPath");
        schedule(autoRoutine());

        while (opModeIsActive()) {
            Superstructure.read();
            follower.update();
            Scheduler.execute();
            Superstructure.periodic();
            Superstructure.write();

            telemetry.addData("Flywheel hedef / gerçek", "%.0f / %.0f",
                    Superstructure.flywheel.getTarget(), Superstructure.flywheel.getShooterRPM());

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            NisanLog.show(telemetry);
            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }
}
