package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.lib.BeslemeAyar;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.TargetLock;
import org.firstinspires.ftc.teamcode.subsystems.light.Light;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/**
 * Pedro Pathing (3.x) ile field-centric mecanum sürüşü + Limelight AprilTag kilidi.
 * Kırmızı / mavi farkı sadece hedef tag grupları: FieldCentricRedTeleOp ve FieldCentricBlueTeleOp.
 *
 * Kontroller (gamepad1):
 *   Sol çubuk        : saha eksenine göre ileri/geri + sağ/sol
 *   Sağ çubuk X      : dönüş (R1 basılı değilken)
 *   L1               : intake
 *   R1 (basılı tut)  : flywheel 1900 RPM'e çıkar, robot tag grubunun ORTASINA döner ve kilitlenir.
 *                      Hizalı + flywheel hızda + kapı açık olunca atış başlar; o andan sonra açı
 *                      dondurulur (atış titreşimi robotu yeniden döndürmez). Atış sırasında sol çubukla
 *                      sürersen (defans) robot hedefi takip etmeye devam eder, durunca açı yeniden donar.
 *   OPTIONS / START  : robotun şu anki yönünü "ileri" kabul et (yön sıfırlama)
 *   Sağ tetik        : yavaş mod
 *
 * Hedefler (4 tag'lik grubun ortası, atış kutusu tag'lerin üstünde):
 *   KIRMIZI: 30,31,32,33 ya da 34,35,36,37     MAVİ: 42,43,44,45 ya da 38,39,40,41
 *
 * Yön sıfırlama odometri pozunu değiştirmez; sadece sürüş için bir açı ofseti tutar.
 * Kilit ayarları: Panels > Configurables > TargetLock (dönüş) ve Vision (kamera konumu)
 */
public abstract class FieldCentricTeleOp extends LinearOpMode {

    private static final double SLOW_MODE_SCALE = 0.35;

    /** Sol çubuk bundan fazla itilmişse sürücü robotu sürüyor sayılır */
    private static final double MOVING_STICK_DEADBAND = 0.1;

    /** Bu ittifakın hedef tag grupları, ör. Vision.RED_TAG_GROUPS */
    protected abstract String tagGroups();

    private boolean isBlue() {
        return Vision.BLUE_TAG_GROUPS.equals(tagGroups());
    }

    /** Limelight pipeline: yarışma koduyla aynı, kırmızı = 0, mavi = 1. */
    protected int pipeline() {
        return isBlue() ? 1 : 0;
    }

    private Follower follower;
    private TargetLock targetLock;
    private TelemetryManager panels;

    /** Sürücünün "ileri" kabul ettiği yön (radyan, odometri heading'i cinsinden). */
    private double headingOffset = 0.0;

    /** R1 ile atış başladı. R1 bırakılana kadar açı donuk kalır. */
    private boolean shooting = false;

    @Override
    public void runOpMode() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        follower.update();

        Superstructure.init(hardwareMap);
        Superstructure.reset();
        Superstructure.vision.setPipeline(pipeline());
        Superstructure.vision.setTargetGroups(tagGroups());
        Superstructure.initLight(isBlue() ? Light.Color.BLUE : Light.Color.RED);
        targetLock = new TargetLock(Superstructure.vision);

        telemetry.addLine("Hazır. Robotun önü sahada ileri yöne bakacak şekilde başlatın.");
        telemetry.addData("Hedef gruplar", tagGroups());
        telemetry.update();

        waitForStart();

        // Başlangıçta robotun baktığı yön "ileri" olsun
        follower.update();
        headingOffset = follower.pose().heading();

        while (opModeIsActive()) {
            Superstructure.read();

            // Poz bir önceki döngünün sonundaki follower.update()'ten geliyor
            double heading = follower.pose().heading();
            double omega = follower.velocity().omega;
            double driveSpeed = Math.hypot(follower.velocity().vx, follower.velocity().vy);

            // --- Yön sıfırlama ---
            if (gamepad1.options || gamepad1.start) {
                headingOffset = heading;
            }

            boolean shootHeld = gamepad1.right_bumper;
            double scale = gamepad1.right_trigger > 0.5 ? SLOW_MODE_SCALE : 1.0;

            // --- Dönüş: R1 basılıyken Limelight kilidi, değilse sağ çubuk ---
            // Pedro ekseni: +forward = ileri, +strafe = sola, +turn = saat yönü tersi
            double turn;
            if (shootHeld) {
                turn = targetLock.update(heading, omega, driveSpeed);
            } else {
                turn = -gamepad1.right_stick_x * scale;
                targetLock.reset();
            }

            // --- Joystick (saha ekseni) -> robot ekseni ---
            double fieldForward = -gamepad1.left_stick_y * scale;
            double fieldStrafe = -gamepad1.left_stick_x * scale;
            double theta = heading - headingOffset;
            double cos = Math.cos(theta);
            double sin = Math.sin(theta);
            double robotForward = fieldForward * cos + fieldStrafe * sin;
            double robotStrafe = -fieldForward * sin + fieldStrafe * cos;

            follower.manual(robotForward, robotStrafe, turn);
            follower.update(); // komutu motorlara bu döngüde gönder + pozu güncelle

            // 2. oyuncu D-pad: yukarı/aşağı feeder, sağ/sol intake gücü (seri atış)
            BeslemeAyar.update(gamepad2);

            // --- Atış / intake ---
            if (shootHeld) {
                boolean aligned = targetLock.isAligned(omega);
                boolean driverMoving = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > MOVING_STICK_DEADBAND;
                if (!shooting) {
                    if (aligned && Superstructure.isReadyToShoot()) {
                        shooting = true;
                        targetLock.freeze(heading);
                    }
                } else if (driverMoving) {
                    // Atış sırasında sürülüyor (defans): açıyı bırak, hedefi takip etmeye devam et
                    targetLock.unfreeze();
                } else if (!targetLock.isFrozen() && aligned) {
                    // Durdu ve yine hizalı: titreşim robotu döndürmesin diye açıyı tekrar dondur
                    targetLock.freeze(heading);
                }
                Superstructure.setShootSystem(shooting);
            } else {
                shooting = false;
                if (gamepad1.left_bumper) {
                    Superstructure.startIntake();
                } else {
                    Superstructure.stopSystem();
                }
            }

            Superstructure.updateLight();
            Superstructure.periodic();
            Superstructure.write();

            // --- Telemetry ---
            telemetry.addData("Kilit", shootHeld
                    ? (shooting ? (targetLock.isFrozen() ? "ATIŞ (açı donuk)" : "ATIŞ (hedef takip)")
                        : targetLock.state().toString())
                    : "MANUEL");
            telemetry.addData("Hedef tag'ler", Superstructure.vision.tagIds);
            telemetry.addData("Limelight'ın gördüğü", Superstructure.vision.allTagIds);
            telemetry.addData("tx (deg)", "%.1f", Superstructure.vision.tx);
            telemetry.addData("Hedef açı (deg)", "%.1f", targetLock.targetHeadingDeg());
            telemetry.addData("Dönüş gücü", "%.2f", turn);
            telemetry.addData("Flywheel hedef / gerçek", "%.0f / %.0f",
                    Superstructure.flywheel.getTarget(), Superstructure.flywheel.getShooterRPM());
            telemetry.addData("Atış ayarı (2. kol)", BeslemeAyar.ozet());
            telemetry.addData("Kapı açık", Superstructure.gate.isOpen());
            telemetry.addData("Kapı bekleme (sn)", "%.2f", Superstructure.getSonBeklemeSn());
            telemetry.addData("x / y (in)", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(heading));
            telemetry.addData("sürücü heading (deg)", "%.1f", Math.toDegrees(theta));
            telemetry.addData("yavaş mod", scale < 1.0);

            panels.addData("Controller hedef", Superstructure.flywheel.getTarget());
            panels.addData("Gerçek RPM", Superstructure.flywheel.getShooterRPM());
            panels.addData("Motor gucu", Superstructure.flywheel.getPower());
            panels.addData("Batarya V", Superstructure.flywheel.getBatteryVoltage());
            panels.addData("Takviye", Superstructure.flywheel.isBoosting() ? 1 : 0);
            panels.addData("tx", Superstructure.vision.tx);
            panels.update(telemetry);
        }

        follower.stop();
        Superstructure.vision.stop();
    }
}
