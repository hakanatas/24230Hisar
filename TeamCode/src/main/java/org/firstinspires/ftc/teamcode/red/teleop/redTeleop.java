package org.firstinspires.ftc.teamcode.red.teleop;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.lib.BeslemeAyar;
import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.lib.TimeDelayedBoolean;
import org.firstinspires.ftc.teamcode.lib.Toggle;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.light.Light;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

@TeleOp(name = "redTeleop")
public class redTeleop extends OpMode {
    private TelemetryManager panels;
    private Follower follower;
    private static final double driveSpeed = 0.9;
    private static final double turnSpeed = 0.70;
    private double headingOffset = 0;
    public TimeDelayedBoolean manualModeTimer = new TimeDelayedBoolean();
    public Toggle manualModeTrigger = new Toggle(false);

    //public Toggle intakeArmTrigger =new Toggle(false);
    private boolean lastArmCombo = false;

    /**
     * 17 Ara: Kırmızı ittifak ise true. blueTeleop bu sınıfı kullanır ve sadece bunu false yapar
     * (otonomlardaki kirmiziIttifak() gibi): Limelight pipeline 1 (mavi tag'ler) ve mavi ışık. Başka fark yok,
     * redTeleop'ta yapılan her değişiklik blueTeleop'a da otomatik gelir.
     */
    protected boolean kirmiziIttifak() {
        return true;
    }

    private Light.Color ittifakRengi() {
        return kirmiziIttifak() ? Light.Color.RED : Light.Color.BLUE;
    }

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.create(hardwareMap);
        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(kirmiziIttifak() ? 0 : 1); // kırmızı = 0, mavi = 1 (otonomlarla aynı)
        // 21 Ara: tek tag yerine kendi 4'lü tag grubunun ortasına nişan (eksik tag'de çift/doğru tahmini)
        Superstructure.vision.setTargetGroups(kirmiziIttifak() ? Vision.RED_TAG_GROUPS : Vision.BLUE_TAG_GROUPS);

        follower.setPose(OtonomTemel.sonPoz);
        follower.update();

        Superstructure.initLight(ittifakRengi());
        Superstructure.reset();
        Superstructure.kirmizi = kirmiziIttifak(); // mavi TeleOp'ta false (sepet noktası seçimi)
        // Otonom bu açılışta koştuysa konum biliniyor; koşmadıysa vision konumu sıfırdan bulur.
        Superstructure.localizer.baslat(OtonomTemel.otonomKonumuVar(), false);
    }

    @Override
    public void init_loop() {
        Superstructure.initLight(ittifakRengi());
    }

    @Override
    public void loop() {
        Superstructure.read();
        if (gamepad1.options || gamepad1.start){
            headingOffset=follower.pose().heading();
        }

        if(gamepad1.right_bumper){
            Superstructure.setShootSystem();
        }else if(gamepad1.left_bumper){
            Superstructure.startIntake();
        }else if(gamepad1.triangle){
            Superstructure.reverseIntake();
        }else {
            Superstructure.stopSystem();
        }

        manualModeTrigger.update(manualModeTimer.update(gamepad1.cross,2));

        if(manualModeTrigger.getState()){
            Superstructure.manualMode = true;
        }else{
            Superstructure.manualMode = false;
        }

        // D-pad aşağı + sol birlikte: intake kolları yukarıdaysa iner, aşağıdaysa kalkar
        boolean armCombo = gamepad1.dpad_down;
        if (armCombo && !lastArmCombo) {
            Superstructure.intake.toggleArm();
        }
        lastArmCombo = armCombo;

        // 2. oyuncu D-pad: yukarı/aşağı feeder, sağ/sol intake gücü (seri atış)
        BeslemeAyar.update(gamepad2);

//        intakeArmTrigger.update(gamepad1.left_trigger > 0.5);
//
//        if(intakeArmTrigger.getState()){
//            Superstructure.intake.armDown();
//        }else{
//            Superstructure.intake.armUp();
//        }

        double turn = Superstructure.aiming ? Superstructure.aimTurn : -(gamepad1.right_stick_x * turnSpeed);

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * driveSpeed,
                -gamepad1.left_stick_x * driveSpeed,
                turn,
                follower.pose().heading()-headingOffset
        );

        ManualDrive.driveOrHold(follower, powers);
        follower.update();
        // Vision odometry: Pinpoint konumunu HIVE tag ölçümüyle düzelt
        Superstructure.updateLocalization(follower);
        // Vision açıyı da düzelttiyse field-centric sürüş yönü değişmesin
        headingOffset += Superstructure.localizer.aciDuzeltmesiAl();

        Superstructure.updateLight();
        Superstructure.periodic();
        Superstructure.write();

        // 16 Ara: robotun dönüş açısı (derece). Saha açısı = Pedro pozu, Sürücü açısı = sıfırlamadan (headingOffset) beri

        panels.addData("Aci (deg)", String.format("%.1f", Math.toDegrees(follower.pose().heading())));

        panels.addData("Surucu aci (deg)", String.format("%.1f", Math.toDegrees(AngleUnit.normalizeRadians(follower.pose().heading() - headingOffset))));

        panels.addData("Besleme", BeslemeAyar.ozet());
        panels.addData("tv", Superstructure.vision.tv);
        panels.addData("tx", Superstructure.vision.tx);
        panels.addData("Nişan tag'leri", Superstructure.vision.tagIds); // örn. "31,32 (çift)" ya da "30,31 (tahmin)"
        panels.addData("ty", Superstructure.vision.ty); // 16 Ara: RPM tablosu bu değere göre seçiliyor
        panels.addData("Mesafe (cm)", Superstructure.vision.tyMesafeCm()); // 16 Ara: ty'den hesaplanan (Vision.MESAFE_*), 0 = tag yok
        panels.addData("aimTurn", Superstructure.aimTurn);
        panels.addData("locked", Superstructure.isLocked());
        panels.addData("RPM", Superstructure.flywheel.getShooterRPM());
        panels.addData("Hedef RPM", Superstructure.flywheel.getTarget());
        panels.addData("Kapi bekleme (sn)", Superstructure.getSonBeklemeSn());
        panels.addData("Kapi acik", Superstructure.isGateReleased() ? 1 : 0);
        panels.addData("Kilitsiz acti", Superstructure.isSonKilitsizAcma() ? 1 : 0);
        panels.addData("Motor gucu", Superstructure.flywheel.getPower());
        panels.addData("Batarya V", Superstructure.flywheel.getBatteryVoltage());
        panels.addData("Takviye", Superstructure.flywheel.isBoosting() ? 1 : 0);
        // Vision odometry (main'den, 13 Ara): sadece ölçüm, DUZELTME_ACIK = false iken robotu etkilemez
        Pose poz = follower.pose();
        panels.addData("VO Pinpoint", String.format(Locale.US, "(%.1f, %.1f) %.0f°",
                poz.x(), poz.y(), Math.toDegrees(poz.heading())));
        panels.addData("VO durum", Superstructure.localizer.durum());
        panels.addData("VO ölçüm", Superstructure.localizer.olcumOzet());
        panels.addData("VO sayaç", Superstructure.localizer.sayacOzet());
        panels.addData("VO tag'ler", Superstructure.localizer.tagOzet());
        panels.addData("VO HIVE", Superstructure.localizer.hiveOzet());
        panels.addData("Nişan kaynağı", Superstructure.nisanKaynagi);
        double mesafe = Superstructure.hedefMesafesiIn();
        panels.addData("Hedefe mesafe (in)", Double.isNaN(mesafe) ? "-" : String.format(Locale.US, "%.1f", mesafe));
        panels.addData("Mesafe->RPM satırı", Double.isNaN(mesafe) ? "-"
                : String.format(Locale.US, "{%.1f, %.0f},", mesafe, Superstructure.targetRPM()));
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        Superstructure.vision.stop();
    }
}