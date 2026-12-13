package org.firstinspires.ftc.teamcode.blue.teleop;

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

@TeleOp(name = "blueTeleop")
public class blueTeleop extends OpMode {
    private TelemetryManager panels;
    private Follower follower;
    private static final double driveSpeed = 0.9;
    private static final double turnSpeed = 0.67;
    private double headingOffset = 0;
    public TimeDelayedBoolean manualModeTimer = new TimeDelayedBoolean();
    public Toggle manualModeTrigger = new Toggle(false);

    private boolean lastArmTrigger = false;
    private boolean lastArmCombo = false;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.create(hardwareMap);
        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(1); // mavi

        follower.setPose(OtonomTemel.sonPoz);
        follower.update();
        // Sürüş eskisi gibi kalsın: önceden Pose(0,0,0) ile başlıyordu, yani "ileri" = robotun
        // TeleOp açılışındaki yönü. Konum artık otonomdan geliyor; sürüş yönünü bu ofsetle koruyoruz.
        // (Ofset olmasa mavi sürücüde ileri/geri ters dönebilirdi.)
        headingOffset = OtonomTemel.sonPoz.heading();

        Superstructure.reset();
        Superstructure.kirmizi = false;
        // Otonom bu açılışta koştuysa konum biliniyor; koşmadıysa vision konumu sıfırdan bulur.
        Superstructure.localizer.baslat(OtonomTemel.otonomKonumuVar(), false);
        Superstructure.initLight(Light.Color.BLUE);
    }

    @Override
    public void init_loop() {
        Superstructure.initLight(Light.Color.BLUE);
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

        panels.debug("Besleme", BeslemeAyar.ozet());
        panels.debug("tv", Superstructure.vision.tv);
        panels.debug("tx", Superstructure.vision.tx);
        panels.debug("aimTurn", Superstructure.aimTurn);
        panels.debug("locked", Superstructure.isLocked());
        panels.debug("RPM", Superstructure.flywheel.getShooterRPM());
        panels.debug("Kapi bekleme (sn)", Superstructure.getSonBeklemeSn());
        panels.debug("Motor gucu", Superstructure.flywheel.getPower());
        panels.debug("Batarya V", Superstructure.flywheel.getBatteryVoltage());
        panels.debug("Takviye", Superstructure.flywheel.isBoosting() ? 1 : 0);
        Pose poz = follower.pose();
        panels.debug("VO Pinpoint", String.format(Locale.US, "(%.1f, %.1f) %.0f°",
                poz.x(), poz.y(), Math.toDegrees(poz.heading())));
        panels.debug("VO durum", Superstructure.localizer.durum());
        panels.debug("VO ölçüm", Superstructure.localizer.olcumOzet());
        panels.debug("VO sayaç", Superstructure.localizer.sayacOzet());
        panels.debug("VO tag'ler", Superstructure.localizer.tagOzet());
        panels.debug("VO HIVE", Superstructure.localizer.hiveOzet());
        panels.debug("Nişan kaynağı", Superstructure.nisanKaynagi);
        double mesafe = Superstructure.hedefMesafesiIn();
        panels.debug("Hedefe mesafe (in)", Double.isNaN(mesafe) ? "-" : String.format(Locale.US, "%.1f", mesafe));
        panels.debug("Mesafe->RPM satırı", Double.isNaN(mesafe) ? "-"
                : String.format(Locale.US, "{%.1f, %.0f},", mesafe, Superstructure.targetRPM()));
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        Superstructure.vision.stop();
    }
}