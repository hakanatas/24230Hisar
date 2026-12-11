package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

/*
 * ATIŞ TESTİ: Feeder durunca / geri dönünce sıradaki top flywheel'den ayrılıyor mu?
 * Robot SÜRÜLMEZ (tekerlekler kapalı).
 *
 *   L1 (basılı)      : top al (intake + feeder, kapı kapalı)
 *   R1 (basılı)      : flywheel TEST_RPM'de döner, kapı açılır
 *   Sağ tetik        : feeder'ı tetiğe bastığın kadar ileri iter (topu yavaşça flywheel'e yaklaştır)
 *   Sol tetik        : feeder'ı tetiğe bastığın kadar geri çevirir
 *   A                : tek "geri darbe": feeder GERI_SN boyunca GERI_GUC ile geri döner
 *   B                : tek "ileri darbe": feeder ILERI_SN boyunca ILERI_GUC ile ileri iter (bir top ver)
 *   Üçgen            : intake kolunu indir / kaldır
 *
 * TEST:
 *   1) L1 ile 3 top al.
 *   2) R1'i basılı tut. Flywheel hıza gelsin.
 *   3) Sağ tetikle topları YAVAŞÇA it, ilk top atılınca tetiği bırak.
 *      -> Sıradaki top feeder durduğu halde kendiliğinden atılıyor mu?   (EVET ise flywheel topu kendisi çekiyor)
 *   4) Bir top atıldıktan hemen sonra A'ya bas.
 *      -> Sıradaki top geri çekilip flywheel'den ayrılıyor mu?           (EVET ise geri darbe işe yarar)
 *   5) B ile topları tek tek ver, ekrandaki "Son düşüş" değerine bak (her topta kaç RPM düşüyor).
 *
 * Ayarlar Panels'te: Configurables > AtisTesti
 */
@Configurable
@TeleOp(name = "Atis Testi", group = "Test")
public class AtisTesti extends LinearOpMode {

    public static double TEST_RPM = 1760;
    public static double TETIK_MAX_GUC = 0.7;
    public static double GERI_GUC = -0.4;
    public static double GERI_SN = 0.08;
    public static double ILERI_GUC = 0.7;
    public static double ILERI_SN = 0.15;

    @Override
    public void runOpMode() {
        Superstructure.init(hardwareMap);
        Superstructure.reset();
        Superstructure.flywheelIdleMode = false; // flywheel hızını bu test belirler
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("Atış testi hazır. Robot sürülmez.");
        telemetry.update();
        waitForStart();

        ElapsedTime darbe = new ElapsedTime();
        double darbeGuc = 0.0, darbeSn = 0.0;
        boolean aOnce = false, bOnce = false, ucgenOnce = false;

        double tepeRpm = 0, enDusukRpm = Double.MAX_VALUE, sonDusus = 0;
        ElapsedTime dususPenceresi = new ElapsedTime();

        while (opModeIsActive()) {
            Superstructure.read();
            double rpm = Superstructure.flywheel.getShooterRPM();

            boolean shoot = gamepad1.right_bumper;
            Superstructure.flywheel.setSetpointRPM(shoot ? TEST_RPM : 0.0);

            // Darbeler (A: geri, B: ileri)
            if (gamepad1.a && !aOnce) { darbeGuc = GERI_GUC;  darbeSn = GERI_SN;  darbe.reset(); }
            if (gamepad1.b && !bOnce) { darbeGuc = ILERI_GUC; darbeSn = ILERI_SN; darbe.reset(); }
            if (gamepad1.triangle && !ucgenOnce) Superstructure.intake.toggleArm();
            aOnce = gamepad1.a;
            bOnce = gamepad1.b;
            ucgenOnce = gamepad1.triangle;
            boolean darbeVar = darbe.seconds() < darbeSn;

            double feeder, intake = 0.0;
            if (gamepad1.left_bumper) {
                Superstructure.gate.close();
                feeder = 0.9;
                intake = 0.9;
            } else {
                if (shoot) Superstructure.gate.open(); else Superstructure.gate.close();
                if (darbeVar) feeder = darbeGuc;
                else feeder = (gamepad1.right_trigger - gamepad1.left_trigger) * TETIK_MAX_GUC;
            }
            Superstructure.feeder.setFeederMotor(feeder);
            Superstructure.intake.setIntakeMotor(intake);

            // Her topta flywheel ne kadar yavaşlıyor: son 1 sn'deki tepe - en düşük
            if (shoot) {
                tepeRpm = Math.max(tepeRpm, rpm);
                enDusukRpm = Math.min(enDusukRpm, rpm);
                if (dususPenceresi.seconds() > 1.0) {
                    if (tepeRpm - enDusukRpm > 30) sonDusus = tepeRpm - enDusukRpm;
                    tepeRpm = rpm;
                    enDusukRpm = rpm;
                    dususPenceresi.reset();
                }
            }

            Superstructure.periodic();
            Superstructure.write();

            telemetry.addData("Flywheel hedef / gerçek", "%.0f / %.0f", Superstructure.flywheel.getTarget(), rpm);
            telemetry.addData("Hızda mı (tolerans içinde)", Superstructure.flywheel.IsAtSetpoint() ? "EVET" : "hayır");
            telemetry.addData("Son düşüş (RPM)", "%.0f", sonDusus);
            telemetry.addData("Batarya (V)", "%.2f", battery.getVoltage());
            telemetry.addData("Motor gücü", "%.2f%s", Superstructure.flywheel.getPower(),
                    Superstructure.flywheel.isBoosting() ? "  (TAKVİYE)" : "");
            telemetry.addData("Kapı", Superstructure.gate.isOpen() ? "AÇIK" : "kapalı/hareket");
            telemetry.addData("Feeder gücü", "%.2f%s", feeder, darbeVar ? "  (darbe)" : "");
            telemetry.addLine("L1 al | R1 flywheel | sağ/sol tetik feeder | A geri darbe | B ileri darbe");
            telemetry.update();
        }
    }
}
